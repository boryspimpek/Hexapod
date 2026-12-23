"""Najdłuższe kroki (motion.longest_step) liczone w osobnych procesach.

Jeden wynik to 30-150 ms liczenia, a klatka ma 20 ms. Wątek w tle nie wystarcza: Python
wykonuje naraz jeden wątek, więc takie liczenie spowalniało każdą klatkę.
Symulator zapisuje wyniki w step_limits.json, więc następny start (np. na tablecie) nie liczy
ich od nowa. Plik obowiązuje, dopóki nie zmieni się żaden plik robot/*.py (także config.py).
"""
import hashlib
import itertools
import json
import math
import multiprocessing
import os
import signal
import threading
from concurrent.futures import Future, ProcessPoolExecutor
from pathlib import Path

from . import config as cfg
from .full_speed import keep_full_speed
from .motion import REACH_ANGLES, REACH_TURNS, longest_step, reach_stance


def _start_worker():
    """Proces liczący: Ctrl+C obsługuje symulator, a proces kończy się razem z nim."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    keep_full_speed()

    def follow_parent():
        multiprocessing.parent_process().join()
        os._exit(0)
    threading.Thread(target=follow_parent, daemon=True).start()


def _all_keys(stances):
    """Argumenty longest_step() dla wszystkich kierunków i skrętów; najpierw chód prosto."""
    turns = [0]
    for turn in range(REACH_TURNS, math.ceil(cfg.turn_step_angle) + REACH_TURNS, REACH_TURNS):
        turns += [turn, -turn]
    for turn, stance in itertools.product(turns, stances):
        for gait, settings in cfg.GAITS.items():
            for reverse in (False, True) if settings.get("mirror_backward") else (False,):
                for angle in range(0, 360, REACH_ANGLES):
                    yield (angle, turn, gait, reverse, *stance)


CACHE_FILE = Path(__file__).resolve().parent.parent / "step_limits.json"
SAVE_EVERY = 25  # nowych wyników między zapisami pliku


def code_version():
    """Skrót plików robot/*.py: wyniki z innej wersji kodu lub configu nie obowiązują.

    Końce linii (Windows / Linux) się nie liczą: plik z komputera pasuje też w Termuxie.
    """
    digest = hashlib.sha256()
    for path in sorted(Path(__file__).resolve().parent.glob("*.py")):
        digest.update(path.name.encode() + b"\0" + path.read_bytes().replace(b"\r\n", b"\n"))
    return digest.hexdigest()[:16]


class StepLimits:
    """Zastępuje motion.find_longest_step: zwraca wynik albo None, gdy jeszcze się liczy.

    Na zapas liczy postawę, w której robot idzie, a potem zapisane postawy.
    cache_file: plik z wynikami poprzednich uruchomień (None: bez pliku).
    """
    def __init__(self, stances, cache_file=None):
        workers = max(2, (os.cpu_count() or 1) // 3)
        self.pool = ProcessPoolExecutor(workers, initializer=_start_worker)
        self.free = threading.Semaphore(workers - 1)  # jeden proces czeka na pytania z klatek
        self.known = {}  # argumenty longest_step() -> Future
        self.cache_file, self.version = cache_file, code_version()
        self.saving = threading.Lock()
        self.unsaved = 0
        for key, length in self._read_cache():
            self.known[key] = future = Future()
            future.set_result(length)
        self.stance = None
        self.current = iter(())
        self.saved = _all_keys([
            reach_stance(cfg.step_height, stance["z_height"],
                         stance["x_offset_front"], stance["y_offset_front"],
                         -stance["x_offset_front"], stance["y_offset_front"])
            for stance in stances])
        self.changed = threading.Event()
        threading.Thread(target=self._prepare, daemon=True).start()

    def __call__(self, *key):
        try:
            future = self.known.get(key)
            if future is None:
                future = self._start(key)
                if key[4:] != self.stance:
                    self.stance = key[4:]
                    self.current = _all_keys([self.stance])
                    self.changed.set()
            return future.result() if future.done() else None
        except RuntimeError:  # procesy nie działają: licz tutaj, choć klatka poczeka
            return longest_step(*key)

    def _start(self, key):
        future = self.known[key] = self.pool.submit(longest_step, *key)
        future.add_done_callback(self._finished)
        return future

    def _finished(self, future):
        if self.cache_file is None or future.cancelled() or future.exception():
            return
        with self.saving:
            self.unsaved += 1
            if self.unsaved >= SAVE_EVERY:
                self._save()

    def _read_cache(self):
        """[(argumenty, wynik)] z pliku; pusto, gdy go nie ma albo jest z innej wersji kodu."""
        try:
            data = json.loads(self.cache_file.read_text(encoding="utf-8"))
            if data["version"] != self.version:
                return []
            return [(tuple(key), length) for key, length in data["limits"]]
        except (AttributeError, OSError, ValueError, KeyError, TypeError):
            return []

    def _save(self):
        """Wszystkie gotowe wyniki do pliku (lock saving trzymany)."""
        self.unsaved = 0
        limits = [[key, future.result()] for key, future in list(self.known.items())
                  if future.done() and not future.cancelled() and not future.exception()]
        temporary = self.cache_file.with_suffix(".tmp")
        try:
            temporary.write_text(json.dumps({"version": self.version, "limits": limits}),
                                 encoding="utf-8")
            os.replace(temporary, self.cache_file)
        except OSError:
            pass  # nie da się zapisać: następny start policzy je jeszcze raz

    def _prepare(self):
        while True:
            key = next(self.current, None) or next(self.saved, None)
            if key is None:
                self.changed.wait()
                self.changed.clear()
            elif key not in self.known:
                self.free.acquire()
                try:
                    self._start(key).add_done_callback(lambda _: self.free.release())
                except RuntimeError:
                    return  # koniec pracy symulatora

    def close(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
        if self.cache_file is not None:
            with self.saving:
                self._save()
