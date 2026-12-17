"""Chodzenie prawdziwym robotem z symulatora: tryb Drive z przełącznikiem Robot = LIVE.

Ruch liczy ta sama funkcja simulate() co w podglądzie, ale w pętli serwera, a nie
na żądanie przeglądarki. Każda klatka idzie i do robota, i na ekran. Przeglądarka
przysyła tylko drążki i ustawienia, więc jej przycięcie nie zatrzymuje nogi w pół
kroku. Robotem steruje jedna karta naraz ("owner"), łącze jest wtedy zajęte
(robot/link_lock.py).
"""
import ctypes
import math
import sys
import threading
import time
import traceback

from . import config as cfg
from .link_lock import RobotLinkBusy, acquire_robot_link
from .motion import smoothstep
from .odometry import read_odometry
from .pose_hold import is_busy, is_stopped
from .servo_driver import move_toward, start_pose
from .transport import open_socket, send_servos

NEUTRAL = {"x": 0.0, "y": 0.0, "right_x": 0.0, "right_y": 0.0, "r1": False}
# Stan ruchu przenoszony z klatki do klatki (w podglądzie odsyła go przeglądarka).
STATE_KEYS = ("phase", "ramp", "direction", "turn", "gait", "requested_gait", "reverse",
              "stride", "turn_stride", "odometry", "body_pose", "contacts", "pose")
# Ustawienia, których skok byłby skokiem stóp: robot dojeżdża do nich z RATE.
RATED_SETTINGS = {"z_height", "x_offset_front", "y_offset_front", "step_height"}


def keep_full_speed():
    """Windows: nie spowalniaj tego procesu, gdy działa w tle (na wierzchu jest przeglądarka).

    Bez tego planer CoM (crawl, rozpędzanie i wyhamowanie kroku) liczy klatkę
    3-4 razy dłużej. Gdy system tego nie obsługuje, nic się nie dzieje.
    """
    if sys.platform != "win32":
        return
    # PROCESS_POWER_THROTTLING_STATE: wersja 1, EXECUTION_SPEED pod kontrolą i wyłączone.
    state = (ctypes.c_ulong * 3)(1, 1, 0)
    kernel32 = ctypes.windll.kernel32
    process_power_throttling = 4
    kernel32.SetProcessInformation(ctypes.c_void_p(kernel32.GetCurrentProcess()),
                                   process_power_throttling, ctypes.byref(state),
                                   ctypes.sizeof(state))


def read_sticks(data):
    sticks = {}
    for key in ("x", "y", "right_x", "right_y"):
        value = data.get(key, 0.0)
        if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > 1:
            raise ValueError(f"{key}: oczekiwano liczby od -1 do 1")
        sticks[key] = float(value)
    if type(data.get("r1", False)) is not bool:
        raise ValueError("r1: oczekiwano true/false")
    sticks["r1"] = data.get("r1", False)
    return sticks


class LiveDrive:
    INPUT_TIMEOUT = 0.3  # cisza z przeglądarki, po której drążki liczą się jako puszczone [s]
    WATCHDOG_SECONDS = 2.0  # cisza, po której LIVE wyłącza się samo [s]
    STOP_SECONDS = 1.5  # najdłuższe wyhamowanie przed zwolnieniem łącza [s]
    MAX_STEP = 2 * cfg.LOOP_INTERVAL  # najdłuższy ruch w jednej klatce [s]
    RATE = 200.0  # najszybsza zmiana wysokości, rozstawu i uniesienia stóp [mm/s]

    def __init__(self, simulate, setting_names, last_sent=None,
                 lock_factory=acquire_robot_link, socket_factory=open_socket,
                 clock=time.monotonic):
        self.simulate = simulate
        self.setting_names = tuple(setting_names)
        # Ostatnie komendy wysłane do robota, wspólne z trybem Servos.
        self.last_sent = {} if last_sent is None else last_sent
        self.lock_factory = lock_factory
        self.socket_factory = socket_factory
        self.clock = clock
        self.mutex = threading.Lock()
        self.link = self.sock = self.owner = None
        self.frame = None  # ostatnia klatka; nie jest modyfikowana po zapisaniu
        self.stopping = None  # chwila rozpoczęcia wyhamowania
        self.error = self.refused = self.reason = ""

    # --- sterowanie (wątki HTTP) ---
    def start(self, owner, data):
        """Włącz LIVE. Robot powoli przechodzi do postawy z ekranu, potem słucha drążków."""
        # ValueError: postawa poza zasięgiem, nic nie wysyłamy.
        probe = self._probe(data, pose=data.get("pose"))
        with self.mutex:
            if self.link is not None:
                if self.owner != owner:
                    raise RobotLinkBusy("Robotem steruje już inna karta symulatora. "
                                        "Wyłącz w niej przełącznik Robot.")
                self.stopping, self.sticks = None, NEUTRAL
                self.last_input = self.clock()
                return self._response()
            link = self.lock_factory()
            try:
                self.sock = self.socket_factory()
            except OSError:
                link.close()
                raise
            self.link, self.owner, self.stopping = link, owner, None
            self.error = self.refused = self.reason = ""
            self.blocked = False
            self.pose_change = {}
            self.sticks, self.last_input = NEUTRAL, self.clock()
            self._accept(data, probe)
            self.settings = dict(self.wanted)
            self._store(probe)
            # Serwa nie odsyłają położenia. Znamy tylko własne komendy; bez nich
            # zakładamy pozycję startową, jak main.py (blisko niej wstaje też ESP).
            begin = {**start_pose(), **self.last_sent}
            largest = max(abs(self.commands[sid] - begin[sid]) for sid in self.commands)
            self.transition = {"start": begin, "elapsed": 0.0,
                               "duration": max(cfg.POSE_TRANSITION_SECONDS,
                                               1.5 * largest / cfg.SERVO_PANEL_MAX_SPEED)}
            print(f"Tryb Drive: robot LIVE ({cfg.ESP[0]}:{cfg.ESP[1]})", flush=True)
            return self._response()

    def update(self, owner, data):
        """Drążki i ustawienia z przeglądarki; zwraca ostatnią klatkę.

        Ustawienie, przy którym robot nie mógłby stać, jest pomijane: zostaje
        poprzednie, a powód wraca w live.error.
        """
        sticks = read_sticks(data)
        frame = self.frame
        hold = None if frame is None else frame["pose"]
        # W drodze do pozycji i po jej przerwaniu D-pad i zmiana chodu nie działają
        # (drążki: advance_hold).
        locked = {"dpad": 0, "gait_button": False} if is_busy(hold) or is_stopped(hold) else {}
        try:
            probe, refused = self._probe({**data, **locked}), ""
        except ValueError as error:
            probe, refused = None, str(error)
        with self.mutex:
            if not self._active(owner):
                return self._response(owner)
            self.sticks, self.last_input, self.refused = sticks, self.clock(), refused
            # Pozycja lub sekwencja z przycisku, powrót do postawy albo Stop: obowiązuje
            # ostatnie życzenie.
            for key in ("pose_request", "leave_pose", "stop_pose"):
                if data.get(key):
                    self.pose_change = {key: data[key]}
            if is_stopped(hold) and not self.pose_change and (
                    data.get("dpad", 0) not in (0, self.buttons["previous_dpad"])
                    or data.get("gait_button") and not self.buttons["previous_gait_button"]):
                self.pose_change = {"leave_pose": True}
            if probe is not None:
                self._accept(data, probe)
            else:
                self._remember_buttons(data)
            if data.get("odometry") is None:  # "Reset position" w przeglądarce
                self.state["odometry"] = None
                self.frame = {**self.frame, "odometry": read_odometry(None)}
            return self._response()

    def stop(self, owner, reason=""):
        """Wyłącz LIVE: robot kończy krok, staje i dopiero wtedy zwalnia łącze."""
        with self.mutex:
            if self._active(owner):
                self._begin_stop(reason)
            return self._response(owner)

    def shutdown(self):
        """Koniec pracy serwera: wyhamuj robota, póki pętla jeszcze działa."""
        with self.mutex:
            if self.link is not None and self.stopping is None:
                self._begin_stop("")
        deadline = time.monotonic() + self.STOP_SECONDS + 0.5
        while self.link is not None and time.monotonic() < deadline:
            time.sleep(0.02)
        with self.mutex:
            self._close()

    # --- pętla ---
    def step(self, elapsed):
        """Policz i wyślij jedną klatkę ruchu.

        Po opóźnieniu pętli robot zwalnia (MAX_STEP), a nie nadrabia skokiem.
        """
        elapsed = min(self.MAX_STEP, max(0.0, elapsed))
        with self.mutex:
            if self.link is None:
                return
            now = self.clock()
            silent = now - self.last_input
            if silent > self.WATCHDOG_SECONDS and self.stopping is None:
                self._begin_stop("LIVE wyłączone: symulator w przeglądarce przestał odpowiadać.")
            if self.stopping is not None and self.transition is not None:
                self._close()  # przerwany dojazd: robot zostaje tam, gdzie jest
                return
            if self.blocked and self.state["ramp"] == 0 and not any(self.sticks.values()):
                self.blocked, self.error = False, ""
            ignored = (self.stopping is not None or self.transition is not None
                       or self.blocked or silent > self.INPUT_TIMEOUT)
            if self.blocked or self.stopping is not None:
                self.pose_change = {}
            frame = self._next_frame(NEUTRAL if ignored else self.sticks, elapsed)
            if frame is not None:
                self._store(frame)
            self._send(elapsed)
            if self.stopping is not None and (
                    self._standing() or now - self.stopping > self.STOP_SECONDS):
                self._close()

    def run(self, stop_event, interval=cfg.LOOP_INTERVAL):
        last = time.monotonic()
        while not stop_event.is_set():
            now = time.monotonic()
            try:
                self.step(now - last)
            except Exception:  # pętla nie może zginąć po cichu przy zajętym łączu
                traceback.print_exc()
                with self.mutex:
                    self.reason = "LIVE wyłączone: błąd pętli sterowania (szczegóły w terminalu)."
                    self._close()
            last = now
            # Stałe tempo: czas obliczeń wliczony. Event.wait() ma w Windows krok ok. 16 ms.
            time.sleep(max(0.001, interval - (time.monotonic() - now)))

    # --- szczegóły (poza _probe: z trzymanym mutexem) ---
    def _probe(self, data, pose=None):
        """Klatka robota stojącego z ustawieniami z `data`; ValueError, gdy nieosiągalna.

        simulate() rozstrzyga przy okazji naciśnięcia D-pada i przycisku chodu.
        """
        keys = self.setting_names + ("gait", "requested_gait", "gait_button",
                                     "previous_gait_button", "dpad", "previous_dpad", "odometry")
        return self.simulate({**{key: data[key] for key in keys if key in data},
                              "pose": pose, "elapsed": 0})

    def _accept(self, data, probe):
        self.wanted = {name: float(data[name]) for name in self.setting_names if name in data}
        self.wanted["z_height"] = probe["z_height"]
        self.requested_gait = probe["requested_gait"]
        self._remember_buttons(data)

    def _remember_buttons(self, data):
        self.buttons = {"previous_dpad": data.get("dpad", 0),
                        "previous_gait_button": data.get("gait_button", False)}

    def _store(self, frame):
        self.frame = frame
        self.state = {key: frame[key] for key in STATE_KEYS}
        self.commands = frame["robot_servos"]

    def _next_frame(self, sticks, elapsed):
        """Następna klatka albo None, gdy stopa nie sięga (robot zostaje w miejscu)."""
        slewed = {name: move_toward(self.settings.get(name, value), value, self.RATE * elapsed)
                  if name in RATED_SETTINGS else value for name, value in self.wanted.items()}
        # Dojazd przy włączaniu LIVE: postawa z ekranu (także sekwencja) stoi w miejscu,
        # a przycisk naciśnięty w tym czasie czeka.
        starting = self.transition is not None
        pose_change = {} if starting else self.pose_change
        problem = ""
        for settings in (slewed, self.settings):
            try:
                frame = self.simulate({**self.state, **sticks, **settings, **pose_change,
                                       "requested_gait": self.requested_gait,
                                       "elapsed": 0 if starting else elapsed})
            except ValueError as error:
                problem = str(error)
                continue
            if not starting:
                self.pose_change = {}
            # Zmiana postawy ustawia suwaki: od jej początku obowiązuje nowa postawa.
            self.settings = {**settings, **(frame["stance"] or {})}
            self.wanted.update(frame["stance"] or {})
            if not self.blocked:
                self.error = problem
            return frame
        # Krok poza zasięgiem nogi: wygaś go i czekaj na puszczenie drążków.
        self.blocked = True
        self.error = f"Krok poza zasięgiem nogi ({problem}). Puść drążki i zmniejsz krok."
        self.state["ramp"] = max(0.0, self.state["ramp"] - elapsed / cfg.ramp_time)
        return None

    def _send(self, elapsed):
        angles = self.commands
        if self.transition is not None:
            move = self.transition
            move["elapsed"] += elapsed
            t = move["elapsed"] / move["duration"] if move["duration"] > 0 else 1.0
            angles = {sid: move["start"][sid] + (end - move["start"][sid]) * smoothstep(t)
                      for sid, end in angles.items()}
            if t >= 1.0:
                self.transition = None
        angles = {sid: angle for sid, angle in angles.items() if sid in cfg.ACTIVE_SERVO_IDS}
        try:
            send_servos(self.sock, angles, precision=1)
        except OSError as error:
            self.error = f"Błąd wysyłania do robota: {error}"
            return
        self.last_sent.update(angles)

    def _standing(self):
        return self.state["ramp"] == 0 and all(abs(v) < 0.05 for v in self.state["body_pose"])

    def _active(self, owner):
        return self.link is not None and self.owner == owner and self.stopping is None

    def _begin_stop(self, reason):
        self.stopping, self.reason = self.clock(), reason

    def _close(self):
        if self.link is None:
            return
        if self.sock is not None:
            self.sock.close()
        self.link.close()
        self.sock = self.link = self.stopping = None
        print(f"Tryb Drive: robot wyłączony. {self.reason}".rstrip(), flush=True)

    def _response(self, owner=None):
        """Klatka w formacie simulate() z polem "live"; bez klatki dla obcej karty."""
        if owner is not None and owner != self.owner:
            return {"live": {"active": False, "starting": False, "error": "",
                             "reason": "LIVE zostało wyłączone."}}
        active = self.link is not None and self.stopping is None
        return {**self.frame, **self.buttons, "z_height": self.wanted["z_height"],
                "requested_gait": self.requested_gait,
                "live": {"active": active, "starting": active and self.transition is not None,
                         "error": self.refused or self.error, "reason": self.reason}}
