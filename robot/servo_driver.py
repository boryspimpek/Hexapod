"""Ręczne sterowanie serwami (symulator, tryb Servos).

Cel (suwak) i bieżąca wartość to KOMENDY SERWA, czyli te same liczby, które
dostaje ESP i które wpisuje się w tools/manual_servos.py: z inwersją i trimem,
w limitach z LEGS. Bieżąca komenda dojeżdża do celu z prędkością max_speed,
identycznie w podglądzie i na robocie. Wysyłanie do ESP jest domyślnie
wyłączone; włączenie zajmuje łącze (robot/link_lock.py).
"""
import math
import threading
import time

from . import config as cfg
from .kinematics import forward_kinematics, inverse_kinematics
from .link_lock import acquire_robot_link
from .motion import JOINT_NAMES, calculate_frame
from .servos import JOINTS, apply_offsets, correct_angle, limit_angle
from .transport import open_socket, send_servos


def command_to_geometric(servo_id, command):
    """Komenda serwa -> kąt logiczny (konwencja IK/FK, bez trimu i inwersji)."""
    data = JOINTS[servo_id]
    angle = command - data[cfg.TRIM]
    return 180.0 - angle if data[cfg.INVERTED] else angle


def start_pose():
    """Komendy pozycji startowej z configu (IK, inwersja, trim, limity)."""
    return dict(calculate_frame()["servos"])


def smoothstep(t):
    """0..1 -> 0..1 z zerową prędkością na początku i końcu."""
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def move_toward(current, target, max_step):
    if abs(target - current) <= max_step:
        return target
    return current + math.copysign(max_step, target - current)


def servo_specs():
    """Opis suwaków dla przeglądarki."""
    servos = []
    for leg, joints in cfg.LEGS.items():
        for joint in JOINT_NAMES:
            sid, inverted, (lo, hi), trim = joints[joint]
            servos.append({"id": sid, "leg": leg, "joint": joint, "min": lo, "max": hi,
                           "inverted": inverted, "trim": trim,
                           "active": sid in cfg.ACTIVE_SERVO_IDS})
    return {"servos": servos, "start": {str(s): a for s, a in start_pose().items()},
            "max_speed": cfg.SERVO_PANEL_MAX_SPEED, "esp": f"{cfg.ESP[0]}:{cfg.ESP[1]}"}


class ServoDriver:
    """Wspólny stan trybu Servos: cele, bieżące komendy i łącze z robotem.

    Jedna instancja na serwer symulatora, więc wszystkie karty przeglądarki
    widzą te same suwaki. Gdy żadna karta nie odpytuje stanu przez
    WATCHDOG_SECONDS (zamknięta karta, powrót do trybu Walk), wysyłanie
    wyłącza się samo; robot zostaje w ostatniej pozycji.
    """

    WATCHDOG_SECONDS = 2.0

    def __init__(self, max_speed=None, lock_factory=acquire_robot_link,
                 socket_factory=open_socket, clock=time.monotonic):
        self.max_speed = cfg.SERVO_PANEL_MAX_SPEED if max_speed is None else max_speed
        self.lock_factory = lock_factory
        self.socket_factory = socket_factory
        self.clock = clock
        self.target = start_pose()
        self.current = dict(self.target)
        self.transition = None  # {"start", "end", "elapsed", "duration"} z move_to
        # Suwak wysokości: pozycja bazowa (kąty logiczne) i przesunięcie korpusu [mm].
        self.height_base, self.height_offset = None, 0.0
        self.link = self.sock = None
        self.last_poll = clock()
        self.mutex = threading.Lock()

    # --- sterowanie ---
    def set_targets(self, angles):
        """angles: {id: komenda}. Wartości poza limitem są przycinane."""
        if not isinstance(angles, dict) or not angles:
            raise ValueError("angles: oczekiwano niepustego obiektu {id: kąt}")
        parsed = {}
        for key, value in angles.items():
            try:
                sid = int(key)
            except (TypeError, ValueError):
                raise ValueError(f"Nieprawidłowy numer serwa: {key!r}") from None
            if sid not in JOINTS:
                raise ValueError(f"Brak serwa {sid} w robot/config.py")
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"Serwo {sid}: kąt musi być skończoną liczbą")
            parsed[sid] = limit_angle(sid, float(value))
        with self.mutex:
            self.transition = None  # ręczny suwak przerywa odtwarzanie
            self._reset_height()
            self.target.update(parsed)

    def load_start_pose(self):
        with self.mutex:
            self.transition = None
            self._reset_height()
            self.target = start_pose()

    def geometric_to_commands(self, legs):
        """{noga: {staw: kąt logiczny}} -> ({id: komenda}, [przycięte stawy])."""
        commands, clamped = {}, []
        for leg, angles in legs.items():
            for joint in JOINT_NAMES:
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                commands[sid] = correct_angle(sid, angles[joint])
                if abs(commands[sid] - apply_offsets(sid, angles[joint])) > 0.05:
                    clamped.append(f"{leg}/{joint}")
        return commands, clamped

    def move_to(self, legs, duration):
        """Zsynchronizowane przejście do pozycji z kątów logicznych.

        Wszystkie serwa ruszają i kończą razem (smoothstep), w czasie
        `duration`, wydłużonym tak, by żadne serwo nie przekroczyło max_speed.
        Zwraca (faktyczny czas [s], lista stawów przyciętych do limitów).
        """
        if type(duration) not in (int, float) or not math.isfinite(duration) or duration < 0:
            raise ValueError("duration: oczekiwano liczby sekund >= 0")
        commands, clamped = self.geometric_to_commands(legs)
        with self.mutex:
            start = dict(self.current)
            largest = max(abs(commands[sid] - start[sid]) for sid in commands)
            # smoothstep ma w połowie 1.5x średnią prędkość
            duration = max(float(duration), 1.5 * largest / self.max_speed)
            self._reset_height()
            self.target.update(commands)
            self.transition = {"start": start, "end": dict(self.target),
                               "elapsed": 0.0, "duration": duration}
        return duration, clamped

    def _reset_height(self):
        """Nowa pozycja z innego źródła: suwak wysokości liczy od niej od zera."""
        self.height_base, self.height_offset = None, 0.0

    def set_height(self, offset):
        """Podnieś (+) / opuść (-) korpus o `offset` mm względem pozycji bazowej.

        Bazą jest cel suwaków z chwili pierwszego ruchu suwaka wysokości; każda
        inna zmiana celu (suwak serwa, poza, start) ustala nową bazę. Stopy
        zostają w miejscu w XY, zmienia się tylko ich Z względem korpusu (FK -> IK),
        jak przy zmianie wysokości D-padem w trybie Walk.
        Zwraca listę stawów przyciętych do limitów; ValueError, gdy poza zasięgiem.
        """
        if type(offset) not in (int, float) or not math.isfinite(offset):
            raise ValueError("offset: oczekiwano skończonej liczby [mm]")
        with self.mutex:
            base = self.height_base
            target = dict(self.target)
        if base is None:
            base = {leg: {joint: command_to_geometric(joints[joint][cfg.SERVO_ID],
                                                      target[joints[joint][cfg.SERVO_ID]])
                          for joint in JOINT_NAMES}
                    for leg, joints in cfg.LEGS.items()}
        legs = {}
        for leg, angles in base.items():
            mount = cfg.COXA_MOUNT_ANGLES[leg]
            x, y, z = forward_kinematics([angles[j] for j in JOINT_NAMES], cfg.l_coxa,
                                         cfg.l_femur, cfg.l_tibia, mount_angle=mount)[3]
            try:
                solved = inverse_kinematics(x, y, z - offset, cfg.l_coxa, cfg.l_femur,
                                            cfg.l_tibia, mount_angle=mount)
            except ValueError:
                raise ValueError(f"Wysokość {offset:+.0f} mm: noga {leg.upper()} "
                                 "poza zasięgiem") from None
            legs[leg] = dict(zip(JOINT_NAMES, solved))
        commands, clamped = self.geometric_to_commands(legs)
        with self.mutex:
            self.transition = None
            self.target.update(commands)
            self.height_base, self.height_offset = base, float(offset)
        return clamped

    def load_geometric_pose(self, legs):
        """Ustaw cel i bieżącą pozycję od razu z kątów logicznych (np. z trybu Walk).

        Dozwolone tylko przy wyłączonym wysyłaniu, żeby robot nie skoczył.
        """
        if not isinstance(legs, dict):
            raise ValueError("legs: oczekiwano obiektu {noga: {staw: kąt}}")
        commands = {}
        for leg, angles in legs.items():
            if leg not in cfg.LEGS or not isinstance(angles, dict):
                raise ValueError(f"Nieznana noga: {leg!r}")
            for joint in JOINT_NAMES:
                value = angles.get(joint)
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(f"{leg}/{joint}: kąt musi być skończoną liczbą")
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                commands[sid] = correct_angle(sid, float(value))
        with self.mutex:
            if self.link is not None:
                raise ValueError("Najpierw wyłącz wysyłanie do robota")
            self.transition = None
            self._reset_height()
            self.target.update(commands)
            self.current.update(commands)

    def set_sending(self, enabled):
        """Włącz/wyłącz wysyłanie do ESP. RobotLinkBusy, gdy łącze jest zajęte."""
        with self.mutex:
            if enabled and self.link is None:
                link = self.lock_factory()
                try:
                    self.sock = self.socket_factory()
                except OSError:
                    link.close()
                    raise
                self.link = link
                self.last_poll = self.clock()
                print(f"Tryb Servos: wysyłanie do robota WŁ. ({cfg.ESP[0]}:{cfg.ESP[1]})",
                      flush=True)
            elif not enabled and self.link is not None:
                self._close_link()
                print("Tryb Servos: wysyłanie do robota wył.", flush=True)

    def _close_link(self):
        if self.sock is not None:
            self.sock.close()
        self.link.close()
        self.sock = self.link = None

    def close(self):
        with self.mutex:
            if self.link is not None:
                self._close_link()

    # --- pętla ---
    def step(self, elapsed):
        """Przesuń bieżące komendy w stronę celów; wyślij je, jeśli łącze aktywne."""
        max_step = self.max_speed * max(0.0, elapsed)
        with self.mutex:
            move = self.transition
            if move is not None:
                move["elapsed"] += max(0.0, elapsed)
                t = 1.0 if move["duration"] <= 0 else move["elapsed"] / move["duration"]
                s = smoothstep(t)
                for sid, end in move["end"].items():
                    self.current[sid] = move["start"][sid] + (end - move["start"][sid]) * s
                if t >= 1.0:
                    self.transition = None
            else:
                for sid, target in self.target.items():
                    self.current[sid] = move_toward(self.current[sid], target, max_step)
            if self.link is not None and self.clock() - self.last_poll > self.WATCHDOG_SECONDS:
                self._close_link()
                print("Tryb Servos: brak karty symulatora — wysyłanie wyłączone.", flush=True)
            if self.sock is not None:
                angles = {sid: a for sid, a in self.current.items()
                          if sid in cfg.ACTIVE_SERVO_IDS}
                try:
                    send_servos(self.sock, angles, precision=1)
                except OSError as error:
                    print(f"Błąd wysyłania UDP: {error}", flush=True)

    def run(self, stop_event, interval=cfg.LOOP_INTERVAL):
        last = time.monotonic()
        while not stop_event.wait(interval):
            now = time.monotonic()
            self.step(now - last)
            last = now

    # --- odczyt ---
    def snapshot(self, poll=True):
        """Kopia stanu; poll=True odświeża watchdog (karta w trybie Servos żyje)."""
        with self.mutex:
            if poll:
                self.last_poll = self.clock()
            return {"current": dict(self.current), "target": dict(self.target),
                    "sending": self.link is not None,
                    "playing": self.transition is not None,
                    "height_offset": self.height_offset}
