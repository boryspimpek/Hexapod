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
from .poses import leg_from_foot
from .servos import JOINTS, apply_offsets, correct_angle, limit_angle
from .transport import open_socket, send_servos


def command_to_geometric(servo_id, command):
    """Komenda serwa -> kąt logiczny (konwencja IK/FK, bez trimu i inwersji)."""
    data = JOINTS[servo_id]
    angle = command - data[cfg.TRIM]
    return 180.0 - angle if data[cfg.INVERTED] else angle


def command_feet(commands):
    """Komendy serw {id: kąt} -> stopy {noga: [x, y, z]} w osiach celu IK nogi."""
    feet = {}
    for leg, joints in cfg.LEGS.items():
        angles = [command_to_geometric(joints[j][cfg.SERVO_ID], commands[joints[j][cfg.SERVO_ID]])
                  for j in JOINT_NAMES]
        feet[leg] = list(forward_kinematics(angles, cfg.l_coxa, cfg.l_femur, cfg.l_tibia,
                                            mount_angle=cfg.COXA_MOUNT_ANGLES[leg])[3])
    return feet


def start_pose():
    """Komendy pozycji startowej z configu (IK, inwersja, trim, limity)."""
    return dict(calculate_frame()["servos"])


def start_legs():
    """Pozycja startowa jako kąty logiczne {noga: {staw: kąt}}."""
    commands = start_pose()
    return {leg: {joint: command_to_geometric(joints[joint][cfg.SERVO_ID],
                                              commands[joints[joint][cfg.SERVO_ID]])
                  for joint in JOINT_NAMES} for leg, joints in cfg.LEGS.items()}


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
        self.sequence = None  # {"name", "steps": [(komendy, czas, pozycja)], "index"}
        self.stopped = False  # odtwarzanie przerwane przez stop(), od tego czasu nic nie ruszyło
        # Grupa "All legs": stopy bazowe {noga: [x, y, z]} i ich wspólne przesunięcie [mm].
        self.offset_base, self.feet_offset = None, [0.0, 0.0, 0.0]
        self.link = self.sock = None
        self.last_sent = {}  # ostatnie komendy wysłane do robota (wspólne z robot/live_drive.py)
        self.last_poll = clock()
        self.mutex = threading.Lock()

    # --- sterowanie ---
    def set_feet(self, feet):
        """feet: {noga: [x, y, z]} w osiach celu IK nogi (jak "feet" w poses.json).

        Kąty z IK. Noga ze stopą poza zasięgiem albo wymagającą kąta poza
        limitem zostaje, gdzie była; zwraca {noga: komunikat} dla takich nóg.
        Sprawdzana jest tylko przesuwana noga, nie pozostałe.
        """
        if not isinstance(feet, dict) or not feet:
            raise ValueError("feet: oczekiwano niepustego obiektu {noga: [x, y, z]}")
        commands, errors = {}, {}
        for leg, point in feet.items():
            if leg not in cfg.LEGS:
                raise ValueError(f"Nieznana noga: {leg!r}")
            try:
                angles = leg_from_foot(leg, point)
            except ValueError as error:
                errors[leg] = str(error)
                continue
            for joint in JOINT_NAMES:
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                commands[sid] = correct_angle(sid, angles[joint])
        if commands:
            with self.mutex:
                self._stop_playback()
                self._reset_offset()
                self.target.update(commands)
        return errors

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
            self._stop_playback()  # ręczny suwak przerywa odtwarzanie
            self._reset_offset()
            self.target.update(parsed)

    def load_start_pose(self):
        with self.mutex:
            self._stop_playback()
            self._reset_offset()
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
            self.sequence = None
            duration = self._begin_move(commands, float(duration))
        return duration, clamped

    def play_sequence(self, name, steps):
        """Odtwórz po kolei [(kąty logiczne, czas, nazwa pozycji)], raz.

        Każdy krok to przejście jak w move_to, od miejsca, w którym skończył
        się poprzedni. Zwraca (liczba kroków, przycięte stawy "krok N: noga/staw").
        """
        if not steps:
            raise ValueError("Sekwencja: brak kroków")
        planned, clamped = [], []
        for number, (legs, duration, pose) in enumerate(steps, 1):
            if type(duration) not in (int, float) or not math.isfinite(duration) or duration < 0:
                raise ValueError(f"Krok {number}: oczekiwano liczby sekund >= 0")
            commands, limited = self.geometric_to_commands(legs)
            planned.append((commands, float(duration), pose))
            clamped += [f"{number}: {joint}" for joint in limited]
        with self.mutex:
            self.sequence = {"name": name, "steps": planned, "index": 0}
            self._begin_move(*planned[0][:2])
        return len(planned), clamped

    def stop(self):
        """Zatrzymaj odtwarzanie tam, gdzie serwa są teraz."""
        with self.mutex:
            stopped = self.stopped or self.transition is not None
            self._stop_playback()
            self.stopped = stopped
            self.target = dict(self.current)

    def _begin_move(self, commands, duration):
        """Start przejścia z bieżącej pozycji (mutex trzymany); zwraca faktyczny czas."""
        start = dict(self.current)
        largest = max(abs(commands[sid] - start[sid]) for sid in commands)
        # smoothstep ma w połowie 1.5x średnią prędkość
        duration = max(duration, 1.5 * largest / self.max_speed)
        self._reset_offset()
        self.stopped = False
        self.target.update(commands)
        self.transition = {"start": start, "end": dict(self.target),
                           "elapsed": 0.0, "duration": duration}
        return duration

    def _stop_playback(self):
        self.transition = self.sequence = None
        self.stopped = False

    def _reset_offset(self):
        """Nowa pozycja z innego źródła: grupa "All legs" liczy od niej od zera."""
        self.offset_base, self.feet_offset = None, [0.0, 0.0, 0.0]

    def set_feet_offset(self, offset):
        """Przesuń wszystkie stopy o [dx, dy, dz] mm (osie nóg) względem pozycji bazowej.

        x: do przodu, y: na zewnątrz (szerzej), z: w górę (korpus w dół); tak samo
        dla każdej nogi, jak suwaki XYZ. Bazą są stopy z chwili pierwszego ruchu;
        każda inna zmiana celu (suwak, poza, start) ustala nową bazę. Wszystko albo
        nic: ValueError z nazwą nogi, gdy któraś stopa wyjdzie poza zasięg lub limit.
        """
        if (not isinstance(offset, (list, tuple)) or len(offset) != 3
                or not all(type(v) in (int, float) and math.isfinite(v) for v in offset)):
            raise ValueError("offset: oczekiwano [dx, dy, dz] w mm")
        offset = [float(v) for v in offset]
        with self.mutex:
            base = self.offset_base
            target = dict(self.target)
        if base is None:
            base = command_feet(target)
        commands = {}
        for leg, (x, y, z) in base.items():
            try:
                angles = leg_from_foot(leg, [x + offset[0], y + offset[1], z + offset[2]])
            except ValueError as error:
                shown = ", ".join(f"{v:+.0f}" for v in offset)
                raise ValueError(f"All legs [{shown}] mm: {error}") from None
            for joint in JOINT_NAMES:
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                commands[sid] = correct_angle(sid, angles[joint])
        with self.mutex:
            self._stop_playback()
            self.target.update(commands)
            self.offset_base, self.feet_offset = base, offset

    def set_height(self, offset):
        """Korpus w górę (+) / w dół (-) o `offset` mm: wszystkie stopy o -offset w z."""
        if type(offset) not in (int, float) or not math.isfinite(offset):
            raise ValueError("offset: oczekiwano skończonej liczby [mm]")
        self.set_feet_offset([0.0, 0.0, -float(offset)])
        return []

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
            self._stop_playback()
            self._reset_offset()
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
                if self.transition is None:
                    # Robot rusza z miejsca, w którym go zostawiliśmy, a nie skokiem.
                    self.current.update(self.last_sent)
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
                    self._next_sequence_step()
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
                    self.last_sent.update(angles)
                except OSError as error:
                    print(f"Błąd wysyłania UDP: {error}", flush=True)

    def run(self, stop_event, interval=cfg.LOOP_INTERVAL):
        last = time.monotonic()
        while not stop_event.wait(interval):
            now = time.monotonic()
            self.step(now - last)
            last = now

    def _next_sequence_step(self):
        """Po końcu przejścia: następny krok sekwencji albo jej koniec (mutex trzymany)."""
        sequence = self.sequence
        if sequence is None:
            return
        sequence["index"] += 1
        if sequence["index"] >= len(sequence["steps"]):
            self.sequence = None
            return
        self._begin_move(*sequence["steps"][sequence["index"]][:2])

    # --- odczyt ---
    def snapshot(self, poll=True):
        """Kopia stanu; poll=True odświeża watchdog (karta w trybie Servos żyje)."""
        with self.mutex:
            if poll:
                self.last_poll = self.clock()
            return {"current": dict(self.current), "target": dict(self.target),
                    "sending": self.link is not None,
                    "playing": self.transition is not None, "stopped": self.stopped,
                    "sequence": None if self.sequence is None else {
                        "name": self.sequence["name"], "step": self.sequence["index"] + 1,
                        "count": len(self.sequence["steps"]),
                        "pose": self.sequence["steps"][self.sequence["index"]][2]},
                    "feet_offset": list(self.feet_offset),
                    "height_offset": -self.feet_offset[2]}
