"""Local HTML simulator. Run: python simulator.py (no pygame required).
Serwer HTTP: strona z katalogu simulator/ i jej zapytania. Ruch liczy robot/drive.py,
a obraz robota robot/preview.py.
Pomarańczowy: osiągnięty limit serwa. Turkusowy pierścień: zadana pozycja stopy. 
Podgląd wszystkich 12 serw.
Oba tryby wysyłają do ESP tylko po włączeniu przełącznika Robot w górnym pasku i
zajmują wtedy łącze (robot/link_lock.py): Walk (w interfejsie: Drive) chodzi robotem
z pada lub klawiatury (robot/live_drive.py), Servos (w interfejsie: Pose) wysyła suwaki
serw, pozy i sekwencje (robot/servo_driver.py).
Parametry chodu można zmieniać na żywo w panelu symulatora.
Model pokazuje kinematykę bez fizyki i kolizji."""

import argparse
import json
import signal
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

from robot import config as cfg
from robot import motion
from robot import poses as pose_library
from robot import stances as stance_library
from robot.drive import parameter_specs, read_parameters, resolve_pose_request
from robot.full_speed import keep_full_speed
from robot.link_lock import RobotLinkBusy
from robot.live_drive import LiveDrive
from robot.motion import JOINT_NAMES
from robot.preview import manual_frame, simulate
from robot.servo_driver import ServoDriver, servo_specs
from robot.servos import command_to_geometric
from robot.step_limits import CACHE_FILE as STEP_LIMITS_FILE, StepLimits

ASSETS = Path(__file__).resolve().parent / "simulator"
# Pliki interfejsu serwowane z katalogu simulator/ (także podkatalogi, np. js/).
ASSET_TYPES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css",
               ".svg": "image/svg+xml", ".woff2": "font/woff2", ".json": "application/json"}


def asset_file(url_path):
    """(plik, typ MIME) dla ścieżki URL albo None, gdy pliku nie ma lub leży
    poza katalogiem simulator/. Parametry zapytania (?v=...) są pomijane."""
    relative = unquote(urlsplit(url_path).path).lstrip("/") or "index.html"
    candidate = (ASSETS / relative).resolve()
    mime = ASSET_TYPES.get(candidate.suffix)
    if mime is None or ASSETS not in candidate.parents or not candidate.is_file():
        return None
    return candidate, mime


SERVO_DRIVER = ServoDriver()
LIVE_DRIVE = LiveDrive(last_sent=SERVO_DRIVER.last_sent)


def drive_request(path, data, live=LIVE_DRIVE):
    """Obsługa POST /api/drive/*: tryb Drive z włączonym robotem (LIVE)."""
    owner = data.get("owner")
    if type(owner) is not str or not owner:
        raise ValueError("owner: oczekiwano identyfikatora karty")
    if path == "/api/drive/start":
        return live.start(owner, data)
    if path == "/api/drive/frame":
        return live.update(owner, resolve_pose_request(data))
    if path == "/api/drive/stop":
        return live.stop(owner)
    raise LookupError(path)


def target_geometric(driver):
    """Bieżące cele suwaków jako kąty logiczne {noga: {staw: kąt}}."""
    target = driver.snapshot(poll=False)["target"]
    return {leg: {joint: command_to_geometric(joints[joint][cfg.SERVO_ID],
                                              target[joints[joint][cfg.SERVO_ID]])
                  for joint in JOINT_NAMES}
            for leg, joints in cfg.LEGS.items()}


def servo_request(path, data, driver=SERVO_DRIVER, poses_file=None):
    """Obsługa POST /api/servos/*; zwraca klatkę trybu Servos."""
    extra = {}
    if path == "/api/servos/save-pose":
        poses = pose_library.save_pose(data.get("name"), target_geometric(driver), poses_file)
        extra = {"poses": sorted(poses), "notice": f"Saved pose {data['name'].strip()!r}"}
    elif path == "/api/servos/delete-pose":
        poses = pose_library.delete_pose(data.get("name"), poses_file)
        extra = {"poses": sorted(poses), "notice": f"Deleted pose {data['name']!r}"}
    elif path == "/api/servos/play-pose":
        name = data.get("name")
        duration, clamped = driver.move_to(pose_library.get_pose(name, poses_file),
                                           data.get("duration", 1.0))
        extra = {"notice": f"Moving to {name!r} in {duration:.1f} s"
                 + (f" · clamped to limits: {', '.join(clamped)}" if clamped else "")}
    elif path == "/api/servos/play-start":
        # Jak "start-pose", ale płynnie i z blokadą: po zatrzymaniu ruchu przyciskiem.
        driver.move_to(stance_library.start_legs(), cfg.POSE_TRANSITION_SECONDS)
        extra = {"notice": "Back to the start pose"}
    elif path == "/api/servos/save-sequence":
        sequences = pose_library.save_sequence(data.get("name"), data.get("steps"), poses_file)
        extra = {"sequences": sequences,
                 "notice": f"Saved sequence {data['name'].strip()!r}"}
    elif path == "/api/servos/delete-sequence":
        sequences = pose_library.delete_sequence(data.get("name"), poses_file)
        extra = {"sequences": sequences, "notice": f"Deleted sequence {data['name']!r}"}
    elif path == "/api/servos/play-sequence":
        # Kroki z edytora (także niezapisane); nazwa tylko do wyświetlenia.
        name = data.get("name") or "(unsaved)"
        count, clamped = driver.play_sequence(
            name, pose_library.resolve_steps(data.get("steps"), poses_file))
        extra = {"notice": f"Playing {name!r}: {count} steps"
                 + (f" · clamped to limits: {', '.join(clamped)}" if clamped else "")}
    elif path == "/api/servos/stop":
        driver.stop()
        extra = {"notice": "Stopped"}
    elif path == "/api/servos/offset":
        driver.set_feet_offset(data.get("offset"))
    elif path == "/api/servos/height":
        driver.set_height(data.get("offset"))
    elif path == "/api/servos/targets":
        driver.set_targets(data.get("angles"))
    elif path == "/api/servos/feet":
        extra = {"feet_errors": driver.set_feet(data.get("feet"))}
    elif path == "/api/servos/start-pose":
        driver.load_start_pose()
    elif path == "/api/servos/load-pose":
        driver.load_geometric_pose(data.get("legs"))
    elif path == "/api/servos/sending":
        if type(data.get("enabled")) is not bool:
            raise ValueError("enabled: oczekiwano true/false")
        driver.set_sending(data["enabled"])
    elif path != "/api/servos/frame":
        raise LookupError(path)
    frame = manual_frame(driver.snapshot(), data.get("odometry"), data.get("gait"),
                         getattr(driver, "contacts", None))
    # pamięć postawy (wspólna dla kart)
    driver.contacts = frame["support"]["feet"] + frame["support"]["body"]
    frame.update(extra)
    return frame


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/api/servos":
            self.respond(200, json.dumps(servo_specs()).encode(), "application/json")
            return
        if self.path == "/api/gaits":
            self.respond(200, json.dumps({"names": list(cfg.GAITS),
                                         "default": cfg.DEFAULT_GAIT}).encode(), "application/json")
            return
        if self.path == "/api/stances":
            self.respond(200, json.dumps(stance_library.load_stances()).encode(), "application/json")
            return
        if self.path == "/api/parameters":
            self.respond(200, json.dumps(parameter_specs()).encode(), "application/json")
            return
        if self.path == "/api/poses":
            try:
                library = {"poses": sorted(pose_library.load_poses()),
                           "sequences": pose_library.load_sequences()}
            except ValueError as error:
                self.respond(400, json.dumps({"error": str(error)}).encode(), "application/json")
                return
            self.respond(200, json.dumps(library).encode(), "application/json")
            return
        asset = asset_file(self.path)
        if not asset:
            self.send_error(404)
            return
        self.respond(200, asset[0].read_bytes(), asset[1])

    def do_POST(self):
        if (self.path not in ("/api/frame", "/api/stances")
                and not self.path.startswith(("/api/servos/", "/api/drive/"))):
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 65536:  # a Drive state with MAX_STEPS sequence steps fits
                raise ValueError("Nieprawidłowy rozmiar żądania")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("Oczekiwano obiektu JSON")
            frame = (simulate(resolve_pose_request(data)) if self.path == "/api/frame"
                     else save_stance(data) if self.path == "/api/stances"
                     else drive_request(self.path, data) if self.path.startswith("/api/drive/")
                     else servo_request(self.path, data))
            self.respond(200, json.dumps(frame).encode(), "application/json")
        except LookupError:
            self.send_error(404)
        except RobotLinkBusy as error:
            self.respond(409, json.dumps({"error": str(error)}).encode(), "application/json")
        except OSError as error:
            self.respond(500, json.dumps({"error": f"Gniazdo UDP: {error}"}).encode(),
                         "application/json")
        except (ValueError, TypeError) as error:
            self.respond(400, json.dumps({"error": str(error)}).encode(), "application/json")

    def respond(self, status, content, mime):
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def log_message(self, *args):
        pass


class Server(ThreadingHTTPServer):
    request_queue_size = 64  # the page asks for all its files at once; with 5 some were refused


def save_stance(data):
    """Suwaki z przeglądarki jako postawa "name"; zwraca wszystkie postawy."""
    read_parameters(data)  # zakresy suwaków
    return stance_library.save_stance(data.get("name"), data)


def stop_like_ctrl_c(signum, frame):
    """kill / pkill (np. skrót "Hexapod stop" w Termuxie) kończy pracę jak Ctrl+C."""
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, stop_like_ctrl_c)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    server = Server(("127.0.0.1", args.port), Handler)
    keep_full_speed()
    stop = threading.Event()
    loops = [threading.Thread(target=driver.run, args=(stop,), daemon=True)
             for driver in (SERVO_DRIVER, LIVE_DRIVE)]
    for loop in loops:
        loop.start()
    sys.setswitchinterval(0.0005)  # a request from the page must not hold up the robot
    stances = stance_library.load_stances()  # Normal first, the page opens with it
    motion.find_longest_step = step_limits = StepLimits(
        [stances["normal"]] + [stance for name, stance in stances.items() if name != "normal"],
        cache_file=STEP_LIMITS_FILE)
    print(f"Symulator: http://127.0.0.1:{args.port} — Ctrl+C kończy pracę", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        LIVE_DRIVE.shutdown()  # the robot finishes its step before the loop ends
        stop.set()
        for loop in loops:
            loop.join(1.0)
        step_limits.close()
        SERVO_DRIVER.close()
        server.server_close()
