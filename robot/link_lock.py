"""Wyłączność łącza z robotem: tylko jeden program naraz wysyła komendy do ESP.

Blokadą jest gniazdo TCP zbindowane na 127.0.0.1:LINK_LOCK_PORT. System
zwalnia je automatycznie, także po awarii lub zabiciu procesu, więc nie ma
"wiszących" plików blokady. Działa w obrębie jednego komputera.
"""
import socket

from . import config as cfg


class RobotLinkBusy(RuntimeError):
    """Inny program (main.py, symulator, narzędzia) już steruje robotem."""


def acquire_robot_link(port=None):
    """Zajmij łącze; zwraca gniazdo-blokadę (close() = zwolnienie)."""
    port = cfg.LINK_LOCK_PORT if port is None else port
    lock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):  # Windows: bez tego bind może się zdublować
        lock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    try:
        lock.bind(("127.0.0.1", port))
    except OSError as error:
        lock.close()
        raise RobotLinkBusy(
            "Robotem steruje już inny program (main.py, symulator z włączonym "
            "wysyłaniem lub narzędzie z tools/). Zamknij go albo wyłącz w nim "
            "wysyłanie do robota.") from error
    return lock
