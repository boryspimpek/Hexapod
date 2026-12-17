"""Pełna prędkość procesu w tle (Windows)."""
import ctypes
import sys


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
