"""Okienko z suwakami postawy i najdłuższym krokiem liczonym na bieżąco.

python -m tools.max_step_window

Te same obliczenia co w tools/max_step.py, zakresy suwaków jak w symulatorze.
Niczego nie wysyła do robota.
"""
import itertools
import queue
import sys
import threading
import tkinter as tk
from tkinter import ttk

from robot import config as cfg
from robot.drive import parameter_specs
from tools.max_step import DIRECTIONS, max_step, safe_steps

SLIDERS = ("x_offset_front", "y_offset_front", "z_height", "step_height")
POLL_MS = 50  # co ile okno odbiera gotowe wyniki


class Calculator(threading.Thread):
    """Liczy w tle kierunek po kierunku, zawsze dla najnowszych ustawień."""

    def __init__(self):
        super().__init__(daemon=True)
        self.stance = None
        self.changed = threading.Event()
        # (ustawienia, kierunek, (krok, co ogranicza)), a na końcu (ustawienia, None, krok
        # bezpieczny w każdym kierunku, także pomiędzy tymi z tabeli)
        self.results = queue.Queue()

    def update(self, stance):
        self.stance = stance
        self.changed.set()

    def run(self):
        waiting = 0  # ile kierunków zostało do policzenia od ostatniej zmiany
        lengths = {}
        for name, direction in itertools.cycle(DIRECTIONS.items()):
            if not waiting:
                self.changed.wait()
            if self.changed.is_set():
                self.changed.clear()
                waiting = len(DIRECTIONS)
            stance = self.stance
            result = max_step(direction, *stance)
            self.results.put((stance, name, result))
            lengths[name] = result[0]
            waiting -= 1
            if not waiting:
                self.find_safe(stance, list(lengths.values()))

    def find_safe(self, stance, lengths):
        safe = None
        if None not in lengths:
            for safe in safe_steps(min(lengths), *stance):
                if self.changed.is_set():
                    return
        if not self.changed.is_set():
            self.results.put((stance, None, safe))


class Window(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Najdłuższy krok")
        self.resizable(False, False)
        self.shown = {}  # kierunek -> (ustawienia, wynik)
        self.safe = None  # (ustawienia, krok bezpieczny w każdym kierunku)
        self.drawn = None  # ustawienia i wyniki, które już widać w oknie
        self.calculator = Calculator()

        settings = ttk.Frame(self, padding=12)
        settings.grid(row=0, column=0, sticky="n")
        self.gait = tk.StringVar(value=cfg.DEFAULT_GAIT)
        gaits = ttk.Frame(settings)
        gaits.pack(anchor="w")
        for name in cfg.GAITS:
            ttk.Radiobutton(gaits, text=name, value=name, variable=self.gait,
                            command=self.recalculate).pack(side="left", padx=(0, 12))
        specs = parameter_specs()
        self.defaults = [specs[name]["default"] for name in SLIDERS]
        self.sliders = []
        for name in SLIDERS:
            spec = specs[name]
            slider = tk.Scale(settings, label=f"{name} [{spec['unit']}]", orient="horizontal",
                              length=300, from_=spec["min"], to=spec["max"],
                              resolution=spec["step"])
            slider.config(command=lambda _: self.recalculate())
            slider.pack(anchor="w", pady=(8, 0))
            self.sliders.append(slider)
        ttk.Button(settings, text="Reset", command=self.reset).pack(anchor="w", pady=(12, 0))

        table = ttk.Frame(self, padding=12)
        table.grid(row=0, column=1, sticky="n")
        for column, title in enumerate(("kierunek", "max krok", "ogranicza")):
            ttk.Label(table, text=title, foreground="gray").grid(row=0, column=column, sticky="w")
        self.rows = {}
        for row, name in enumerate(DIRECTIONS, 1):
            ttk.Label(table, text=name, width=13).grid(row=row, column=0, sticky="w", pady=2)
            self.rows[name] = (ttk.Label(table, width=10), ttk.Label(table, width=30))
            for column, label in enumerate(self.rows[name], 1):
                label.grid(row=row, column=column, sticky="w")
        self.summary = ttk.Label(table, font=("Segoe UI", 12, "bold"))
        self.summary.grid(row=len(DIRECTIONS) + 1, column=0, columnspan=3, sticky="w", pady=(14, 0))

        self.calculator.start()
        self.reset()
        self.show_results()

    def reset(self):
        """Suwaki na wartości z robot/config.py; wybrany chód zostaje."""
        for slider, value in zip(self.sliders, self.defaults):
            slider.set(value)
        self.recalculate()

    def recalculate(self):
        self.stance = (self.gait.get(), *(slider.get() for slider in self.sliders))
        self.calculator.update(self.stance)

    def show_results(self):
        self.after(POLL_MS, self.show_results)
        while not self.calculator.results.empty():
            stance, name, result = self.calculator.results.get()
            if name is None:
                self.safe = (stance, result)
            else:
                self.shown[name] = (stance, result)
        if (self.stance, self.shown, self.safe) == self.drawn:
            return
        self.drawn = (self.stance, dict(self.shown), self.safe)
        ready = [name for name, (stance, _) in self.shown.items() if stance == self.stance]
        for name, (_, (length, problem)) in self.shown.items():
            color = "black" if name in ready else "gray"  # szary: jeszcze dla starych ustawień
            for label, text in zip(self.rows[name],
                                   ("brak" if length is None else f"{length} mm", problem)):
                label.config(text=text, foreground=color)
        if self.safe is None or self.safe[0] != self.stance:
            self.summary.config(text="liczę…", foreground="gray")
        else:
            safe = self.safe[1]
            self.summary.config(foreground="black", text=(
                "Nawet krok w miejscu się nie mieści" if safe is None
                else f"Bezpiecznie w każdym kierunku,\ntakże pośrednim: {safe} mm"))


if __name__ == "__main__":
    sys.setswitchinterval(0.0005)  # liczenie w tle częściej oddaje procesor oknu
    Window().mainloop()
