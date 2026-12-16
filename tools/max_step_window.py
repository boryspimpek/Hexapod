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
from simulator import parameter_specs
from tools.max_step import DIRECTIONS, max_step

SLIDERS = ("x_offset_front", "y_offset_front", "z_height", "step_height")
POLL_MS = 50  # co ile okno odbiera gotowe wyniki


class Calculator(threading.Thread):
    """Liczy w tle kierunek po kierunku, zawsze dla najnowszych ustawień."""

    def __init__(self):
        super().__init__(daemon=True)
        self.stance = None
        self.changed = threading.Event()
        self.results = queue.Queue()  # (ustawienia, kierunek, (krok, co ogranicza))

    def update(self, stance):
        self.stance = stance
        self.changed.set()

    def run(self):
        waiting = 0  # ile kierunków zostało do policzenia od ostatniej zmiany
        for name, direction in itertools.cycle(DIRECTIONS.items()):
            if not waiting:
                self.changed.wait()
            if self.changed.is_set():
                self.changed.clear()
                waiting = len(DIRECTIONS)
            stance = self.stance
            self.results.put((stance, name, max_step(direction, *stance)))
            waiting -= 1


class Window(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Najdłuższy krok")
        self.resizable(False, False)
        self.shown = {}  # kierunek -> (ustawienia, wynik)
        self.drawn = None  # ustawienia i wyniki, które już widać w tabeli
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
            self.shown[name] = (stance, result)
        if (self.stance, self.shown) == self.drawn:
            return
        self.drawn = (self.stance, dict(self.shown))
        ready = [name for name, (stance, _) in self.shown.items() if stance == self.stance]
        for name, (_, (length, problem)) in self.shown.items():
            color = "black" if name in ready else "gray"  # szary: jeszcze dla starych ustawień
            for label, text in zip(self.rows[name],
                                   ("brak" if length is None else f"{length} mm", problem)):
                label.config(text=text, foreground=color)
        if len(ready) < len(DIRECTIONS):
            self.summary.config(text="liczę…", foreground="gray")
        else:
            lengths = [length for _, (length, _) in self.shown.values()]
            self.summary.config(foreground="black", text=(
                "Nawet krok w miejscu się nie mieści" if None in lengths
                else f"Bezpiecznie w każdym kierunku: {min(lengths)} mm"))


if __name__ == "__main__":
    sys.setswitchinterval(0.0005)  # liczenie w tle częściej oddaje procesor oknu
    Window().mainloop()
