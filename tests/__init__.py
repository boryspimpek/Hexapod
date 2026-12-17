"""The tests use the stances from robot/config.py, not those saved in the simulator."""
from pathlib import Path

from robot import stances

stances.STANCES_FILE = Path(__file__).parent / "no-saved-stances.json"
