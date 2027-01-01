"""Makes turbulence.csv: strengths and spectra of the turbulence in MIL-F-8785C.

Figure 7 of the specification shows which strength is exceeded with which probability. Its
curves follow from a formula and the numbers in MIL-A-008861A, a specification for loads on
aircraft: at a place there is calm air, or one of two kinds of turbulence, and the strength of
each is distributed like one half of a normal distribution. So nobody has to read them from a
drawing. This needs only Python.

    python turbulence.py --write
    python turbulence.py --check
"""

import math
import sys
from pathlib import Path

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

FOOT = 0.3048

# For each altitude in ft: how often there is turbulence without and with storms, each with its
# strength in ft/s. The specification gives them for layers, and the altitudes are the middles
# of these.
LAYERS = {
    500: (1.0, 2.51, 5.0e-3, 5.04),
    1750: (0.42, 3.02, 3.3e-3, 5.94),
    3750: (0.30, 3.42, 2.0e-3, 8.17),
    7500: (0.15, 3.59, 9.5e-4, 9.22),
    15000: (0.062, 3.27, 2.8e-4, 10.52),
    25000: (0.025, 3.15, 1.1e-4, 11.88),
    35000: (0.011, 2.93, 9.5e-5, 9.84),
    45000: (0.0046, 3.28, 1.15e-4, 8.81),
    55000: (0.0020, 3.82, 7.8e-5, 7.04),
    65000: (0.00088, 2.93, 5.7e-5, 4.33),
    75000: (0.00038, 2.80, 4.4e-5, 1.80),
}
# The seven curves of the figure.
PROBABILITIES = (2e-1, 1e-1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6)


def exceeded(strength, layer):
    """The probability that turbulence is stronger than this."""
    usual, usual_strength, storm, storm_strength = layer
    share = lambda scale: math.erfc(strength / scale / math.sqrt(2))
    return usual * share(usual_strength) + storm * share(storm_strength)


def strength(probability, layer):
    if exceeded(0.0, layer) <= probability:
        return 0.0
    low, high = 0.0, 100.0
    for _ in range(100):
        middle = (low + high) / 2
        low, high = (middle, high) if exceeded(middle, layer) > probability else (low, middle)
    return low


def dryden(x):
    """The spectra along and across the path, for a length and strength of 1."""
    return 2 / math.pi / (1 + x**2), (1 + 3 * x**2) / (1 + x**2) ** 2 / math.pi


def von_karman(x):
    y = (1.339 * x) ** 2
    across = (1 + 8 / 3 * y) / (1 + y) ** (11 / 6) / math.pi
    return 2 / math.pi / (1 + y) ** (5 / 6), across


def make():
    lines = [
        "# Turbulence by MIL-F-8785C, made by turbulence.py.",
        "# curve 1 to 7, then the strength in m/s at each of these altitudes in ft:",
        "altitudes " + " ".join(str(altitude) for altitude in LAYERS),
    ]
    for number, probability in enumerate(PROBABILITIES, 1):
        row = [strength(probability, layer) * FOOT for layer in LAYERS.values()]
        lines.append(f"curve {number} " + " ".join(f"{value:.4f}" for value in row))
    lines.append("# length * wave number, Dryden along and across, von Karman along and across")
    for step in range(-12, 13):
        x = 10 ** (step / 6)
        values = (*dryden(x), *von_karman(x))
        lines.append(f"spectrum {x:.9e} " + " ".join(f"{value:.9e}" for value in values))
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    store(Path(__file__).with_name("turbulence.csv"), make)
