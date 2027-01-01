"""Makes weather-jsbsim.csv: the air of JSBSim on days that differ from the standard.

    python weather.py --write
    python weather.py --check
"""

import sys
from pathlib import Path

import jsbsim

REPOSITORY = Path(__file__).resolve().parents[4]
# For the module that all scripts with reference programs share.
sys.path.insert(0, str(REPOSITORY / "conformance/references"))
from common import store

FOOT = 0.3048
POUND = 4.4482216152605  # N
SLUG = POUND / FOOT  # kg
RANKINE = 5 / 9
PSF = POUND / FOOT**2  # Pa

# How much warmer it is everywhere and at sea level in K, the pressure at sea level in Pa, and the
# vapour in the air in millionths of its mass.
DAYS = [
    (20, 0, 101325, 0),  # the hot day of the specification
    (-35, 0, 101325, 0),
    (0, 25, 101325, 0),
    (0, -40, 101325, 0),
    (0, 0, 95000, 0),
    (0, 0, 101325, 5000),
    # JSBSim limits new vapour by the pressure altitude, so that must not be above the real one.
    (30, 0, 102500, 35000),
    (-12, 30, 103800, 20000),
    # The coldest days.
    (-60, 0, 101325, 0),
    (-90, 0, 101325, 0),
    (-50, -40, 101325, 0),
]
ALTITUDES = [-4000, 0, 500, 1000, 3000, 5000, 9000, 12000, 15000, 25000, 40000, 49000, 60000, 80000]

COLUMNS = {
    "T-R": RANKINE,
    "P-psf": PSF,
    "rho-slugs_ft3": SLUG / FOOT**3,
    "a-fps": FOOT,
    "density-altitude": FOOT,
    "pressure-altitude": FOOT,
    "vapor-pressure-psf": PSF,
    "RH": 0.01,
    "dew-point-R": RANKINE,
}


def make():
    lines = [
        f"# The air of JSBSim {jsbsim.__version__} on other days, made by weather.py.",
        "# The day: offset K, graded offset K, pressure at sea level Pa, vapour."
        " The place: altitude m.",
        "# temperature K, pressure Pa, density kg/m^3, speed of sound m/s, density altitude m,",
        "# pressure altitude m, pressure of the vapour Pa, relative humidity, dew point K",
    ]
    jsbsim.FGJSBBase().debug_lvl = 0
    for offset, graded, pressure, vapor in DAYS:
        program = jsbsim.FGFDMExec(str(REPOSITORY / "conformance/jsbsim"))
        program.set_debug_level(0)
        program.disable_output()
        program.load_model("brick")
        program.run_ic()
        program["atmosphere/delta-T"] = offset / RANKINE
        program["atmosphere/SL-graded-delta-T"] = graded / RANKINE
        program["atmosphere/P-sl-psf"] = pressure / PSF
        program.suspend_integration()
        for altitude in ALTITUDES:
            program["position/h-sl-ft"] = altitude / FOOT
            # It limits the vapour by the saturation of the run before, and never gives it back.
            for _ in range(3):
                program.run()
            program["atmosphere/vapor-fraction-ppm"] = vapor
            for _ in range(3):
                program.run()
            if abs(program["position/h-sl-ft"] * FOOT - altitude) > 1e-3:
                raise SystemExit(f"JSBSim is not at {altitude} m")
            row = [program[f"atmosphere/{name}"] * unit for name, unit in COLUMNS.items()]
            day = [offset, graded, pressure, vapor * 1e-6, altitude]
            lines.append(",".join(f"{value:.9g}" for value in [*day, *row]))
    return "\n".join(lines) + "\n"


store(Path(__file__).resolve().with_name("weather-jsbsim.csv"), make)
