"""Temperature, pressure and humidity that differ from the standard."""

from . import FOOT, Case
from .steady import AIR

# JSBSim's altitudes of a pressure or density come from its own air, which has 9e-6 more density. So
# they differ by less than half a foot, and this is 1e-4 of the lowest altitude here.
ALTITUDE = 1e-4

NAMES = {
    "atmosphere/T-R": AIR,
    "atmosphere/P-psf": AIR,
    "atmosphere/rho-slugs_ft3": AIR,
    "atmosphere/a-fps": AIR,
    "atmosphere/delta-T": 1e-12,
    "atmosphere/P-sl-psf": AIR,
    "atmosphere/T-sl-R": AIR,
    "atmosphere/rho-sl-slugs_ft3": AIR,
    "atmosphere/a-sl-fps": AIR,
    "atmosphere/theta": AIR,
    "atmosphere/delta": AIR,
    "atmosphere/sigma": AIR,
    "atmosphere/a-ratio": AIR,
    "atmosphere/vapor-pressure-psf": AIR,
    "atmosphere/saturated-vapor-pressure-psf": AIR,
    "atmosphere/vapor-fraction-ppm": AIR,
    "atmosphere/RH": AIR,
    "atmosphere/dew-point-R": AIR,
    "atmosphere/density-altitude": ALTITUDE,
    "atmosphere/pressure-altitude": ALTITUDE,
    # What the air does to the speeds that an aircraft knows.
    "velocities/mach": AIR,
    "velocities/vc-fps": AIR,
    "velocities/ve-fps": AIR,
    "aero/qbar-psf": AIR,
}


def weather(name, metres, **changes):
    """Changes by their names in JSBSim, with _ in the place of -."""
    changes = {f"atmosphere/{key.replace('_', '-')}": value for key, value in changes.items()}
    start = {"h-sl-ft": metres / FOOT, "u-fps": 200.0, "v-fps": 12.0, "w-fps": 17.0}
    return Case(f"{name} at {metres} m", changes, changes, start, NAMES)


# Too much vapour for this altitude. We show what was asked for, and JSBSim what is left of it.
WET = weather("wet day", 2000, vapor_fraction_ppm=30000.0)
WET.read = {name: limit for name, limit in NAMES.items() if not name.endswith("-ppm")}

CASES = [
    # The scenario of the specification: 20 K are 36 degrees Rankine.
    weather("hot day", 1000, delta_T=36.0),
    weather("hot day", 15000, delta_T=36.0),
    weather("cold ground", 3000, SL_graded_delta_T=-50.0),
    weather("low pressure", 1000, P_sl_psf=2000.0),
    weather("humid day", 1000, vapor_fraction_ppm=7000.0),
    WET,
    weather(
        "all together",
        1500,
        delta_T=40.0,
        SL_graded_delta_T=-10.0,
        P_sl_psf=2080.0,
        vapor_fraction_ppm=5000.0,
    ),
]
