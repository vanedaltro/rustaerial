"""Steady wind and the standard atmosphere."""

from . import FOOT, Case

# JSBSim's density is higher by 9e-6, because its constants are rounded in another way. This is the
# limit of with_jsbsim.py, which explains it.
AIR = 2e-5
WIND = 1e-9

NAMES = {
    "atmosphere/T-R": AIR,
    "atmosphere/P-psf": AIR,
    "atmosphere/rho-slugs_ft3": AIR,
    "atmosphere/a-fps": AIR,
    "atmosphere/delta-T": 0.0,
    "atmosphere/total-wind-north-fps": WIND,
    "atmosphere/total-wind-east-fps": WIND,
    "atmosphere/total-wind-down-fps": WIND,
    "atmosphere/gust-north-fps": WIND,
    "atmosphere/gust-east-fps": WIND,
    "atmosphere/gust-down-fps": WIND,
    "atmosphere/p-turb-rad_sec": WIND,
    "atmosphere/q-turb-rad_sec": WIND,
    "atmosphere/r-turb-rad_sec": WIND,
    "velocities/p-aero-rad_sec": WIND,
    "velocities/q-aero-rad_sec": WIND,
    "velocities/r-aero-rad_sec": WIND,
    "velocities/vt-fps": WIND,
}


def steady(height, wind):
    """Wind to the north, east and down in ft/s."""
    named = zip(("north", "east", "down"), wind)
    wind = {f"atmosphere/wind-{axis}-fps": value for axis, value in named}
    start = {"h-sl-ft": height, "u-fps": 200.0, "v-fps": 12.0, "w-fps": 17.0, "p-rad_sec": 0.2}
    return Case(f"steady wind at {height * FOOT:.0f} m", wind, wind, start, NAMES)


CASES = [
    steady(0.0, (0.0, 0.0, 0.0)),
    steady(1000.0, (11.0, -7.0, 3.0)),
    steady(30000.0, (-60.0, 0.0, 0.0)),
    steady(100000.0, (0.0, 25.0, -2.0)),
]
