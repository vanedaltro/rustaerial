"""Makes atmosphere-jsbsim.csv: the standard atmosphere as JSBSim computes it.

A second source beside the printed table. JSBSim runs as a separate program, in
the version of conformance/references/requirements.txt.

    python atmosphere.py --write
    python atmosphere.py --check
"""

import sys
import tempfile
from pathlib import Path

import jsbsim

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

FOOT = 0.3048
POUND = 4.4482216152605  # N
SLUG = POUND / FOOT  # kg
RANKINE = 5 / 9

# JSBSim needs a vehicle, but only its air is of interest.
VEHICLE = """<?xml version="1.0"?>
<fdm_config name="point" version="2.0" release="ALPHA">
  <metrics>
    <wingarea unit="FT2">1</wingarea>
    <wingspan unit="FT">1</wingspan>
    <chord unit="FT">1</chord>
    <location name="AERORP" unit="FT"><x>0</x><y>0</y><z>0</z></location>
  </metrics>
  <mass_balance>
    <ixx unit="SLUG*FT2">1</ixx>
    <iyy unit="SLUG*FT2">1</iyy>
    <izz unit="SLUG*FT2">1</izz>
    <emptywt unit="LBS">10</emptywt>
    <location name="CG" unit="FT"><x>0</x><y>0</y><z>0</z></location>
  </mass_balance>
  <ground_reactions/>
  <aerodynamics/>
</fdm_config>
"""


def make():
    lines = [
        f"# The standard atmosphere of JSBSim {jsbsim.__version__}, made by atmosphere.py.",
        "# altitude m, temperature K, pressure Pa, density kg/m^3, speed of sound m/s",
    ]
    jsbsim.FGJSBBase().debug_lvl = 0
    with tempfile.TemporaryDirectory() as folder:
        (Path(folder) / "point").mkdir()
        (Path(folder) / "point" / "point.xml").write_text(VEHICLE, encoding="utf-8")
        fdm = jsbsim.FGFDMExec(folder)
        if not fdm.load_model_with_paths("point", folder, folder, folder, True):
            raise SystemExit("JSBSim could not load the vehicle")
        for altitude in range(-4000, 86001, 2000):
            fdm["ic/terrain-elevation-ft"] = -20000
            fdm["ic/h-sl-ft"] = altitude / FOOT
            if not fdm.run_ic():
                raise SystemExit(f"JSBSim refused {altitude} m")
            row = [
                fdm["position/h-sl-ft"] * FOOT,
                fdm["atmosphere/T-R"] * RANKINE,
                fdm["atmosphere/P-psf"] * POUND / FOOT**2,
                fdm["atmosphere/rho-slugs_ft3"] * SLUG / FOOT**3,
                fdm["atmosphere/a-fps"] * FOOT,
            ]
            if abs(row[0] - altitude) > 1e-3:
                raise SystemExit(f"JSBSim is at {row[0]} m instead of {altitude} m")
            lines.append(",".join(f"{value:.9g}" for value in [altitude, *row[1:]]))
    return "\n".join(lines) + "\n"


store(Path(__file__).resolve().with_name("atmosphere-jsbsim.csv"), make)
