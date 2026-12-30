"""Thrust and power of a propeller: from JSBSim, and as measured in a wind tunnel.

Both read propeller.toml of the case, which our engine reads too.
"""

import math
import tempfile
from pathlib import Path

from common import Problem, read_toml

FOOT = 0.3048  # m
POUND = 4.4482216152605  # N
SLUG = POUND / FOOT  # kg
WATT = 1.0 / (FOOT * POUND)  # ft lbf/s

# JSBSim needs a vehicle around the propeller. Its thrust points forward.
VEHICLE = """<?xml version="1.0"?>
<fdm_config name="stand" version="2.0" release="ALPHA">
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
  <propulsion>
    <engine file="motor">
      <thruster file="propeller">
        <location unit="FT"><x>0</x><y>0</y><z>0</z></location>
        <orient unit="DEG"><roll>0</roll><pitch>0</pitch><yaw>0</yaw></orient>
        <sense>1</sense>
      </thruster>
    </engine>
  </propulsion>
  <aerodynamics/>
</fdm_config>
"""

MOTOR = """<?xml version="1.0"?>
<electric_engine name="motor">
  <power unit="WATTS">5000</power>
</electric_engine>
"""

PROPELLER = """<?xml version="1.0"?>
<propeller name="propeller" version="1.1">
  <ixx unit="SLUG*FT2">{inertia!r}</ixx>
  <diameter unit="IN">{diameter!r}</diameter>
  <numblades>2</numblades>
  <gearratio>1</gearratio>
  {tables}
</propeller>
"""

TABLE = """<table name="{name}" type="internal">
    <tableData>
      {rows}
    </tableData>
  </table>"""


def jsbsim_results(case, signals):
    """Thrust and power in JSBSim at each condition, and the step.

    JSBSim lets nobody set the speed of a propeller, so its throttle is moved
    until the speed is the wanted one. The vehicle is held meanwhile.
    """
    import jsbsim

    stand = read_toml(case / "propeller.toml")
    step = 1.0 / 1024.0
    tables = [
        TABLE.format(name=name, rows="\n      ".join(f"{row[0]!r} {row[column]!r}" for row in rows))
        for rows in [stand["coefficients"]]
        for name, column in (("C_THRUST", 1), ("C_POWER", 2))
    ]
    files = {
        "stand/stand.xml": VEHICLE,
        "motor.xml": MOTOR,
        "propeller.xml": PROPELLER.format(
            # Light, so that it soon turns as fast as the throttle says.
            inertia=1e-5,
            diameter=stand["diameter"] / FOOT * 12.0,
            tables="\n  ".join(tables),
        ),
    }
    rows = []
    with tempfile.TemporaryDirectory() as folder:
        (Path(folder) / "stand").mkdir()
        for name, text in files.items():
            (Path(folder) / name).write_text(text, encoding="utf-8")
        fdm = jsbsim.FGFDMExec(folder)
        fdm.set_debug_level(0)
        if not fdm.load_model_with_paths("stand", folder, folder, folder, True):
            raise Problem("JSBSim could not load the test stand")
        fdm.set_dt(step)
        for part in ("rate", "position"):
            for kind in ("rotational", "translational"):
                fdm[f"simulation/integrator/{part}/{kind}"] = 0
        for number, (speed, ratio, density) in enumerate(stand["conditions"], 1):
            airspeed = ratio * speed / 60.0 * stand["diameter"]
            fdm["atmosphere/override/density"] = density / (SLUG / FOOT**3)
            fdm["ic/h-sl-ft"] = 1000.0
            fdm["ic/u-fps"] = airspeed / FOOT
            if not fdm.run_ic():
                raise Problem("JSBSim rejected the initial conditions")
            fdm["propulsion/engine/set-running"] = 1
            hold_speed(fdm, speed)
            for name, found, wanted in (
                ("density", fdm["atmosphere/rho-slugs_ft3"] * SLUG / FOOT**3, density),
                ("airspeed", fdm["velocities/u-aero-fps"] * FOOT, airspeed),
            ):
                if not math.isclose(found, wanted, rel_tol=1e-12, abs_tol=1e-12):
                    raise Problem(f"condition {number}: the {name} is {found}, not {wanted}")
            values = {
                "thrust": fdm["propulsion/engine/thrust-lbs"] * POUND,
                "power": fdm["propulsion/engine/propeller-power-ftlbps"] / WATT,
            }
            rows.append(row(number, signals, values))
    return rows, step


def hold_speed(fdm, wanted):
    """Moves the throttle until the propeller turns steadily, in turns per minute."""
    throttle, steady = 0.01, 0
    for _ in range(200_000):
        fdm["fcs/throttle-cmd-norm"] = throttle
        fdm.run()
        error = fdm["propulsion/engine/propeller-rpm"] / wanted - 1.0
        steady = steady + 1 if abs(error) < 1e-11 else 0
        if steady == 100:
            return
        throttle = min(max(throttle * (1.0 - 0.02 * max(min(error, 1.0), -1.0)), 1e-9), 1.0)
    raise Problem(f"JSBSim's propeller does not settle at {wanted} turns per minute")


def measured_results(case, signals):
    """The measured coefficients turned back into thrust and power.

    These are the definitions of the database: CT = T / (rho n^2 D^4) and
    CP = P / (rho n^3 D^5).
    """
    stand = read_toml(case / "propeller.toml")
    points = zip(
        stand["conditions"],
        stand["coefficients"],
        read_toml(case / "uiuc.toml")["efficiency"],
        strict=True,
    )
    rows = []
    for number, ((speed, ratio, density), (measured_at, ct, cp), efficiency) in enumerate(points, 1):
        if ratio != measured_at:
            raise Problem(f"condition {number} is not the one of the measurement")
        turns, diameter = speed / 60.0, stand["diameter"]
        values = {
            "thrust": ct * density * turns**2 * diameter**4,
            "power": cp * density * turns**3 * diameter**5,
            "efficiency": efficiency,
        }
        rows.append(row(number, signals, values))
    return rows


def row(number, signals, values):
    """The number of the condition stands in the place of the time."""
    try:
        return [float(number), *(values[signal] for signal in signals)]
    except KeyError as error:
        raise Problem(f"no reading for signal {error}") from error
