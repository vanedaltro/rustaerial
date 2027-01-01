"""Stores what MuJoCo calculates for models with tendons: tests/tendon/forces.json.

    python tests/data/tendon.py --write

See forces.py.
"""

from pathlib import Path

import mujoco
import numpy as np
from forces import EXACT, store_cases

OUTPUT = Path(__file__).resolve().parents[1] / "tendon/forces.json"

# A free body with two branches: the first with two joints, one after the other.
BODIES = """<worldbody><body name="base"><freejoint/><geom size="0.1 0.2 0.05" type="box"/>
<body name="left" pos="0 0.2 0"><joint name="shoulder" axis="0 1 0"/>
<geom type="capsule" size="0.03 0.1" pos="0 0 -0.1"/>
<body name="hand" pos="0.1 0 -0.2"><joint name="wrist" axis="1 0 1" damping="0.01"/>
<geom size="0.05" pos="0.02 0 0"/></body></body>
<body name="right" pos="0 -0.2 0"><joint name="slide" type="slide" axis="1 0 1"/>
<geom size="0.06" pos="0 0.05 0"/></body></body></worldbody>"""
TENDONS = """<tendon><fixed name="one"><joint joint="slide" coef="2"/></fixed>
<fixed name="chain"><joint joint="shoulder" coef="0.7"/><joint joint="wrist" coef="-1.5"/></fixed>
<fixed name="branches"><joint joint="slide" coef="3"/><joint joint="wrist" coef="1"/></fixed>
</tendon>"""


def model(actuators, integrator="Euler", bodies=BODIES, more=""):
    return (
        f'<mujoco><option integrator="{integrator}"/>{bodies}{TENDONS}'
        f"<actuator>{actuators}</actuator>{more}</mujoco>"
    )


def on_joints():
    """Actuators on fixed tendons."""
    names = ["one", "chain", "branches"]
    motors = "".join(f'<motor tendon="{name}" gear="0.5"/>' for name in names)
    servos = "".join(
        f'<position tendon="{name}" kp="{kp}" kv="{kv}" gear="2" forcerange="-3 3"/>'
        for name, kp, kv in zip(names, [4, 0.05, 0.02], [0.2, 0.0005, 0.0003])
    )
    mixed = (
        '<position tendon="chain" kp="0.05" dampratio="0.7"/><damper tendon="one" kv="0.5" ctrlrange="0 1"/>'
        '<intvelocity tendon="branches" kp="0.04" kv="0.0003" actrange="-1 1"/>'
        '<position joint="wrist" kp="0.03" kv="0.001"/>'
    )
    result = {}
    # Strong enough that a step needs the implicit integrator.
    stiff = servos.replace('kv="0.', 'kv="20.')
    result["strong damping"] = {"xml": model(stiff, "implicitfast"), "controls": [0.1, -0.2, 0.3]}
    for integrator in ["Euler", "implicitfast", "RK4"]:
        result[f"motors with {integrator}"] = {
            "xml": model(motors, integrator),
            "controls": [0.3, -0.2, 0.1],
        }
        result[f"servos with {integrator}"] = {
            "xml": model(servos, integrator),
            "controls": [0.1, -0.2, 0.3],
        }
        result[f"mixed with {integrator}"] = {
            "xml": model(mixed, integrator),
            "controls": [0.2, 0.5, 0.3, -0.1],
            "activations": [0.2],
        }
    limited = BODIES.replace('name="shoulder"', 'name="shoulder" actuatorfrcrange="-0.05 0.05"')
    limited = limited.replace('name="slide"', 'name="slide" actuatorfrcrange="-0.5 0.5"')
    result["joints that limit the force"] = {
        "xml": model(motors + servos, "implicitfast", limited),
        "controls": [2, 3, -1, 0.1, -0.2, 0.3],
    }
    result["with a loop"] = {
        "xml": model(
            servos,
            "implicitfast",
            more='<equality><connect body1="hand" body2="right" anchor="0 0 0" solref="0.1 1"/></equality>',
        ).replace("<option ", '<option iterations="1000" tolerance="0" ls_iterations="200" ls_tolerance="1e-10" '),
        "controls": [0.1, -0.2, 0.3],
    }
    sensors = "".join(f'<{kind} actuator="a"/>' for kind in ["actuatorpos", "actuatorvel", "actuatorfrc"])
    result["with sensors"] = {
        "xml": model(
            '<position name="a" tendon="chain" kp="0.05" kv="0.0005" gear="2"/>',
            more=f"<sensor>{sensors}</sensor>",
        ),
        "controls": [0.4],
    }
    return result


# The same bodies with places and things to go around, and a ball joint between them.
PLACES = """<worldbody><site name="hook" pos="0.3 0.1 0.8"/>
<geom name="post" type="cylinder" size="0.05 1" pos="0.4 0.3 0.4" contype="0" conaffinity="0"/>
<body name="base"><freejoint/><geom size="0.1 0.2 0.05" type="box"/>
<site name="front" pos="0.1 0.05 0.05"/><site name="same" pos="0.1 0.05 0.05"/><site name="back" pos="-0.1 0.02 -0.05"/>
<body name="left" pos="0 0.3 0"><joint name="shoulder" axis="0 1 0"/>
<geom type="capsule" size="0.03 0.1" pos="0 0 -0.1"/><site name="arm" pos="0.05 0.02 -0.1"/>
<geom name="drum" type="cylinder" size="0.04 0.1" euler="90 0 0"/>
<site name="above" pos="0 0 0.08"/><site name="within" pos="0.01 0 0.01"/>
<body name="hand" pos="0.1 0 -0.3"><joint name="wrist" type="ball"/>
<geom name="ball" size="0.05" pos="0.02 0 0"/><site name="tip" pos="0.02 0.03 -0.12"/>
<site name="beside" pos="0.1 0 0"/><site name="inner" pos="0.03 0 0"/>
</body></body>
<body name="right" pos="0 -0.3 0"><joint name="slide" type="slide" axis="1 0 1"/>
<joint name="turn" axis="1 0 0"/>
<geom size="0.06" pos="0 0.05 0"/><site name="other" pos="0.03 0 -0.1"/></body></body></worldbody>"""


def spatial(path, attributes=""):
    """A tendon along these sites. `name:side` goes around a geom, and a number is a pulley."""
    parts = []
    for part in path.split():
        name, _, side = part.partition(":")
        if part[0].isdigit():
            parts.append(f'<pulley divisor="{part}"/>')
        elif ":" in part:
            parts.append(f'<geom geom="{name}"' + (f' sidesite="{side}"' if side else "") + "/>")
        else:
            parts.append(f'<site site="{part}"/>')
    return f"<spatial {attributes}>{''.join(parts)}</spatial>"


def along(tendons, integrator="Euler", more="", bodies=PLACES):
    return (
        f'<mujoco><option {EXACT} integrator="{integrator}"/>{bodies}'
        f"<tendon>{tendons}</tendon>{more}</mujoco>"
    )


PATHS = {
    "sites": "hook front arm tip",
    "branches": "tip arm other",
    "what one body carries": "front back front",
    "pulleys": "hook front 2 front arm tip 3 other back",
    "the same place twice": "hook front same tip",
    "a sphere": "arm ball: tip",
    "a sphere with a side": "arm ball:beside tip",
    "the inside of a sphere": "arm ball:inner tip",
    "a cylinder": "front drum: tip",
    "a cylinder with a side": "front drum:above tip",
    "the inside of a cylinder": "front drum:within tip",
    "a fixed cylinder": "hook post: tip",
    "several things": "hook post: front drum:above arm ball:beside tip 2 other back",
}


def springs():
    """Springs, damping, and the paths on which they act."""
    result = {}
    plain = 'stiffness="20" damping="0.3"'
    for name, path in PATHS.items():
        result[f"along {name}"] = {"xml": along(spatial(path, plain), "RK4")}
        result[f"slowly along {name}"] = {
            "xml": along(spatial(path, plain), "implicitfast"),
            "turn": 1.0,
            "seed": 5,
        }
    kinds = {
        "a spring": 'stiffness="30"',
        "a spring with a length": 'stiffness="30" springlength="0.4"',
        "a spring that rests": 'stiffness="30" springlength="0.3 5"',
        "a spring that pushes": 'stiffness="30" springlength="5 6"',
        "a cable": 'stiffness="30" springlength="0 0.3" damping="0.2"',
        "a cable with much damping": 'stiffness="3" springlength="0 0.3" damping="5"',
        "a loose cable": 'stiffness="30" springlength="0 5" damping="0.2"',
        "damping": 'damping="0.5"',
        "strong damping": 'damping="20"',
        "armature": 'armature="0.2"',
        "armature and damping": 'armature="0.2" damping="2" stiffness="5"',
    }
    joints = '<joint joint="shoulder" coef="0.7"/><joint joint="turn" coef="-1.5"/>'
    for name, attributes in kinds.items():
        for integrator in ["Euler", "RK4", "implicitfast"]:
            # MuJoCo has no armature for what goes around things.
            path = "front arm tip" if "armature" in name else "front drum:above arm tip"
            tendons = spatial(path, attributes)
            # MuJoCo leaves a part of the armature out if it couples branches, see `coupled`. Its
            # damping is explicit there, and does not stay stable if it is strong.
            if not any(word in name for word in ["armature", "strong", "much"]):
                tendons += f"<fixed {attributes}>{joints}</fixed>"
            result[f"{name} with {integrator}"] = {"xml": along(tendons, integrator)}
    slack = spatial("front arm tip", 'stiffness="40"') + f'<fixed stiffness="3">{joints}</fixed>'
    bent = PLACES.replace('name="shoulder"', 'name="shoulder" ref="20" springref="50"')
    result["a spring with a spring reference"] = {"xml": along(slack, bodies=bent)}
    for integrator in ["Euler", "RK4", "implicitfast"]:
        # Each of them changes how easily the others move.
        several = (
            spatial("front arm tip", 'armature="0.3" damping="1"')
            + spatial("arm tip", 'armature="0.1" damping="0.5" stiffness="20"')
            + '<fixed armature="0.05" damping="0.1"><joint joint="shoulder" coef="2"/></fixed>'
        )
        damped = PLACES.replace("<joint ", '<joint armature="0.01" damping="0.1" ')
        result[f"several with armature with {integrator}"] = {
            "xml": along(several, integrator, bodies=damped)
        }
        loaded = '<actuator><position tendon="t" kp="20" dampratio="0.7" gear="1.5"/></actuator>'
        result[f"dampratio with armature with {integrator}"] = {
            "xml": along(
                spatial("front arm tip", 'name="t" armature="0.3" stiffness="5"'), integrator, loaded
            ),
            "controls": [0.9],
        }
    return result


# Rollers on an arm that bends. Their axes are parallel.
ROLLERS = """<worldbody><site name="start" pos="-0.3 0.02 0.1"/>
<body name="a"><joint name="a" axis="0 1 0"/><geom type="capsule" size="0.01" fromto="0 0 0 0.3 0 0"/>
<geom name="one" type="cylinder" size="0.05 0.1" euler="90 0 0"/><site name="up" pos="0 0 0.1"/>
<body name="b" pos="0.3 0 0"><joint name="b" axis="0 1 0"/>
<geom type="capsule" size="0.01" fromto="0 0 0 0.3 0 0"/>
<geom name="two" type="cylinder" size="0.03 0.1" euler="90 0 0"/><site name="down" pos="0 0 -0.1"/>
<site name="top" pos="0 0 0.1"/>
<body name="c" pos="0.3 0 0"><joint name="c" axis="0 1 0"/><joint type="slide" axis="1 0 0"/>
<geom type="capsule" size="0.01" fromto="0 0 0 0.2 0 0"/>
<geom name="three" type="cylinder" size="0.04 0.1" euler="90 0 0"/><site name="high" pos="0 0 0.1"/>
<site name="end" pos="0.2 -0.03 0.03"/></body></body></body></worldbody>"""


def chains():
    """Ropes around several cylinders, one after the other."""
    paths = {
        "over all": "start one:up two:top three:high end",
        "over and under": "start one:up two:down three:high end",
        "around two": "start one:up two:down end",
        "in two parts": "start one:up two:top end 2 start two:down three:high end",
    }
    result = {}
    attributes = 'stiffness="30" damping="0.1" springlength="0.5"'
    # These compare ropes, and not how cylinders touch.
    apart = '<option><flag contact="disable"/></option>'
    for name, path in paths.items():
        for seed, turn in [(1, 0.3), (2, 1.2), (3, 2.5)]:
            result[f"{name}, {turn}"] = {
                "xml": along(spatial(path, attributes), "RK4", apart, ROLLERS),
                "seed": seed,
                "turn": turn,
            }
    return result


SOFT = 'solref="0.05 0.8" solimp="0.7 0.95 0.02 0.4 3"'


def constraints():
    """Limits, friction loss, equalities and sensors."""
    path = "front drum:above arm tip"
    fixed = '<joint joint="shoulder" coef="0.7"/><joint joint="turn" coef="-1.5"/>'
    limits = {
        "a limit above": 'range="0 0.3"',
        # One that is far outside of it moves so fast that rounding grows to millimetres.
        "a limit below": 'range="0.6 3"',
        "both limits": f'range="0.5 0.50001" margin="0.5" {SOFT}',
        "friction loss": 'frictionloss="0.5"',
        "much friction loss": 'frictionloss="50"',
        "a limit and friction loss": 'range="0 0.45" margin="0.02" frictionloss="0.3"',
    }
    result = {}
    for name, attributes in limits.items():
        attributes = attributes.replace("solref", "solreflimit").replace("solimp", "solimplimit")
        for integrator in ["Euler", "RK4", "implicitfast"]:
            tendons = spatial(path, attributes) + f"<fixed {attributes}>{fixed}</fixed>"
            result[f"{name} with {integrator}"] = {"xml": along(tendons, integrator)}
    heavy = spatial("front arm tip", 'armature="0.3" range="0 0.4" frictionloss="0.2" stiffness="3"')
    sensed = (
        spatial("hook front arm tip", 'name="a" range="0 0.5" stiffness="9"')
        + spatial(
            "front drum:above arm ball:beside tip",
            'name="b" frictionloss="0.4" damping="0.3" stiffness="5"',
        )
        + spatial("front arm tip", 'name="d" armature="0.1" stiffness="4"')
        + f'<fixed name="c" range="-0.01 0.01" stiffness="2">{fixed}</fixed>'
    )
    ties = (
        '<equality><tendon tendon1="a" tendon2="b" polycoef="0.02 0.8 -0.5 0.3 0.1"/>'
        f'<tendon tendon1="b" {SOFT}/><tendon tendon1="c" tendon2="a" active="false"/></equality>'
    )
    motors = (
        '<actuator><motor tendon="a" gear="2"/><position tendon="b" kp="3" kv="0.1" gear="0.5"/>'
        '<motor tendon="a"/><motor joint="turn"/></actuator>'
    )
    sensors = "".join(
        f'<{kind} tendon="{tendon}"/>'
        for kind, tendons in {
            "tendonpos": "abc",
            "tendonvel": "abc",
            "tendonactuatorfrc": "abc",
            "tendonlimitpos": "ac",
            "tendonlimitvel": "ac",
            "tendonlimitfrc": "ac",
        }.items()
        for tendon in tendons
    )
    sensors += "".join(
        f'<{kind} site="{site}"/>' for kind in ["force", "torque"] for site in ["tip", "arm", "other"]
    )
    sensors = f"<sensor>{sensors}<e_potential/><e_kinetic/></sensor>"
    controls = [0.3, 0.2, -0.1, 0.05]
    pair = spatial("front arm tip", 'name="a"') + spatial("back other", 'name="b"')
    for integrator in ["Euler", "RK4", "implicitfast"]:
        result[f"a limit with armature with {integrator}"] = {"xml": along(heavy, integrator)}
        result[f"everything with {integrator}"] = {
            "xml": along(sensed, integrator, ties + motors + sensors),
            "controls": controls,
        }
        result[f"an equality with {integrator}"] = {
            "xml": along(
                pair, integrator, '<equality><tendon tendon1="a" tendon2="b"/></equality>'
            ),
        }
    result["switched"] = {
        "xml": along(sensed, more=ties),
        "switches": [(20, 2, True), (40, 0, False), (60, 1, False), (80, 0, True)],
    }
    result["a length that cannot change"] = {
        "xml": along(
            spatial("front back", 'name="a" range="0 0.1" frictionloss="1" armature="1" damping="1"'),
            more='<equality><tendon tendon1="a" polycoef="0.1"/></equality>',
        ),
    }
    for flag in ["limit", "frictionloss", "spring", "damper", "constraint", "equality"]:
        off = f'<option><flag {flag}="disable"/></option>'
        result[f"{flag} turned off"] = {
            "xml": along(sensed, more=ties + motors + off),
            "controls": controls,
        }
    ground = PLACES.replace(
        "<worldbody>", '<worldbody><geom type="plane" size="5 5 1" pos="0 0 -0.45"/>'
    ).replace('name="shoulder"', 'name="shoulder" range="-10 10" frictionloss="0.1"')
    result["with contacts"] = {
        "xml": along(sensed, "implicitfast", ties + motors + sensors, ground),
        "controls": controls,
        "turn": 0.1,
    }
    return result


class Coupled:
    """MuJoCo with the whole armature of tendons that go from one branch to another one. It leaves
    out of the inertia matrix what couples the branches, and says so. Steps are those of the
    integrator Euler without damping of joints, for models without constraints."""

    @staticmethod
    def mj_forward(model, data):
        mujoco.mj_forward(model, data)
        inertia = np.zeros((model.nv, model.nv))
        kept = model.tendon_armature.copy()
        # MuJoCo's own matrix without that of tendons.
        model.tendon_armature[:] = 0
        other = mujoco.MjData(model)
        other.qpos[:] = data.qpos
        mujoco.mj_forward(model, other)
        mujoco.mj_fullM(model, other, inertia)
        model.tendon_armature[:] = kept
        moment = np.zeros((model.ntendon, model.nv))
        for tendon in range(model.ntendon):
            first, count = model.ten_J_rowadr[tendon], model.ten_J_rownnz[tendon]
            columns = model.ten_J_colind[first : first + count]
            moment[tendon, columns] = data.ten_J[first : first + count]
        inertia += moment.T @ np.diag(kept) @ moment
        data.qacc[:] = np.linalg.solve(inertia, data.qfrc_smooth)

    @classmethod
    def mj_step(cls, model, data):
        cls.mj_forward(model, data)
        data.qvel[:] += data.qacc * model.opt.timestep
        mujoco.mj_integratePos(model, data.qpos, data.qvel, model.opt.timestep)


def coupled():
    joints = '<joint joint="shoulder" coef="0.7"/><joint joint="slide" coef="-1.5"/>'
    tendons = {
        "a fixed tendon": f'<fixed armature="0.3" stiffness="2">{joints}</fixed>',
        "a spatial tendon": spatial("tip arm other", 'armature="0.2" damping="0.1"'),
    }
    tendons["two tendons"] = "".join(tendons.values())
    return {
        f"armature across branches, {name}": {"xml": along(xml), "program": Coupled}
        for name, xml in tendons.items()
    }


def cases():
    return on_joints() | springs() | chains() | constraints() | coupled()


if __name__ == "__main__":
    store_cases(OUTPUT, cases())
