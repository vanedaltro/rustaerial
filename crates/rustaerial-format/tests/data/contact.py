"""Makes what tests/format/contact.rs compares with, or checks it:

- contact/pairs.json: which shapes of a table of small models touch in MuJoCo, and with
  which values. In all of them every shape overlaps every other, so that only the rules
  decide.
- contact/forces.json: the constraint forces and the motion that MuJoCo calculates for
  models with limits, friction loss, spheres and a plane.
- contact/rest.json: where joints with limits and friction loss come to rest.
- contact/motion.json: how bodies slide, roll, land and lie on each other.

    python contact.py --write
    python contact.py --check

It needs the MuJoCo version of conformance/references/requirements.txt. Run it from
another folder: MuJoCo may write a log file into the current one.
"""

import itertools
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

OUTPUT = Path(__file__).resolve().parents[1] / "contact"


def model(world, contact="", option="", rest=""):
    return (
        f"<mujoco>{option}{rest}<worldbody>{world}</worldbody>"
        f"<contact>{contact}</contact></mujoco>"
    )


def ball(name, x, more="", joint="<freejoint/>", inside=""):
    """A body with a sphere. All of them overlap."""
    return (
        f'<body name="{name}" pos="{x} {x * x} 0">{joint}'
        f'<geom name="{name}" size="0.5" {more}/>{inside}</body>'
    )


# A model that others attach.
PART = model(
    ball("a", 0.1) + ball("b", 0.3) + ball("c", 0.2, inside=ball("d", 0.1, joint='<joint type="ball"/>')),
    '<pair name="p" geom1="b" geom2="a" condim="4"/><exclude name="e" body1="c" body2="a"/>',
)


def two(first="", second="", contact="", option=""):
    return model(ball("a", 0.1, first) + ball("b", 0.3, second), contact, option)


HINGE = '<joint axis="0 0 1"/>'


def pair_cases():
    cases = {
        "defaults": two(),
        "no common bit": two('contype="1" conaffinity="2"', 'contype="1" conaffinity="4"'),
        "one direction is enough": two('contype="2" conaffinity="0"', 'contype="0" conaffinity="2"'),
        "minus one has all bits": two('contype="-1" conaffinity="0"', 'contype="0" conaffinity="64"'),
        "the highest bit": two(
            'contype="-2147483648" conaffinity="0"', 'contype="0" conaffinity="-2147483648"'
        ),
        "nothing": two('contype="0" conaffinity="0"', ""),
        "excluded": two(contact='<exclude body1="b" body2="a"/>'),
        "excluded twice": two(contact='<exclude body1="b" body2="a"/><exclude body1="a" body2="b"/>'),
        "a pair beats an exclusion": two(
            contact='<exclude body1="a" body2="b"/><pair geom1="a" geom2="b"/>'
        ),
        "a pair beats the types": two(
            'contype="0" conaffinity="0"',
            'contype="0" conaffinity="0"',
            '<pair geom1="b" geom2="a"/>',
        ),
        "a pair replaces the values of both shapes": two(
            'friction="2 0.1 0.1" condim="6" margin="0.1"',
            'solref="0.1 1"',
            '<pair geom1="b" geom2="a" condim="4" friction="0.3 0.4 0.01 0.02 0.03" '
            'solref="0.05 0.9" solimp="0.8 0.9 0.01 0.4 3" solreffriction="0.03 1.1" '
            'margin="0.02" gap="0.01"/>',
        ),
        "a pair without values has its own defaults": two(
            'friction="2 0.1 0.1" condim="6"', "", '<pair geom1="b" geom2="a"/>'
        ),
        "a pair that is given twice": two(
            contact='<pair geom1="a" geom2="b" condim="1"/><pair geom1="b" geom2="a" condim="4"/>'
        ),
        "contact is off": two(option='<option><flag contact="disable"/></option>'),
        "constraints are off": two(option='<option><flag constraint="disable"/></option>'),
        "pairs are off with contact": two(
            contact='<pair geom1="b" geom2="a"/>',
            option='<option><flag contact="disable"/></option>',
        ),
    }

    # Bodies and what they are fixed to.
    fixed = ball("fixed", 0.0, joint="")
    chain = ball(
        "a",
        0.1,
        joint=HINGE,
        inside=ball("b", 0.2, joint=HINGE, inside=ball("c", 0.1, joint=HINGE)),
    )
    welded = ball(
        "a",
        0.1,
        inside=ball("a fixed", 0.1, joint="", inside=ball("b", 0.2, joint=HINGE)),
    )
    ground = '<geom name="ground" size="0.5"/>'
    no_filter = '<option><flag filterparent="disable"/></option>'
    cases |= {
        "one body": model(
            '<body><freejoint/><geom name="a" size="0.5"/><geom name="b" size="0.4"/></body>'
        ),
        "a pair in one body": model(
            '<body><freejoint/><geom name="a" size="0.5"/><geom name="b" pos="0.1 0 0" size="0.4"/>'
            "</body>",
            '<pair geom1="b" geom2="a"/>',
        ),
        "nothing moves": model(ground + fixed),
        "a pair of which nothing moves": model(ground + fixed, '<pair geom1="fixed" geom2="ground"/>'),
        "parents and children": model(chain),
        "parents and children without the filter": model(chain, option=no_filter),
        "a parent that does not move is not left out": model(ground + chain),
        "bodies fixed to others": model(ground + fixed + welded),
        "bodies fixed to others without the filter": model(ground + welded, option=no_filter),
        "the world is excluded": model(ground + chain, '<exclude body1="world" body2="b"/>'),
        "many": model(
            ground + "".join(ball(f"b{i}", 0.05 * i, f'contype="{i % 4}"') for i in range(6)),
            '<pair geom1="b5" geom2="b0"/><pair geom1="b1" geom2="ground"/>'
            '<exclude body1="b2" body2="b3"/>',
        ),
        "copies": model(
            '<geom name="ground" size="0.5"/><replicate count="3" offset="0.1 0 0"><body name="b">'
            '<freejoint/><geom name="g" size="0.5"/><body name="c"><joint axis="0 1 0"/>'
            '<geom name="h" size="0.4" pos="0.1 0 0"/></body></body></replicate>',
            '<pair geom1="g" geom2="h" condim="1"/><exclude body1="b0" body2="b1"/>'
            '<exclude body1="b" body2="world"/><pair geom1="g2" geom2="ground" condim="4"/>',
        ),
    }

    attached = '<asset><model name="part" file="part.xml"/></asset>'
    cases["attached models"] = model(
        ground
        + '<frame pos="0.1 0 0"><attach model="part" prefix="x_"/></frame>'
        + '<frame pos="0 0.1 0"><attach model="part" prefix="y_"/></frame>',
        '<pair geom1="y_a" geom2="x_b" condim="1"/><exclude body1="x_c" body2="y_c"/>',
        rest=attached,
    )

    # What two shapes make together.
    frictions = ['friction="0.4 0.02 0.001"', 'friction="0.9 0.001 0.003"']
    softness = [
        ("times", 'solref="0.01 0.8" solimp="0.8 0.9 0.01 0.4 3"', 'solref="0.05 1.2"'),
        ("stiffness", 'solref="-1000 -10"', 'solref="-300 -40" solimp="0.5 0.99 0.002 0.6 1"'),
        ("time and stiffness", 'solref="0.03 0.7"', 'solref="-300 -40"'),
        ("no stiffness", 'solref="0 -20"', 'solref="0 -30"'),
        ("one without stiffness", 'solref="0 -20"', 'solref="-300 -40"'),
        ("a mixture", 'solref="0.03 -1"', 'solref="-300 -40"'),
    ]
    for mix in ["max", "geometric", "min"]:
        cases[f"friction {mix}"] = two(*frictions, option=f'<option fricmix="{mix}"/>')
    for mix in ["average", "series"]:
        for name, first, second in softness:
            cases[f"softness {mix}, {name}"] = two(
                first, second, option=f'<option solmix="{mix}"/>'
            )
    cases |= {
        "dimensions": two('condim="4"', 'condim="6"'),
        "one has no friction": two('condim="1"', 'condim="3"'),
        "none has friction": two('condim="1"', 'condim="1"'),
        "margins add up": two('margin="0.01" gap="0.3"', 'margin="0.02" gap="0.04"'),
        "friction has a smallest value": two('friction="0 0 0"', 'friction="0 0 0"'),
        "priority of the first": two(
            'priority="1" condim="1" margin="0.1" ' + frictions[0], 'condim="6" ' + frictions[1]
        ),
        "priority of the second": two(
            'condim="6" solref="0.1 1" ' + frictions[0], 'priority="1" ' + frictions[1]
        ),
        "negative priority": two('priority="-1" condim="6"', frictions[1]),
        "values that replace all others": two(
            *frictions,
            option='<option o_margin="0.03" o_solref="0.04 0.9" o_solimp="0.7 0.8 0.02" '
            'o_friction="0.6 0.7 0.01 0.02 0.03"><flag override="enable"/></option>',
        ),
        "values that replace nothing without the flag": two(
            *frictions, option='<option o_margin="0.03" o_friction="0.6"/>'
        ),
    }

    # All forms, so that the order within a pair shows.
    forms = {
        "sphere": 'size="0.5"',
        "capsule": 'size="0.4 0.3"',
        "ellipsoid": 'size="0.5 0.4 0.45"',
        "cylinder": 'size="0.4 0.45"',
        "box": 'size="0.5 0.4 0.45"',
        "mesh": 'mesh="m"',
    }
    asset = (
        '<asset><mesh name="m" vertex="0.5 0 0 -0.5 0.1 0 0 0.6 0 0 -0.4 0.1 0 0.1 0.5 0 0 -0.6"/>'
        '<hfield name="h" nrow="3" ncol="3" size="2 2 0.2 1" elevation="0 1 0 1 2 1 0 3 1"/></asset>'
    )
    moving = "".join(
        f'<body name="{form}" pos="{0.07 * i} {0.05 * i * i % 0.21} {0.03 * i}" '
        f'euler="{11 * i} {7 * i} 5"><freejoint/><geom name="{form}" type="{form}" {size}/></body>'
        for i, (form, size) in enumerate(reversed(forms.items()))
    )
    still = (
        '<geom name="hfield" type="hfield" hfield="h"/>'
        '<geom name="plane" type="plane" size="1 1 1"/>'
    )
    # Otherwise the order for a body with several shapes is that of a search tree.
    in_order = '<option><flag midphase="disable"/></option>'
    cases["all forms"] = model(moving + still, option=in_order, rest=asset)
    return cases


def pairs_of(xml):
    """The pairs in the order of the contacts, each with the values of its first one."""
    model = mujoco.MjModel.from_xml_string(xml, {"part.xml": PART.encode()})
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    pairs = []
    last = None
    for contact in data.contact[: data.ncon]:
        values = {
            "shapes": [model.geom(int(geom)).name for geom in contact.geom],
            "dimensions": int(contact.dim),
            "friction": contact.friction.tolist(),
            "reference": contact.solref.tolist(),
            "friction_reference": contact.solreffriction.tolist(),
            "impedance": contact.solimp.tolist(),
            "margin": float(contact.includemargin),
        }
        if values != last:
            pairs.append(values)
        last = values
    return pairs


FREE = '<geom name="floor" type="plane" size="1 1 1" {floor}/>'
ARM = (
    '<inertial pos="0.1 0.02 -0.2" mass="0.7" diaginertia="0.004 0.006 0.003"/>'
)


def force_cases():
    """Models with a start, by name."""
    solver = 'iterations="1000" tolerance="0" ls_iterations="200" ls_tolerance="1e-10"'
    limits = (
        '<body pos="0 0 2"><joint type="hinge" axis="0 1 0" range="-20 15" damping="0.05" '
        'armature="0.01"/>' + ARM + '<body pos="0 0 -0.4"><joint type="slide" axis="0 0.6 0.8" '
        'range="-0.01 0.2" margin="0.01" solreflimit="0.03 0.7" solimplimit="0.8 0.99 0.01 0.3 3" '
        'stiffness="3"/>' + ARM + '<body pos="0 0.3 0"><joint type="ball" range="0 25" '
        'solreflimit="-400 -9" damping="0.01"/>' + ARM + "</body></body></body>"
    )
    losses = (
        '<body pos="0 0 2"><joint type="hinge" axis="0 1 0" frictionloss="0.8" damping="0.05"/>'
        + ARM
        + '<body pos="0 0 -0.4"><joint type="slide" axis="0 0.6 0.8" frictionloss="20" '
        'solreffriction="0.04 0.8" solimpfriction="0.7 0.9 0.01"/>'
        + ARM
        + '<body pos="0 0.3 0"><joint type="ball" frictionloss="0.05" armature="0.002"/>'
        + ARM
        + "</body></body></body>"
    )

    def spheres(floor, more=""):
        lens = '<inertial pos="0.02 0.01 -0.03" mass="1.5" diaginertia="0.012 0.02 0.015"/>'
        return (
            FREE.format(floor=floor)
            + f'<body name="a" pos="0 0 0.195"><freejoint/>{lens}<geom size="0.1" pos="0.2 0.1 -0.1" '
            f'{more}/><geom size="0.1" pos="-0.2 0.1 -0.1" {more}/><geom size="0.1" pos="0 -0.2 '
            f'-0.1" {more}/><body pos="0.1 0 0.2"><joint axis="0 1 0" range="-30 30" '
            f'frictionloss="0.05" damping="0.01"/>{ARM}</body></body>'
        )

    # Position and velocity for each number.
    chain = ([0.3, -0.02, 0.9, 0.2, 0.3, 0.1], [0.5, -0.3, 0.8, 0.4, -0.2])
    falling = (
        [0, 0, 0.195, 1, 0.01, -0.02, 0.1, 0.4],
        [0.6, -0.4, -0.3, 0.3, 0.2, 1.5, 0.7],
    )
    cases = {"limits": (limits, chain, ""), "friction loss": (losses, chain, "")}
    for dimensions, floor in [
        (1, ""),
        (3, 'friction="0.4"'),
        (4, 'friction="0.7 0.05" margin="0.002" gap="0.01"'),
        (6, 'friction="0.6 0.03 0.02" solref="0.03 0.8" solimp="0.8 0.95 0.01 0.4 3"'),
    ]:
        condim = f'condim="{dimensions}"'
        cases[f"{dimensions} dimensions"] = (spheres(f"{condim} {floor}", condim), falling, "")
    pair = "".join(
        f'<pair geom1="floor" geom2="s{i}" condim="4" friction="0.5 0.2 0.03 0.01 0.02" '
        'solref="-2000 -80" solreffriction="0.05 1.2"/>'
        for i in range(3)
    )
    named = spheres("")
    for i in range(3):
        named = named.replace('<geom size="0.1"', f'<geom name="s{i}" size="0.1"', 1)
    cases["pairs"] = (named, falling, pair)

    # Two trees and a loose ball that touch each other and the floor, with limits and
    # friction loss at the same time.
    def heap(heavy, light, floor=""):
        def lump(mass, pos="0 0 0"):
            size = 0.4 * mass * 0.1**2
            return f'<inertial pos="{pos}" mass="{mass}" diaginertia="{size} {1.1 * size} {1.3 * size}"/>'

        return (
            FREE.format(floor=floor)
            + f'<body pos="0 0 0.099"><freejoint/>{lump(light, "0.01 0 0.002")}<geom size="0.1"/>'
            f'<body pos="0.19 0 -0.0055"><joint axis="0 1 0" pos="-0.1 0 0" range="-1 30" '
            f'frictionloss="{0.02 * light}"/>{lump(light)}<geom size="0.1"/></body></body>'
            f'<body pos="0.02 0.03 0.293"><freejoint/>{lump(heavy)}<geom size="0.1"/></body>'
            f'<body pos="0.2 0.16 0.24"><joint type="ball" pos="0 0 0.4" range="0 1" '
            f'solreflimit="-3000 -60"/>{lump(1)}<geom size="0.13"/></body>'
        )

    lying = (
        [0, 0, 0.099, 1, 0, 0, 0, -0.03, 0.02, 0.03, 0.293, 1, 0.1, 0, 0, 1, 0.02, 0, 0.01],
        [0.1, 0, -0.1, 0, 0.3, 0, 0.2, 0, 0.2, -0.5, 1, 0, 0, 0.1, -0.2, 0.3],
    )
    for name, world in [
        ("3 dimensions, a heap", heap(1, 1)),
        ("3 dimensions, a heavy ball on light ones", heap(1000, 0.001)),
        ("3 dimensions, a light ball on heavy ones", heap(0.001, 1000)),
        ("3 dimensions, tiny balls", heap(1e-6, 1e-6)),
        ("6 dimensions, a heap", heap(1, 2, 'condim="6"')),
        ("3 dimensions, no friction", heap(1, 1).replace("<geom", '<geom friction="0 0 0"')),
        (
            "3 dimensions, hard",
            heap(1, 1).replace("<geom", '<geom solref="0.004 1" solimp="0.99 0.9999 0.0001"'),
        ),
        # Each contact is there three times.
        (
            "3 dimensions, more contacts than needed",
            heap(1, 1).replace('<geom size="0.1"/>', '<geom size="0.1"/>' * 3),
        ),
    ]:
        cases[name] = (world, lying, "")

    made = {}
    for (name, (world, start, contact)), cone, integrator in itertools.product(
        cases.items(), ["pyramidal", "elliptic"], ["Euler", "RK4", "implicitfast"]
    ):
        has_cone = "dimensions" in name or name == "pairs"
        if cone == "elliptic" and not has_cone:
            continue
        option = (
            f'<option timestep="0.002" cone="{cone}" impratio="{2 if name == "pairs" else 1}" '
            f'integrator="{integrator}" {solver}/>'
        )
        title = f"{name}, {cone}, {integrator}" if has_cone else f"{name}, {integrator}"
        made[title] = (model(world, contact, option), start)
    return made


def resting_cases():
    """Joints that come to rest, or almost: friction loss is soft, so what it holds creeps."""
    arm = (
        '<body><joint axis="0 1 0" damping="0.1" {}/><geom type="capsule" fromto="0 0 0 0.5 0 0" '
        'size="0.02" mass="0.4"/></body>'
    )
    return {
        "a hinge that swings into its limit": arm.format('range="-90 30"'),
        "a hinge at a soft limit": arm.format(
            'range="-90 30" solreflimit="-300 -20" solimplimit="0.5 0.9 0.05" margin="0.02"'
        ),
        # Its weight needs 1 Nm.
        "friction holds a hinge": arm.format('frictionloss="1.2"'),
        "friction holds a hinge after a while": arm.format('frictionloss="0.9"'),
        "friction does not hold a hinge": arm.format('frictionloss="0.5" range="-90 60"'),
    }


STEPS = 100


def forces_of(xml, start):
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.qpos[:], data.qvel[:] = start
    mujoco.mj_normalizeQuat(model, data.qpos)
    begin = {"positions": data.qpos.tolist(), "velocities": data.qvel.tolist()}
    mujoco.mj_forward(model, data)
    contacts = []
    for number in range(data.ncon):
        contact = data.contact[number]
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, number, force)
        contacts.append(
            {
                "distance": float(contact.dist),
                "position": contact.pos.tolist(),
                "frame": contact.frame.tolist(),
                "force": force.tolist(),
            }
        )
    result = {
        "xml": xml,
        "start": begin,
        "accelerations": data.qacc.tolist(),
        "constraint_forces": data.qfrc_constraint.tolist(),
        "contacts": contacts,
    }
    for _ in range(STEPS):
        mujoco.mj_step(model, data)
    result["steps"] = STEPS
    result["end"] = {"positions": data.qpos.tolist(), "velocities": data.qvel.tolist()}
    return result


def rest_of(world):
    result = {"xml": model(world)}
    loaded = mujoco.MjModel.from_xml_string(result["xml"])
    data = mujoco.MjData(loaded)
    for _ in range(5000):
        mujoco.mj_step(loaded, data)
    result |= {"steps": 5000, "position": float(data.qpos[0]), "velocity": float(data.qvel[0])}
    return result


def motion_cases():
    """Scenes with the usual options, and for how many seconds they run."""

    def slope(degrees, shape, floor=""):
        """A body that lies on a slope and goes down along x. It begins 0.2 mm deep, so
        that rounding does not decide whether it touches."""
        turn = f'euler="0 {degrees} 0"'
        return (
            f'<body {turn}><geom type="plane" size="9 9 1" {floor}/></body>'
            f'<frame {turn}><body pos="0 0 0.0998"><freejoint/>{shape}</body></frame>'
        )

    def box(friction):
        return f'<geom type="box" size="0.15 0.1 0.1" mass="0.8" friction="{friction}"/>'

    wheel = '<geom type="cylinder" size="0.1 0.05" zaxis="0 1 0" mass="0.5"/>'
    cube = " ".join(f"{x} {y} {z}" for x in (-0.15, 0.15) for y in (-0.1, 0.1) for z in (-0.1, 0.1))
    mesh = f'<asset><mesh name="m" vertex="{cube}"/></asset>'
    heights = " ".join(str(row % 2) for row in range(9) for _ in range(9))
    terrain = (
        '<asset><hfield name="h" nrow="9" ncol="9" size="2 2 0.02 0.5" '
        f'elevation="{heights}"/></asset>'
    )

    def stack(option=""):
        boxes = "".join(
            f'<body pos="{0.01 * i} 0 {0.0999 + 0.1999 * i}"><freejoint/>'
            f'<geom type="box" size="0.1 0.12 0.1" mass="{3 - i}"/></body>'
            for i in range(3)
        )
        return model(FREE.format(floor="") + boxes, option=option)

    drone = '<body pos="0 0 0.3" euler="{}"><freejoint/>' + "".join(
        f'<geom type="capsule" fromto="0 0 0 {x} {y} 0" size="0.01" mass="0.05"/>'
        f'<geom type="sphere" pos="{x} {y} -0.05" size="0.015" mass="0.02"/>'
        for x, y in [(0.15, 0.15), (-0.15, 0.15), (-0.15, -0.15), (0.15, -0.15)]
    ) + '<geom type="box" size="0.06 0.04 0.03" mass="0.9"/></body>'

    cone = '<option cone="elliptic"/>'
    flat = FREE.format(floor="")
    return {
        "a box slides": (model(slope(35, box(0.3), floor='friction="0.3"')), 1),
        "a box slides, elliptic": (model(slope(35, box(0.3), floor='friction="0.3"'), option=cone), 1),
        "a box slides, RK4": (
            model(slope(35, box(0.3), floor='friction="0.3"'), option='<option integrator="RK4"/>'),
            1,
        ),
        "a box slides without friction": (model(slope(20, box(0), floor='friction="0"')), 1),
        "a mesh slides": (
            model(
                slope(30, '<geom type="mesh" mesh="m" friction="0.2"/>', floor='friction="0.2"'),
                rest=mesh,
            ),
            1,
        ),
        "a box holds": (model(slope(20, box(0.8))), 1),
        "a ball rolls": (model(slope(15, '<geom size="0.1" mass="0.5"/>')), 1),
        "a wheel rolls": (model(slope(10, wheel)), 1),
        "a ball rolls to a stop": (
            model(
                FREE.format(floor='condim="6" friction="1 0.01 0.02"')
                + '<body pos="0 0 0.0998"><joint type="slide" axis="1 0 0"/><joint type="slide" '
                'axis="0 0 1"/><joint axis="0 1 0"/><geom size="0.1" mass="0.5" condim="6"/></body>',
                option='<option><flag filterparent="disable"/></option>',
                rest='<keyframe><key qvel="1 0 10"/></keyframe>',
            ),
            2,
        ),
        "a drone lands": (model(flat + drone.format("0 0 0")), 0.6),
        "a drone lands on one foot": (model(flat + drone.format("12 7 0")), 0.3),
        "a drone lands on terrain": (
            model('<geom type="hfield" hfield="h"/>' + drone.format("0 0 0"), rest=terrain),
            0.6,
        ),
        "boxes lie on each other": (stack(), 1),
        "boxes lie on each other, elliptic": (stack(cone), 1),
    }


def motion_of(xml, seconds):
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    if model.nkey > 0:
        mujoco.mj_resetDataKeyframe(model, data, 0)
    every = round(seconds / model.opt.timestep / 10)
    steps = 10 * every
    result = {"xml": xml, "every": every, "first_touch": None, "positions": []}
    for step in range(1, steps + 1):
        mujoco.mj_step(model, data)
        if result["first_touch"] is None and data.ncon > 0:
            result["first_touch"] = step
        if step % every == 0:
            result["positions"].append(data.qpos.tolist())
    mujoco.mj_forward(model, data)
    # The force on each body from all its contacts, in the world.
    forces = np.zeros((model.nbody, 3))
    for number in range(data.ncon):
        contact, force = data.contact[number], np.zeros(6)
        mujoco.mj_contactForce(model, data, number, force)
        force = contact.frame.reshape(3, 3).T @ force[:3]
        for geom, sign in zip(contact.geom, (-1, 1)):
            forces[model.geom_bodyid[geom]] += sign * force
    result["body_forces"] = forces.tolist()
    return result


def lines(values):
    """One case in each line, so that a change is easy to see."""
    body = ",\n".join(f"{json.dumps(name)}: {json.dumps(value)}" for name, value in values.items())
    return "{\n" + body + "\n}\n"


def main():
    OUTPUT.mkdir(exist_ok=True)
    store(
        OUTPUT / "pairs.json",
        lambda: lines(
            {"part.xml": PART}
            | {n: {"xml": x, "pairs": pairs_of(x)} for n, x in pair_cases().items()}
        ),
    )
    store(
        OUTPUT / "forces.json",
        lambda: lines({name: forces_of(*case) for name, case in force_cases().items()}),
    )
    store(
        OUTPUT / "rest.json",
        lambda: lines({name: rest_of(world) for name, world in resting_cases().items()}),
    )
    store(
        OUTPUT / "motion.json",
        lambda: lines({name: motion_of(*case) for name, case in motion_cases().items()}),
    )


if __name__ == "__main__":
    main()
