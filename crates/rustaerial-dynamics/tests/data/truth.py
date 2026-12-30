"""Makes truth.json, what tests/sensors/truth.rs compares with, or checks it: what all
sensors that MuJoCo also has show for the same models and states.

    python truth.py --write
    python truth.py --check

It needs the MuJoCo version of conformance/references/requirements.txt. Run it from
another folder: MuJoCo may write a log file into the current one.

Each scene is described by plain data, which goes into the file, so that the test builds the
same model from it. Bodies come in the order of MuJoCo: each before all that hangs on it.
"""

import copy
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

import pairs

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

SEED = 20261230
STEPS = 4
STRAIGHT = [1.0, 0.0, 0.0, 0.0]
FIELDS = ["found", "force", "torque", "dist", "pos", "normal", "tangent"]
RAY_FIELDS = ["dist", "dir", "origin", "point", "normal", "depth"]
FIELD_ROWS = [
    [0.0, 0.2, 0.1, 0.4, 0.3, 0.2],
    [0.1, 0.5, 0.3, 0.2, 0.6, 0.1],
    [0.3, 0.2, 1.0, 0.7, 0.2, 0.0],
    [0.2, 0.4, 0.6, 0.3, 0.5, 0.4],
    [0.0, 0.1, 0.2, 0.5, 0.1, 0.3],
]


def text(values):
    return " ".join(repr(float(value)) for value in values)


def place(values):
    return f'pos="{text(values[:3])}" quat="{text(values[3:])}"'


def shape_xml(tag, name, shape):
    form, size = shape["form"], shape["size"]
    if form in ("mesh", "hfield"):
        look = f'{form}="{form}"'
    elif form == "plane":
        look = f'size="{text(size[:2])} 1"'
    else:
        used = {"sphere": 1, "capsule": 2, "cylinder": 2}.get(form, 3)
        look = f'size="{text(size[:used])}"'
    look += ' rgba="0 0 0 0"' if shape.get("hidden") else ""
    look += f' condim="{shape["condim"]}"' if "condim" in shape else ""
    return f'<{tag} name="{name}" type="{form}" {place(shape["place"])} {look}/>'


def joint_xml(name, joint):
    limit = joint.get("range")
    limit = f'limited="true" range="{text(limit)}"' if limit else ""
    others = " ".join(
        f'{key}="{joint[key]!r}"'
        for key in ("damping", "stiffness", "springref", "ref", "armature", "margin")
        if key in joint
    )
    return (
        f'<joint name="{name}" type="{joint["type"]}" axis="{text(joint["axis"])}"'
        f' pos="{text(joint["pos"])}" {limit} {others}/>'
    )


def body_xml(scene, number):
    """What is in a body, with all bodies that hang on it."""
    inner = ""
    for kind, tag, letter in [("shapes", "geom", "g"), ("sites", "site", "s"), ("zones", "site", "z")]:
        for index, one in enumerate(scene[kind]):
            if one["body"] == number:
                one = {"form": "sphere", "size": [0.01] * 3} | one
                inner += shape_xml(tag, f"{letter}{index}", one)
    for index, body in enumerate(scene["bodies"], 1):
        if body["parent"] == number:
            inner += f'<body name="b{index}" {place(body["place"])}>'
            mass = body["mass"]
            inner += "".join(
                joint_xml(f"j{index}-{at}", joint) for at, joint in enumerate(body["joints"])
            )
            inner += (
                f'<inertial mass="{mass[0]!r}" pos="{text(mass[1:4])}"'
                f' diaginertia="{text(mass[4:7])}" quat="{text(mass[7:])}"/>'
            )
            inner += body_xml(scene, index) + "</body>"
    return inner


def object_xml(number, thing):
    if thing is None:
        return ""
    kind, index = thing
    if kind == "zone":
        return f'site="z{index}"'
    letter = "g" if kind == "geom" else "b"
    return f'{kind}{number}="{letter}{index}"'


def sensor_xml(sensor):
    kind = sensor["type"]
    if "between" in sensor:
        target = " ".join(object_xml(at, one) for at, one in enumerate(sensor["between"], 1))
        if kind == "contact":
            target += f' num="{sensor["num"]}" reduce="{sensor["reduce"]}" data="{" ".join(FIELDS)}"'
        else:
            target += f' cutoff="{sensor["reach"]!r}"'
    elif kind == "insidesite":
        target = f'site="z{sensor["zone"]}" objtype="site" objname="s{sensor["site"]}"'
    elif kind.startswith("frame"):
        target = f'objtype="site" objname="s{sensor["site"]}"'
        if "reference" in sensor:
            target += f' reftype="site" refname="s{sensor["reference"]}"'
    elif "site" in sensor:
        target = f'site="s{sensor["site"]}"'
        if kind == "rangefinder":
            target += f' data="{" ".join(RAY_FIELDS)}"'
    elif "zone" in sensor:
        target = f'site="z{sensor["zone"]}"'
    elif "joint" in sensor:
        target = 'joint="j{}-{}"'.format(*sensor["joint"])
    elif "actuator" in sensor:
        target = f'actuator="a{sensor["actuator"]}"'
    elif "body" in sensor:
        target = f'body="{"world" if sensor["body"] == 0 else "b" + str(sensor["body"])}"'
    else:
        target = ""
    if "delay" in sensor:
        target += f' delay="{sensor["delay"]!r}" nsample="8" interp="{sensor["interp"]}"'
    return f"<{kind} {target}/>"


def actuator_xml(index, actuator):
    on = (
        'joint="j{}-{}"'.format(*actuator["joint"])
        if "joint" in actuator
        else f'site="s{actuator["site"]}"'
    )
    limit = actuator.get("range")
    limit = f'forcelimited="true" forcerange="{text(limit)}"' if limit else ""
    return (
        f'<general name="a{index}" {on} gear="{text(actuator["gear"])}" gaintype="affine"'
        f' biastype="affine" gainprm="{text(actuator["gain"])}"'
        f' biasprm="{text(actuator["bias"])}" {limit}/>'
    )


def readings(scene, integrator, steps):
    """What the sensors show after each step."""
    actuators = "".join(actuator_xml(*item) for item in enumerate(scene["actuators"]))
    sensors = "".join(sensor_xml(sensor) for sensor in scene["sensors"])
    # MuJoCo reads the rows of a picture, from the far one to the near one.
    field = "  ".join(text(row) for row in reversed(FIELD_ROWS))
    vertices = "  ".join(text(vertex) for vertex in scene["mesh"])
    model = mujoco.MjModel.from_xml_string(
        f"""<mujoco><compiler angle="radian"/>
          <option integrator="{integrator}" cone="{scene["cone"]}" magnetic="{text(scene["magnetic"])}"
            iterations="200" tolerance="1e-14" ls_iterations="100" ls_tolerance="1e-6"
            ccd_iterations="200" ccd_tolerance="1e-12"/>
          <asset><mesh name="mesh" vertex="{vertices}"/>
            <hfield name="hfield" nrow="5" ncol="6" size="0.6 0.5 0.3 0.1" elevation="{field}"/>
          </asset>
          <worldbody>{body_xml(scene, 0)}</worldbody>
          <actuator>{actuators}</actuator><sensor>{sensors}</sensor></mujoco>"""
    )
    assert np.allclose(model.hfield_data.reshape(5, 6), FIELD_ROWS)
    data = mujoco.MjData(model)
    state = scene["state"]
    if state:
        data.qpos[:] = state["positions"]
        data.qvel[:] = state["velocities"]
        data.qfrc_applied[:] = state["joint_forces"]
        data.xfrc_applied[1:] = state["body_forces"]
        data.ctrl[:] = state["controls"]
    rows = []
    for _ in range(steps):
        # What the sensors see is at the start of the step, which Runge-Kutta leaves.
        start_data = copy.copy(data)
        mujoco.mj_forward(model, start_data)
        mujoco.mj_step(model, data)
        shown = data.sensordata.copy()
        for number, sensor in enumerate(scene["sensors"]):
            if sensor["type"] == "torque" and scene["sites"][sensor["site"]]["body"] == 0:
                start = model.sensor_adr[number]
                shown[start : start + 3] = torque_on_world(model, start_data, sensor["site"])
        rows.append([float(f"{value:.10g}") for value in shown])
    assert not any(warning.number for warning in data.warning)
    return model, rows


def torque_on_world(model, data, site):
    """The sum of what MuJoCo finds for the bodies that hang on the world.

    Its own number for the world is the sum of torques about different points: each is about
    the centre of mass of all that hangs on the same body.
    """
    torque = np.zeros(3)
    for body in range(1, model.nbody):
        if model.body_parentid[body] == 0:
            own, force = data.cfrc_int[body][:3], data.cfrc_int[body][3:]
            torque += own + np.cross(data.subtree_com[body] - data.site_xpos[site], force)
    return data.site_xmat[site].reshape(3, 3).T @ torque


def quaternion(random):
    values = random.normal(size=4)
    return [round(float(value), 3) for value in values / np.linalg.norm(values)]


def vector(random, size):
    return [round(float(value), 3) for value in random.uniform(-size, size, 3)]


def mass(random):
    center = vector(random, 0.03)
    return [0.8, *center, 0.004, 0.005, 0.006, *quaternion(random)]


def joint(kind, axis=(0.0, 0.0, 1.0), pos=(0.0, 0.0, 0.0), **others):
    return {"type": kind, "axis": list(axis), "pos": list(pos)} | others


def empty(**parts):
    names = ["bodies", "shapes", "sites", "zones", "actuators", "sensors"]
    return {name: [] for name in names} | {
        "cone": "pyramidal",
        "magnetic": [0.0, -0.5, 0.0],
        "mesh": pairs.MESHES[2],
        "state": None,
    } | parts


def crowd(random, cone):
    """A vehicle on the floor with an arm of all kinds of joints, beyond some limits, and a
    second body that lies on it. All kinds of sensors look at it."""
    bodies = [
        {"parent": 0, "place": [0, 0, 0, *STRAIGHT], "joints": [joint("free")]},
        {
            "parent": 1,
            "place": [0.25, 0.0, 0.05, 0.8, 0.6, 0.0, 0.0],
            "joints": [
                joint("hinge", (0, 1, 0), (0, 0, 0.05), damping=0.05, range=[-0.2, 0.3]),
                joint("slide", (1, 0, 0), damping=2.0, stiffness=30.0, springref=0.02, armature=0.1),
            ],
        },
        {
            "parent": 2,
            "place": [0.0, 0.2, 0.0, *quaternion(random)],
            "joints": [joint("ball", pos=(0, -0.1, 0), damping=0.02, stiffness=0.5, range=[0, 0.4])],
        },
        {"parent": 1, "place": [0, 0, 0.3, *quaternion(random)], "joints": []},
        {
            "parent": 4,
            "place": [0.0, 0.1, 0.0, *STRAIGHT],
            "joints": [
                joint("slide", (0, 1, 0), range=[-0.1, 0.1], margin=0.05),
                joint("hinge", (0.6, 0, 0.8), ref=0.3, stiffness=0.4, springref=0.1),
            ],
        },
        {"parent": 0, "place": [0, 0, 0, *STRAIGHT], "joints": [joint("free")]},
    ]
    for body in bodies:
        body["mass"] = mass(random)
    shapes = [
        {"body": 0, "form": "plane", "size": [0, 0, 0], "place": [0, 0, 0, *STRAIGHT]},
        {"body": 1, "form": "box", "size": [0.12, 0.1, 0.05], "place": [0, 0, 0, *STRAIGHT]},
        {"body": 1, "form": "sphere", "size": [0.05, 0, 0], "place": [-0.15, 0, -0.01, *STRAIGHT], "condim": 6},
        {"body": 3, "form": "capsule", "size": [0.03, 0.1, 0], "place": [0, 0, 0, *STRAIGHT], "condim": 4},
        {"body": 5, "form": "ellipsoid", "size": [0.05, 0.06, 0.07], "place": [0, 0, 0.05, *STRAIGHT], "condim": 1},
        {"body": 6, "form": "sphere", "size": [0.08, 0, 0], "place": [0, 0, 0, *STRAIGHT]},
    ]
    sites = [
        {"body": body, "place": [*vector(random, 0.1), *quaternion(random)]}
        for body in range(len(bodies) + 1)
    ]
    # One that looks down from above the vehicle.
    sites.append({"body": 4, "place": [0.02, 0.01, 0.1, 0.1, 0.9, 0.2, 0.1]})
    zones = [
        {"body": 1, "form": "box", "size": [0.2, 0.2, 0.02], "place": [0, 0, -0.05, *STRAIGHT]},
        {"body": 1, "form": "sphere", "size": [0.06, 0, 0], "place": [0.12, 0.1, -0.05, *STRAIGHT]},
        {"body": 1, "form": "capsule", "size": [0.06, 0.05, 0], "place": [-0.15, 0, -0.05, *quaternion(random)]},
        {"body": 6, "form": "ellipsoid", "size": [0.09, 0.1, 0.09], "place": [0, 0, 0, *quaternion(random)]},
        {"body": 0, "form": "cylinder", "size": [0.3, 0.1, 0], "place": [0, 0, 0, *STRAIGHT]},
        {"body": 6, "form": "sphere", "size": [0.02, 0, 0], "place": [0, 0, 0.1, *STRAIGHT]},
    ]
    actuators = [
        {"joint": [2, 0], "gear": [2, 0, 0, 0, 0, 0], "gain": [3, 0, 0], "bias": [0, 0, -0.3]},
        {"joint": [3, 0], "gear": [1, 0.5, -0.3, 0, 0, 0], "gain": [2, 0, 0], "bias": [0, -2, -0.4]},
        {"joint": [5, 0], "gear": [1, 0, 0, 0, 0, 0], "gain": [50, 0, 0], "bias": [0, -50, 0], "range": [-1, 1]},
        {"site": 4, "gear": [0, 0, 1, 0, 0, 0.1], "gain": [1, 0, 0], "bias": [0, 0, 0]},
        {"joint": [5, 1], "gear": [0.5, 0, 0, 0, 0, 0], "gain": [1, 0.1, 0.2], "bias": [0.1, 0, 0]},
    ]
    sensors = []
    at_site = ["accelerometer", "gyro", "velocimeter", "magnetometer", "rangefinder", "force", "torque"]
    frame = ["framepos", "framequat", "framexaxis", "frameyaxis", "framezaxis", "framelinvel", "frameangvel"]
    for site in range(len(sites)):
        sensors += [{"type": kind, "site": site} for kind in at_site]
        sensors += [{"type": kind, "site": site} for kind in frame + ["framelinacc", "frameangacc"]]
        if site in (1, 3, 5):
            for reference in (0, 2, 6):
                sensors += [{"type": kind, "site": site, "reference": reference} for kind in frame]
    # Attitudes between two samples.
    sensors += [
        {"type": "framequat", "site": 3, "delay": 0.003, "interp": interpolation}
        for interpolation in ("zoh", "linear", "cubic")
    ]
    for body in range(len(bodies) + 1):
        sensors += [{"type": kind, "body": body} for kind in ("subtreecom", "subtreelinvel", "subtreeangmom")]
    for one in ([2, 0], [2, 1], [5, 0], [5, 1]):
        sensors += [{"type": kind, "joint": one} for kind in ("jointpos", "jointvel", "jointactuatorfrc")]
    sensors += [{"type": kind, "joint": [3, 0]} for kind in ("ballquat", "ballangvel")]
    for one in ([2, 0], [3, 0], [5, 0]):
        sensors += [{"type": f"jointlimit{kind}", "joint": one} for kind in ("pos", "vel", "frc")]
    for one in range(len(actuators)):
        sensors += [{"type": f"actuator{kind}", "actuator": one} for kind in ("pos", "vel", "frc")]
    sensors += [{"type": "touch", "zone": zone} for zone in range(len(zones))]
    sensors += [
        {"type": "insidesite", "zone": zone, "site": site}
        for zone in range(len(zones))
        for site in (1, 6)
    ]
    couples = [
        [None, None],
        [["body", 1], None],
        [None, ["body", 1]],
        [["geom", 0], ["geom", 1]],
        [["geom", 1], ["geom", 0]],
        [["subtree", 1], ["body", 6]],
        [["body", 6], ["subtree", 1]],
        [["zone", 4], ["subtree", 1]],
        [["zone", 1], None],
        [["subtree", 2], ["body", 6]],
    ]
    sensors += [
        {"type": "contact", "between": couple, "num": count, "reduce": reduction}
        for couple in couples
        for reduction, count in [("none", 1), ("mindist", 3), ("maxforce", 3), ("netforce", 1)]
    ]
    for couple in ([["geom", 2], ["geom", 4]], [["body", 1], ["body", 5]], [["body", 6], ["geom", 3]]):
        sensors += [
            {"type": kind, "between": couple, "reach": 2.0} for kind in ("distance", "normal", "fromto")
        ]
    sensors += [{"type": kind} for kind in ("clock", "e_potential", "e_kinetic")]
    state = {
        # The arm is beyond the limits of the hinge and the ball joint, and the ball lies on
        # the vehicle and against the floor.
        "positions": [0.1, 0.2, 0.049, 0.999, 0.0, 0.0, 0.04]
        + [0.34, 0.03, 0.9, 0.3, 0.1, -0.2, 0.07, 0.5]
        + [-0.02, 0.36, 0.0785, *STRAIGHT],
        "velocities": [0.3, -0.2, -0.1, 0.4, -0.3, 0.5, 1.0, 0.2, -2.0, 1.0, 1.5, 0.3, -2.0]
        + [0.1, -0.4, 0.0, 1.0, 2.0, 3.0],
        "joint_forces": [round(float(value), 2) for value in random.uniform(-0.5, 0.5, 19)],
        "body_forces": [vector(random, 1.0) + vector(random, 0.1) for _ in bodies],
        "controls": [0.4, -0.3, 0.05, 0.7, 0.2],
    }
    return empty(
        name=f"crowd {cone}",
        cone=cone,
        magnetic=[0.2, 0.4, -0.3],
        bodies=bodies,
        shapes=shapes,
        sites=sites,
        zones=zones,
        actuators=actuators,
        sensors=sensors,
        state=state,
    )


def towards(way, random):
    """An attitude whose z axis has a direction."""
    z = np.array(way) / np.linalg.norm(way)
    half = np.array([1.0 + z[2], -z[1], z[0], 0.0]) if z[2] > -0.99 else np.array([0, 1.0, 0, 0])
    half /= np.linalg.norm(half)
    turn = random.uniform(-1.5, 1.5)
    result = np.zeros(4)
    mujoco.mju_mulQuat(result, half, np.array([np.cos(turn), 0, 0, np.sin(turn)]))
    return [round(float(value), 6) for value in result]


FORMS = ["sphere", "capsule", "ellipsoid", "cylinder", "box", "mesh", "hfield", "plane"]
SIZE = [0.2, 0.3, 0.25]


def fixed(position, attitude=STRAIGHT):
    place = [*position, *attitude]
    return {"parent": 0, "place": place, "mass": [1, 0, 0, 0, 1, 1, 1, *STRAIGHT], "joints": []}


def rays(random):
    """Rays at every form of shape, from outside and inside, that hit and that miss."""
    scene = empty(name="rays")

    def look(body, origin, way):
        scene["sensors"].append({"type": "rangefinder", "site": len(scene["sites"])})
        scene["sites"].append({"body": body, "place": [*origin, *towards(way, random)]})

    for index, form in enumerate(FORMS + ["plane"]):
        center = np.array([10.0 * index, 0.0, 0.0])
        scene["bodies"].append(fixed(center.tolist(), quaternion(random)))
        size = [0.5, 0.4, 0] if index == 7 else [0, 0, 0] if form == "plane" else SIZE
        shape = {"body": index + 1, "form": form, "size": size}
        scene["shapes"].append(shape | {"place": [0.02, -0.03, 0.04, *quaternion(random)]})
        for number in range(16):
            origin = center + (vector(random, 0.12) if number < 4 else 0)
            if number >= 4:
                way = random.normal(size=3)
                origin = center + way / np.linalg.norm(way) * random.uniform(0.9, 2.0)
            origin = [round(float(value), 3) for value in origin]
            aim = center + random.uniform(-0.35, 0.35, 3) if number >= 4 else random.normal(size=3)
            look(0, origin, aim - origin if number >= 4 else aim)
    # Through what is hidden and what belongs to the same body, at a sphere behind.
    last = len(scene["bodies"])
    for offset, hidden in [(1.0, True), (2.0, False), (3.0, False)]:
        scene["bodies"].append(fixed([offset, 20.0, 0.0]))
        scene["shapes"].append(
            {"body": len(scene["bodies"]), "form": "sphere", "size": [0.1, 0, 0]}
            | {"place": [0, 0, 0, *STRAIGHT], "hidden": hidden}
        )
    look(0, [0, 20.0, 0.01], [1, 0, 0])
    look(last + 2, [0, 0, 0.01], [1, 0, 0])
    look(last + 3, [-0.5, 0, 0.01], [1, 0, 0])
    # A shape of the world is not seen from the world, but from everywhere else.
    scene["shapes"].append(
        {"body": 0, "form": "sphere", "size": [0.1, 0, 0], "place": [3.5, 20, 0, *STRAIGHT]}
    )
    look(0, [3.2, 20.0, 0.01], [1, 0, 0])
    look(last + 3, [0, 0, 0.01], [1, 0, 0])
    return scene


def distances(random):
    """The distance between all forms of shapes that end, and between them and a plane."""
    scene = empty(name="distances")
    ending = FORMS[:6]
    couples = [(a, b) for i, a in enumerate(ending) for b in ending[i:]]
    couples += [("plane", form) for form in ending] + [(form, "plane") for form in ending[:3]]
    for number, couple in enumerate(couples):
        # Overlapping a little, near and beyond the reach.
        for depth, apart in enumerate([0.38, 0.75, 1.9]):
            names = []
            way = random.normal(size=3)
            way = way / np.linalg.norm(way) * apart
            for side, form in enumerate(couple):
                attitude = quaternion(random)
                offset = way if side else 0 * way
                if couple[1 - side] == "plane":
                    # Above it, whose own attitude is straight.
                    offset = np.array([0.1, 0.2, [0.15, 0.6, 1.9][depth]])
                elif form == "plane":
                    offset, attitude = 0 * way, STRAIGHT
                position = np.array([10.0 * number, 10.0 * depth, 0.0]) + offset
                position = [round(float(value), 3) for value in position]
                scene["bodies"].append(fixed(position, attitude))
                names.append(["geom", len(scene["shapes"])])
                size = [0, 0, 0] if form == "plane" else SIZE
                scene["shapes"].append(
                    {"body": len(scene["bodies"]), "form": form, "size": size}
                    | {"place": [0, 0, 0, *STRAIGHT]}
                )
            scene["sensors"] += [
                {"type": kind, "between": names, "reach": 1.0}
                for kind in ("distance", "normal", "fromto")
            ]
    return scene


def make():
    random = np.random.Generator(np.random.PCG64(SEED))
    scenes = [
        (crowd(random, "pyramidal"), ["Euler", "RK4", "implicitfast"], STEPS),
        (crowd(random, "elliptic"), ["implicitfast"], STEPS),
        (rays(random), ["Euler"], 1),
        (distances(random), ["Euler"], 1),
    ]
    lines = ['{"field": ' + json.dumps(FIELD_ROWS) + ',\n"scenes": [']
    for index, (scene, integrators, steps) in enumerate(scenes):
        parts = [json.dumps(name) + ": " + json.dumps(part) for name, part in scene.items()]
        lines.append("{" + ",\n".join(parts) + ',\n"rows": {')
        for last, integrator in enumerate(integrators, 1 - len(integrators)):
            rows = readings(scene, integrator, steps)[1]
            rows = [json.dumps(row) for row in rows]
            lines.append(f'"{integrator}": [' + ",\n".join(rows) + ("]" if last == 0 else "],"))
        lines.append("}}" if index + 1 == len(scenes) else "}},")
    lines.append("]}")
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    store(Path(__file__).with_name("truth.json"), make)
