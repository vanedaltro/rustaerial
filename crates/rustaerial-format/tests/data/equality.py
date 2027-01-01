"""Makes equality/forces.json, which tests/format/equality.rs compares with, or checks it: what
equalities do in MuJoCo.

    python equality.py --write
    python equality.py --check

It needs the MuJoCo version of conformance/references/requirements.txt.
"""

from pathlib import Path

from forces import EXACT, store_cases

OUTPUT = Path(__file__).resolve().parents[1] / "equality/forces.json"

LENS = '<inertial pos="0.02 0.01 -0.03" mass="{}" diaginertia="0.012 0.02 0.015"/>'
SOFT = 'solref="0.05 0.8" solimp="0.7 0.95 0.02 0.4 3"'
# Two free bodies, and a tree with a branch.
FREE = (
    f'<body name="a" pos="0 0 2" euler="20 10 -30"><freejoint/>{LENS.format(1.5)}'
    '<site name="a" pos="0.1 0.05 0" euler="10 0 40"/></body>'
    f'<body name="b" pos="0.3 0.1 2.1" euler="0 -15 60"><freejoint/>{LENS.format(0.4)}'
    '<site name="b" pos="-0.1 0 0.05" euler="0 20 0"/></body>'
)
TREE = (
    f'<body name="base" pos="0 0 2"><freejoint/>{LENS.format(2)}<site name="base" pos="0 0 -0.1"/>'
    f'<body name="arm" pos="0.2 0 0"><joint name="shoulder" axis="0 1 0" damping="0.1"/>{LENS.format(0.3)}'
    f'<body name="hand" pos="0.3 0 0"><joint name="elbow" type="ball" damping="0.05"/>{LENS.format(0.2)}'
    '<site name="hand" pos="0.1 0 0" euler="0 0 30"/></body></body>'
    f'<body name="leg" pos="-0.2 0 0"><joint name="hip" axis="1 0 0" ref="0.2" damping="0.1"/>'
    f'<joint name="slide" type="slide" axis="0 0.6 0.8" stiffness="5"/>{LENS.format(0.3)}'
    '<site name="leg" pos="0 0 -0.2"/></body></body>'
)
# A crank, a coupler and a rocker, which a connect closes.
FOUR_BAR = (
    '<body name="crank" pos="0 0 1"><joint name="crank" axis="0 1 0" damping="0.01"/>'
    '<geom type="capsule" size="0.01" fromto="0 0 0 0 0 0.1"/>'
    '<body name="coupler" pos="0 0 0.1"><joint axis="0 1 0"/>'
    '<geom type="capsule" size="0.01" fromto="0 0 0 0.3 0 0.1"/></body></body>'
    '<body name="rocker" pos="0.3 0 1"><joint axis="0 1 0"/>'
    '<geom type="capsule" size="0.01" fromto="0 0 0 0 0 0.2"/></body>'
)
# A link of a URDF file.
LINK = (
    '<inertial><origin xyz="0.1 0 -0.2"/><mass value="0.5"/>'
    '<inertia ixx="0.01" iyy="0.02" izz="0.015" ixy="0" ixz="0" iyz="0"/></inertial>'
)


def model(world, equality, option="", more=""):
    return (
        f'<mujoco><option {EXACT} {option}/><worldbody>{world}</worldbody>'
        f"<equality>{equality}</equality>{more}</mujoco>"
    )


def cases():
    hold = {
        "connect to the world": '<connect body1="a" anchor="0.1 0.2 0.05"/>',
        "connect two bodies": '<connect body1="a" body2="b" anchor="0.1 0.2 0.05"/>',
        "connect the world to a body": '<connect body1="world" body2="b" anchor="0.4 0 2"/>',
        "connect sites": '<connect site1="a" site2="b"/>',
        "weld to the world": '<weld body1="a"/>',
        "weld two bodies": '<weld body1="a" body2="b" anchor="0.1 0 0.02"/>',
        "weld with a pose": '<weld body1="b" body2="a" anchor="0 0.1 0" '
        'relpose="0.1 0.2 0 2 0.3 0.1 -0.4"/>',
        "weld sites": '<weld site1="a" site2="b" torquescale="0.3"/>',
        "weld without an attitude": '<weld body1="a" body2="b" torquescale="0"/>',
        "weld with the other sign": '<weld body1="a" body2="b" torquescale="-2"/>',
        "soft": f'<weld body1="a" body2="b" {SOFT}/><connect body1="a" anchor="0 0 0" {SOFT}/>',
        "direct": '<weld body1="a" body2="b" solref="-300 -20"/>',
        "several that disagree": '<connect body1="a" anchor="0 0 0"/><connect body1="a" '
        'body2="b" anchor="0 0 0"/><weld body1="b"/>',
    }
    result = {name: {"xml": model(FREE, xml)} for name, xml in hold.items()}
    # Nearly half a turn, and more than that.
    result["weld far away"] = {"xml": model(FREE, hold["weld two bodies"]), "turn": 2.0, "seed": 4}
    result["weld the long way"] = {"xml": model(FREE, hold["weld sites"]), "turn": 3.0, "seed": 7}

    inside = {
        "connect in a tree": '<connect body1="hand" body2="leg" anchor="0.1 0 0"/>',
        "connect to what carries it": '<connect body1="base" body2="hand" anchor="0.4 0 0.1"/>',
        "weld in a tree": '<weld body1="hand" body2="leg" anchor="0 0.1 0"/>',
        "weld sites in a tree": '<weld site1="leg" site2="hand"/>',
        "joints": '<joint joint1="shoulder" joint2="hip" polycoef="0.1 0.5 -0.3 0.2 0.4"/>',
        "a joint and a slide": f'<joint joint1="slide" joint2="shoulder" {SOFT}/>',
        "one joint": '<joint joint1="hip" polycoef="0.2 7"/>',
    }
    result |= {name: {"xml": model(TREE, xml)} for name, xml in inside.items()}

    everything = inside["weld in a tree"] + inside["joints"] + '<connect body1="base" anchor="0 0 0"/>'
    for integrator in ["Euler", "RK4", "implicitfast"]:
        option = f'integrator="{integrator}"'
        result[f"all with {integrator}"] = {"xml": model(TREE, everything, option)}
    result["one that starts inactive"] = {
        "xml": model(FREE, '<weld body1="a" active="false"/><weld body1="b"/>'),
    }
    # Attach, release, and attach again.
    result["switched"] = {
        "xml": model(FREE, '<weld body1="a" body2="b" active="false"/><connect body1="a" anchor="0 0 0"/>'),
        "switches": [(20, 0, True), (50, 0, False), (50, 1, False), (80, 1, True)],
    }
    # URDF says with `mimic` that a joint follows another one.
    links = "".join(f'<link name="{name}">{LINK}</link>' for name in "abcd")
    turning = '<joint name="{}" type="{}"><parent link="{}"/><child link="{}"/><axis xyz="0 1 0"/>{}</joint>'
    result["joints of URDF that follow each other"] = {
        "xml": f'<robot name="r">{links}'
        + turning.format("one", "continuous", "a", "b", '<mimic joint="two" multiplier="-0.5" offset="0.1"/>')
        + turning.format("two", "prismatic", "b", "c", "<limit lower='-1' upper='1'/>")
        + turning.format("three", "revolute", "c", "d", '<limit lower="-1" upper="1"/><mimic joint="one"/>')
        + f"<mujoco><option {EXACT}/></mujoco></robot>",
    }
    flag = "<option><flag equality=\"disable\"/></option>"
    result["turned off"] = {"xml": model(FREE, hold["weld two bodies"], more=flag)}
    result["constraints turned off"] = {
        "xml": model(FREE, hold["weld two bodies"], more=flag.replace("equality", "constraint"))
    }
    result["four-bar linkage"] = {
        "xml": model(FOUR_BAR, '<connect body1="coupler" body2="rocker" anchor="0.3 0 0.1"/>'),
        "turn": 0.0,
        "speed": 0.0,
    }
    # The crank goes round for 10 s. With MuJoCo's own softness the pin gives way by 10 mm in both
    # programs, because the parts are light and fast. This one is as stiff as a real pin.
    motor = '<actuator><velocity joint="crank" kv="0.05"/></actuator>'
    for integrator in ["Euler", "RK4", "implicitfast"]:
        result[f"four-bar linkage that is driven, {integrator}"] = {
            "xml": model(
                FOUR_BAR,
                '<connect body1="coupler" body2="rocker" anchor="0.3 0 0.1" solref="0.004 1" solimp="0.9999 0.9999"/>',
                f'integrator="{integrator}"',
                more=motor,
            ),
            "turn": 0.0,
            "speed": 0.0,
            "controls": [3.0],
            "steps": 5000,
        }
    result["with contacts, a limit and friction loss"] = {
        "xml": model(
            '<geom type="plane" size="5 5 1"/><body name="a" pos="0 0 0.09"><freejoint/>'
            '<geom size="0.1"/><body name="c" pos="0 0 0.2"><joint axis="0 1 0" range="-1 2" '
            'frictionloss="0.1"/><geom size="0.05"/></body></body><body name="b" pos="0.3 0 0.09">'
            '<freejoint/><geom size="0.1"/></body>',
            '<weld body1="b" body2="c"/>',
        ),
        "turn": 0.02,
    }
    result["with sensors"] = {
        "xml": model(
            TREE,
            everything,
            more="<sensor>"
            + "".join(f'<{kind} site="{site}"/>' for kind in ["force", "torque"] for site in ["hand", "leg", "base"])
            + "</sensor>",
        )
    }
    return result


if __name__ == "__main__":
    store_cases(OUTPUT, cases())
