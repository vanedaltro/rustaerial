"""Stores what MuJoCo calculates for actuators with a controller, a motor or suction inside:
tests/servos/forces.json.

    python tests/data/servo.py --write

See forces.py.
"""

from pathlib import Path

from forces import EXACT, store_cases

OUTPUT = Path(__file__).resolve().parents[1] / "servos/forces.json"
INTEGRATORS = ["Euler", "implicitfast", "RK4"]

# A free body with a chain of a hinge and a ball joint, and a slide on a second branch.
BODIES = """<worldbody><site name="world" quat="0.9 0.1 -0.2 0.3"/>
<body name="base"><freejoint/><geom size="0.1 0.2 0.05" type="box"/>
<site name="root" euler="20 0 40"/>
<body name="left" pos="0 0.2 0"><joint name="shoulder" axis="0 1 0" damping="0.01"/>
<geom type="capsule" size="0.03 0.1" pos="0 0 -0.1"/>
<body name="hand" pos="0.1 0 -0.2"><joint name="wrist" type="ball" damping="0.002"/>
<geom size="0.05" pos="0.02 0 0"/><site name="palm" pos="0.05 0 0" euler="0 30 10"/></body></body>
<body name="right" pos="0 -0.2 0"><joint name="slide" type="slide" axis="1 0 1"/>
<geom size="0.06" pos="0 0.05 0"/><site name="tip" pos="0 0.1 0" euler="50 0 0"/></body></body>
</worldbody>"""
TENDONS = """<tendon><fixed name="arm" LIMIT><joint joint="shoulder" coef="0.7"/>
<joint joint="slide" coef="2"/></fixed><fixed name="one"><joint joint="shoulder" coef="-1.5"/>
</fixed></tendon>"""
# A ball joint on the world, and a free body.
SIMPLE = """<worldbody><site name="world" quat="0.9 0.1 -0.2 0.3"/>
<body name="arm"><joint name="ball" type="ball"/><geom type="box" size="0.1 0.2 0.3" mass="0.5"/>
<site name="palm" euler="0 30 10"/></body>
<body name="flyer" pos="1 0 0"><freejoint/><geom type="box" size="0.1 0.2 0.3" mass="0.5"/>
<site name="tip" euler="50 0 0"/></body></worldbody>"""
# MuJoCo scales the torque of these to their limit, and then asks whether it is below the limit
# before it takes their damping into account. Rounding decides that, so nobody can compare it:
# with this integrator they have no damping.
WEAK = {
    "a weak servo": '<orientation joint="wrist" kp="0.3" forcerange="0 0.05"/>',
    "two bodies": '<orientation site="palm" refsite="tip" kp="3" forcerange="0 0.5"/>',
}
FULL_MOTOR = (
    'motorconst="0.2 0.3" resistance="0.5" inductance="0.01" cogging="0.02 12 0.3"'
    ' input="pos vel ff voltage" controller="1 2 0.1 30 0.5 24" thermal="2 0 60 0.004 25 20"'
    ' lugre="100 0.1 0.01 0.02 0.1"'
)


def model(actuators, integrator="Euler", bodies=BODIES, limit="", option="", more=""):
    tendons = TENDONS.replace("LIMIT", limit) if bodies is BODIES else ""
    return (
        f'<mujoco><option integrator="{integrator}" {EXACT}>{option}</option>{bodies}{tendons}'
        f"<actuator>{actuators}</actuator>{more}</mujoco>"
    )


def controllers():
    """`pid`: what acts, its control values and its activations."""
    return {
        "a plain controller": ('<pid joint="shoulder" kp="3" kv="0.2"/>', [0.4, -0.2], []),
        "a controller with all parts": (
            '<pid joint="shoulder" kp="3" kv="0.05" ki="20" imax="0.01" slewmax="5" gear="2"'
            ' posrange="-1 1" velrange="-2 2" ffrange="-0.1 0.1" input="pos vel ff"/>',
            [1.4, 3, 0.7],
            [0.1, 0.004],
        ),
        "a controller at the limit of its force": (
            '<pid joint="shoulder" kp="3" kv="0.05" ki="20" forcerange="-0.1 0.1"/>',
            [0.4, 0.1],
            [0.004],
        ),
        "a controller that acts early": (
            '<general joint="slide" gaintype="pid" biastype="affine" dyntype="pid" gainprm="20"'
            ' biasprm="0.1 -30 -0.1" dynprm="0.3 2" actearly="true" actrange="-0.2 0.3"/>',
            [0.4, 0.1],
            [0.25, -0.1],
        ),
        "a controller of a tendon": (
            '<pid tendon="arm" kp="3" kv="0.2" ki="5" slewmax="3"/><pid tendon="one" kp="1"'
            ' dampratio="0.5"/>',
            [0.4, -0.2, 0.3, 0],
            [0.1, 0.1],
        ),
        "a controller of an angle": (
            '<pid joint="wrist" kp="0.2" kv="0.002" ki="1" slewmax="9" gear="0.8 0.6 0"/>'
            '<pid site="palm" refsite="world" kp="0.2" kv="0.002" gear="0 0 0 0 0.6 0.8"/>',
            [6.5, 0.1, -7, 0.3],
            [-6.4, 0.1],
        ),
        "a controller of the speed": (
            '<pid joint="slide" kp="0" kv="20" input="vel ff" ctrlrange="-1 1"/>',
            [0.5, 0.1],
            [],
        ),
    }


def motors():
    lugre = 'lugre="100 0.1 0.1 0.2 0.1"'
    return {
        "a plain motor": ('<dcmotor joint="shoulder" motorconst="0.2" resistance="0.5"/>', [3], []),
        "a motor with all parts": (
            f'<dcmotor joint="shoulder" {FULL_MOTOR}/>',
            [0.5, 0.2, 0.1, 1],
            [0.3, 0.05, 30, 1e-4, 0.7],
        ),
        "a motor at all limits": (
            f'<dcmotor joint="shoulder" {FULL_MOTOR} saturation="0 0.8 100" ctrlrange="-1 1"/>',
            [1.5, 0.2, 0.1, 30],
            [0.3, 0.5, 30, 1e-4, 1.5],
        ),
        "a motor at the limit of its voltage": (
            '<dcmotor joint="shoulder" motorconst="0.2" resistance="0.5" input="pos vel"'
            ' controller="1 0 0.1 0 0 1"/>',
            [9, 0.2],
            [],
        ),
        "a motor with a controller": (
            '<dcmotor joint="shoulder" motorconst="0.2" resistance="0.5" input="pos vel ff"'
            ' controller="1 3 0.05 0 0.01" thermal="2 0 60 0.004 25 20"/>',
            [0.3, 0.2, 0.1],
            [0.02, 50],
        ),
        "a motor with inductance and a limited current": (
            '<dcmotor joint="shoulder" motorconst="0.2" resistance="0.5" inductance="0 0.02"'
            ' saturation="0.3" gear="2"/>',
            [3],
            [0.5],
        ),
        "a motor that nothing drives": (
            f'<dcmotor joint="shoulder" resistance="1" input="none" {lugre}/>',
            [],
            [1e-4],
        ),
        "motors of tendons": (
            f'<dcmotor tendon="arm" motorconst="0.2" resistance="0.5" {lugre}/>'
            '<dcmotor tendon="one" motorconst="0.2" resistance="0.5" cogging="0.02 12 0.3"/>',
            [3, -2],
            [1e-4],
        ),
    }


def attitudes():
    integrated = 'gaintype="so3" biastype="so3" dyntype="integrator" gainprm="0.4"'
    integrated += ' biasprm="0.01 -0.4 -0.004"'
    return {
        "a ball joint": ('<orientation joint="wrist" kp="0.3" kv="0.003"/>', [0.4, -0.2, 0.9], []),
        "a ball joint with a quaternion": (
            '<orientation joint="wrist" kp="0.3" dampratio="1" input="quat"/>',
            [-0.4, 0.2, 0.9, 1.2],
            [],
        ),
        "no quaternion at all": (
            '<orientation joint="wrist" kp="0.3" input="quat" ctrlrange="-1 1"/>',
            [0, 0, 0, 0],
            [],
        ),
        "a weak servo": (
            '<orientation joint="wrist" kp="0.3" kv="0.003" forcerange="0 0.05"/>',
            [0.4, -0.2, 0.9],
            [],
        ),
        "a turn for ever": (
            f'<general joint="wrist" {integrated}/>',
            [4, -2, 9],
            [1.2, -0.6, 2.7],
        ),
        "a turn that acts early": (
            f'<general joint="wrist" {integrated} actearly="true" actrange="-2 2"/>',
            [4, -2, 9],
            [1.2, -0.6, 1.9],
        ),
        "a place against one of the world": (
            '<orientation site="palm" refsite="world" kp="0.3" kv="0.003"/>',
            [0.4, -0.2, 0.9],
            [],
        ),
        "a place against one of its chain": (
            '<orientation site="palm" refsite="root" kp="0.3" dampratio="0.6"/>'
            '<position joint="shoulder" kp="1" kv="0.1"/>',
            [0.4, -0.2, 0.9, 0.2],
            [],
        ),
        "a place against one of another branch": (
            '<orientation site="palm" refsite="tip" kp="0.3" kv="0.001"/>',
            [0.4, -0.2, 0.9],
            [],
        ),
    }


def simple_attitudes():
    return {
        "a single ball joint": (
            '<orientation joint="ball" kp="3" kv="3"/>'
            '<orientation site="tip" refsite="world" kp="3" kv="3"/>',
            [0.4, -0.2, 0.9, 0.1, 0.2, 0.3],
            [],
        ),
        "two bodies": (
            '<orientation site="palm" refsite="tip" kp="3" kv="0.1" forcerange="0 0.5"/>',
            [0.4, -0.2, 0.9],
            [],
        ),
    }


def suction(cases):
    """Cups that hold something. Nothing is turned or moved at random: they start in touch."""
    plate = """<worldbody><geom name="roof" type="plane" size="1 1 1" zaxis="0 0 -1" pos="0 0 1"/>
<body name="cup" pos="0 0 0.95"><freejoint/><geom type="box" size="0.1 0.1 0.0505" mass="0.4"/>
</body></worldbody>"""
    near = plate.replace('mass="0.4"', 'mass="0.4" margin="0.01" gap="0.01"').replace("0505", "049")
    grip = """<worldbody><geom type="plane" size="1 1 1" pos="0 0 -0.0995"/>
<body name="arm" pos="0 0 0.3"><joint name="lift" type="slide" axis="0 0 1"/><geom size="0.02"/>
<body name="cup" pos="0 0 -0.1">RIM</body></body>
<body name="load"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="0.3"/></body>
</worldbody>"""
    # Spheres, because all programs agree about where they touch.
    spots = ["0.03 0 -0.09", "-0.02 0.03 -0.09", "-0.02 -0.03 -0.09"]
    rim = "".join(f'<geom size="0.0105" pos="{spot}" condim="CONDIM"/>' for spot in spots)
    grip = grip.replace("RIM", rim)
    stuck = '<adhesion body="cup" gain="12" ctrlrange="0 1"/>'
    still = {"turn": 0, "speed": 0}
    for cone in ["pyramidal", "elliptic"]:
        for integrator in INTEGRATORS:
            option = f'<option cone="{cone}"/>'
            cases[f"a cup on a roof, {cone}, {integrator}"] = {
                "xml": model(stuck, integrator, plate, more=option),
                "controls": [0.8],
                **still,
            }
            for size in [1, 3, 4]:
                lift = '<position joint="lift" kp="200" kv="20"/>'
                cases[f"a cup that lifts, {cone} {size}, {integrator}"] = {
                    "xml": model(
                        stuck + lift, integrator, grip.replace("CONDIM", str(size)), more=option
                    ),
                    "controls": [2, 0.05],
                    **still,
                }
    cases["a weak cup"] = {"xml": model(stuck, bodies=plate), "controls": [0.1], **still}
    cases["a cup at the limit of its force"] = {
        "xml": model(stuck.replace("gain", 'forcerange="0 5" gain'), bodies=plate),
        "controls": [0.8],
        **still,
    }
    cases["a world that pulls"] = {
        "xml": model(stuck.replace("cup", "world"), bodies=plate),
        "controls": [0.8],
        **still,
    }
    cases["a cup that is near"] = {"xml": model(stuck, bodies=near), "controls": [1], **still}
    cases["a cup without contacts that push"] = {
        "xml": model(stuck, bodies=plate, option='<flag constraint="disable"/>'),
        "controls": [0.8],
        **still,
    }
    cases["a cup without contacts that push, near"] = {
        "xml": model(stuck, bodies=near, option='<flag constraint="disable"/>'),
        "controls": [0.8],
        "steps": 1,
        **still,
    }
    sensors = "".join(f'<{kind} actuator="a"/>' for kind in ["actuatorpos", "actuatorvel"])
    cases["a cup with sensors"] = {
        "xml": model(
            stuck.replace("body", 'name="a" body')
            + '<general body="cup" gainprm="2" biastype="affine" biasprm="1 2 -3"/>',
            bodies=grip.replace("CONDIM", "3"),
            more=f'<sensor>{sensors}<actuatorfrc actuator="a"/><jointactuatorfrc joint="lift"/>'
            '<touch site="s"/><force site="s"/></sensor>',
        ).replace('<geom size="0.02"/>', '<geom size="0.02"/><site name="s" size="0.2"/>'),
        "controls": [0.9, 0.2],
        "turn": 0,
        "speed": 0.002,
    }


def cases():
    result = {}
    groups = [(controllers(), BODIES), (motors(), BODIES), (attitudes(), BODIES)]
    groups.append((simple_attitudes(), SIMPLE))
    for group, bodies in groups:
        for name, (actuators, controls, activations) in group.items():
            for integrator in INTEGRATORS:
                if name in WEAK and integrator == "implicitfast":
                    actuators = WEAK[name]
                result[f"{name}, {integrator}"] = {
                    "xml": model(actuators, integrator, bodies),
                    "controls": controls,
                    "activations": activations,
                }
    lugre = 'lugre="100 0.1 0.1 0.2 0.1"'
    team = (
        '<motor tendon="arm"/><position tendon="arm" kp="2" kv="1" forcerange="-0.3 0.3"/>'
        '<pid tendon="arm" kp="2" kv="1"/>'
        f'<dcmotor tendon="arm" motorconst="0.2" resistance="0.5" {lugre}/>'
        '<motor tendon="one"/>'
    )
    for integrator in INTEGRATORS:
        for name, limit in [("at", "-0.5 0.5"), ("in", "-50 50"), ("on one side of", "-50 0")]:
            result[f"a tendon {name} its limits, {integrator}"] = {
                "xml": model(team, integrator, limit=f'actuatorfrcrange="{limit}"'),
                "controls": [1, 0.5, 0.3, 0.1, 2, 0.2],
                "activations": [1e-4],
            }
    strong = (
        '<pid joint="shoulder" kp="3" kv="20"/>'
        '<orientation site="palm" refsite="root" kp="3" kv="5"/>'
        '<dcmotor tendon="one" motorconst="3" resistance="0.5"/>'
    )
    result["strong damping"] = {
        "xml": model(strong, "implicitfast"),
        "controls": [0.1, 0, 0.4, -0.2, 0.9, 2],
    }
    groups = '<dcmotor joint="shoulder" group="2" FULL/><pid joint="slide" ki="1" group="2"/>'
    off = {
        "xml": model(groups.replace("FULL", FULL_MOTOR)).replace(
            "<option ", '<option actuatorgroupdisable="2" '
        ),
        "controls": [0.5, 0.2, 0.1, 1, 0.3, 0],
        "activations": [0.3, 0.05, 30, 1e-4, 0.7, 0.2],
    }
    result["actuators that are off"] = off
    result["no actuation at all"] = {
        **off,
        "xml": model(groups.replace("FULL", FULL_MOTOR), option='<flag actuation="disable"/>'),
    }
    result["control values without limits"] = {
        "xml": model(
            '<pid joint="shoulder" kp="1" kv="0.05" posrange="-0.1 0.1" velrange="-0.1 0.1"'
            ' ffrange="-0.01 0.01" input="pos vel ff"/>',
            option='<flag clampctrl="disable"/>',
        ),
        "controls": [0.5, 0.4, 0.1],
    }
    held = BODIES.replace('name="shoulder"', 'name="shoulder" actuatorfrcrange="-0.05 0.05"')
    both = f'<pid joint="shoulder" kp="3" kv="0.2"/><dcmotor joint="shoulder" {FULL_MOTOR}/>'
    result["a joint that limits the force"] = {
        "xml": model(both, "implicitfast", held),
        "controls": [0.4, 0.1, 0.5, 0.2, 0.1, 1],
        "activations": [0.3, 0.05, 30, 1e-4, 0.7],
    }
    suction(result)
    return result


if __name__ == "__main__":
    store_cases(OUTPUT, cases())
