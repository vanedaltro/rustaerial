"""Runs the MuJoCo models of the cases and exports them for our engine."""

import json
import math

import mujoco
import numpy as np

from common import Problem, hashes, pairs, read_toml, sample

INTEGRATORS = {
    "Euler": mujoco.mjtIntegrator.mjINT_EULER,
    "RK4": mujoco.mjtIntegrator.mjINT_RK4,
    "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
}
# By MuJoCo's number: name, number of positions and of velocities.
JOINTS = {
    int(mujoco.mjtJoint.mjJNT_FREE): ("free", 7, 6),
    int(mujoco.mjtJoint.mjJNT_BALL): ("ball", 4, 3),
    int(mujoco.mjtJoint.mjJNT_HINGE): ("hinge", 1, 1),
    int(mujoco.mjtJoint.mjJNT_SLIDE): ("slide", 1, 1),
}
# By MuJoCo's number.
DYNAMICS = {
    int(mujoco.mjtDyn.mjDYN_NONE): "none",
    int(mujoco.mjtDyn.mjDYN_INTEGRATOR): "integrator",
    int(mujoco.mjtDyn.mjDYN_FILTER): "filter",
    int(mujoco.mjtDyn.mjDYN_FILTEREXACT): "exact_filter",
}


class Case:
    """A model with its start, applied forces and run settings."""

    def __init__(self, folder):
        self.folder = folder
        self.run = read_toml(folder / "mujoco.toml")
        # Several cases can share a model and differ in the integrator.
        self.file = self.run.get("model", "mujoco.xml")
        try:
            self.model = model = mujoco.MjModel.from_xml_path(str(folder / self.file))
        except ValueError as error:
            raise Problem(f"{folder / self.file}: {error}") from error
        if "integrator" in self.run:
            name = self.run["integrator"]
            if name not in INTEGRATORS:
                raise Problem(f"mujoco.toml: unknown integrator {name!r}")
            model.opt.integrator = INTEGRATORS[name]
        if "timestep" in self.run:
            model.opt.timestep = self.run["timestep"]
        self.integrator = next(
            (name for name, value in INTEGRATORS.items() if value == model.opt.integrator), None
        )
        if self.integrator is None:
            raise Problem(f"{folder / self.file}: our engine does not have this integrator")
        self.joint_forces = np.zeros(model.nv)
        for name, force in self.run.get("joint_forces", {}).items():
            joint = self.find("joint", name)
            start = model.jnt_dofadr[joint]
            size = JOINTS[model.jnt_type[joint]][2]
            if len(force) != size:
                raise Problem(f"the force on joint {name!r} needs {size} numbers")
            self.joint_forces[start : start + size] = force
        # Instead of those in the keyframe.
        self.controls = {
            self.find("actuator", name): value
            for name, value in self.run.get("controls", {}).items()
        }
        # The force and then the torque at the centre of mass, in world axes.
        self.body_forces = np.zeros((model.nbody, 6))
        for name, load in self.run.get("body_forces", {}).items():
            if set(load) != {"force", "torque"}:
                raise Problem(f"the load on body {name!r} needs `force` and `torque`")
            self.body_forces[self.find("body", name)] = [*load["force"], *load["torque"]]

    def inputs(self):
        return hashes(self.folder, ["mujoco.toml", self.file])

    def find(self, kind, name):
        try:
            return getattr(self.model, kind)(name).id
        except KeyError as error:
            raise Problem(f"the model has no {kind} {name!r}") from error

    def start(self):
        """The first keyframe, or the model as described and at rest."""
        data = mujoco.MjData(self.model)
        if self.model.nkey:
            mujoco.mj_resetDataKeyframe(self.model, data, 0)
        for actuator, value in self.controls.items():
            data.ctrl[actuator] = value
        data.qfrc_applied[:] = self.joint_forces
        data.xfrc_applied[:] = self.body_forces
        return data

    def reader(self, signals):
        """A function that reads the signals of a state."""
        model = self.model
        # mj_step leaves the bodies where they were before the step. They are
        # computed again in a copy, so that reading cannot change the run.
        view = mujoco.MjData(model)
        parts = [self.signal(view, signal) for signal in signals]

        def read(data):
            view.qpos[:], view.qvel[:] = data.qpos, data.qvel
            view.ctrl[:], view.act[:] = data.ctrl, data.act
            mujoco.mj_fwdPosition(model, view)
            mujoco.mj_fwdVelocity(model, view)
            mujoco.mj_fwdActuation(model, view)
            mujoco.mj_energyPos(model, view)
            mujoco.mj_energyVel(model, view)
            return [data.time, *(value for part in parts for value in part())]

        return read

    def signal(self, view, signal):
        """Reads one signal; README.md lists them."""
        model = self.model
        if signal == "energy":
            return lambda: [view.energy[0] + view.energy[1]]
        name, _, quantity = signal.rpartition(".")
        if quantity in ("position", "velocity"):
            joint = self.find("joint", name)
            if JOINTS[model.jnt_type[joint]][1] != 1:
                raise Problem(f"{signal!r} is only possible for a hinge or slide joint")
            if quantity == "position":
                return lambda: [view.qpos[model.jnt_qposadr[joint]]]
            return lambda: [view.qvel[model.jnt_dofadr[joint]]]
        if quantity in ("force", "activation"):
            actuator = self.find("actuator", name)
            if quantity == "force":
                return lambda: [view.actuator_force[actuator]]
            if not model.actuator_actnum[actuator]:
                raise Problem(f"{signal!r}: this actuator has no activation")
            return lambda: [view.act[model.actuator_actadr[actuator]]]
        body = self.find("body", name)
        if quantity == "attitude":
            return lambda: view.xquat[body]
        if quantity in ("x", "y", "z"):
            return lambda: [view.xpos[body]["xyz".index(quantity)]]
        if quantity in ("vx", "vy", "vz", "wx", "wy", "wz"):
            angular = quantity[0] == "w"
            index = "xyz".index(quantity[1]) + (0 if angular else 3)

            def velocity():
                result = np.zeros(6)
                kind = mujoco.mjtObj.mjOBJ_XBODY
                mujoco.mj_objectVelocity(model, view, kind, body, result, int(angular))
                return [result[index]]

            return velocity
        raise Problem(f"no MuJoCo reading for signal {signal!r}")

    def advance(self, data):
        mujoco.mj_step(self.model, data)
        if data.nefc:
            raise Problem(f"contacts or other constraints act at {data.time} s")

    def results(self, signals):
        data, read = self.start(), self.reader(signals)
        step = self.model.opt.timestep
        rows = sample(self.run, step, lambda: self.advance(data), lambda: read(data))
        return rows, self.integrator, step

    def growth(self, signals):
        """How strongly a small change of the start changes each signal.

        Moves every position, velocity and activation of the start by 1e-7, one
        at a time, and returns for each sample the largest change divided by
        1e-7. Also returns the largest of these numbers, and the number of steps.
        """
        model, step, change = self.model, self.model.opt.timestep, 1e-7
        read, largest, runs = self.reader(signals), 1.0, []
        for index in range(-1, 2 * model.nv + model.na):
            data = self.start()
            if index >= 2 * model.nv:
                data.act[index - 2 * model.nv] += change
            elif index >= model.nv:
                data.qvel[index - model.nv] += change
            elif index >= 0:
                direction = np.zeros(model.nv)
                direction[index] = 1.0
                mujoco.mj_integratePos(model, data.qpos, direction, change)

            def row():
                nonlocal largest
                for values in (data.qpos, data.qvel, data.act):
                    largest = max(largest, np.abs(values).max(initial=0.0))
                return read(data)

            runs.append(sample(self.run, step, lambda: self.advance(data), row))
        base, *others = runs
        growth = []
        for number, start in enumerate(base):
            sizes = dict.fromkeys(signals, 0.0)
            for other in others:
                for signal, (old, new) in pairs(signals, start[1:], other[number][1:]).items():
                    sizes[signal] = max(sizes[signal], abs(new - old) / change)
            growth.append(sizes)
        return growth, largest, round(base[-1][0] / step)

    def export(self):
        """The compiled model, start and forces, as text of model.json."""
        model = self.model
        self.refuse_unknown()

        def numbers(values):
            # Adding 0.0 turns -0 into 0.
            return [float(value) + 0.0 for value in values]

        bodies = []
        for body in range(1, model.nbody):
            first, count = model.body_jntadr[body], model.body_jntnum[body]
            joints = [self.joint(joint) for joint in range(first, first + count)]
            first, count = model.body_geomadr[body], model.body_geomnum[body]
            shapes = [
                {
                    "position": numbers(model.geom_pos[geom]),
                    "attitude": numbers(model.geom_quat[geom]),
                    "semi_axes": numbers(self.semi_axes(geom)),
                    # Blunt drag, slender drag, angular drag, Kutta and Magnus lift.
                    "coefficients": numbers(model.geom_fluid[geom, 1:6]),
                }
                for geom in range(first, first + count)
                if model.geom_fluid[geom, 0] > 0
            ]
            bodies.append(
                {
                    "name": model.body(body).name,
                    "parent": int(model.body_parentid[body]),
                    "position": numbers(model.body_pos[body]),
                    "attitude": numbers(model.body_quat[body]),
                    "mass": float(model.body_mass[body]),
                    "center": numbers(model.body_ipos[body]),
                    "principal_moments": numbers(model.body_inertia[body]),
                    "principal_attitude": numbers(model.body_iquat[body]),
                    "joints": joints,
                    "ellipsoids": shapes,
                }
            )
        start = self.start()
        content = {
            "source": {
                "program": "mujoco",
                "version": mujoco.__version__,
                "script": "conformance/references/generate.py",
                "inputs": self.inputs(),
            },
            "options": {
                "timestep": float(model.opt.timestep),
                "gravity": numbers(model.opt.gravity),
                "integrator": self.integrator,
                "wind": numbers(model.opt.wind),
                "density": float(model.opt.density),
                "viscosity": float(model.opt.viscosity),
            },
            "bodies": bodies,
            "start": {
                "positions": numbers(start.qpos),
                "velocities": numbers(start.qvel),
                "joint_forces": numbers(self.joint_forces),
                "body_forces": [
                    {"body": body, "force": numbers(load[:3]), "torque": numbers(load[3:])}
                    for body, load in enumerate(self.body_forces)
                    if load.any()
                ],
            },
        }
        # Models without these stay as they were before we had actuators.
        if model.opt.disableflags:
            content["options"]["implicit_damping"] = False
        if model.nu:
            content["actuators"] = [self.actuator(number) for number in range(model.nu)]
            content["start"]["controls"] = numbers(start.ctrl)
            content["start"]["activations"] = numbers(start.act)
        return compact(content)

    def actuator(self, number):
        model = self.model

        def numbers(values):
            return [float(value) + 0.0 for value in values]

        def limits(name):
            limited = getattr(model, f"actuator_{name}limited")[number]
            return numbers(getattr(model, f"actuator_{name}range")[number]) if limited else None

        def mount(site):
            return {
                "body": int(model.site_bodyid[site]),
                "position": numbers(model.site_pos[site]),
                "attitude": numbers(model.site_quat[site]),
            }

        def parameters(kind):
            shape = int(getattr(model, f"actuator_{kind}type")[number])
            values = numbers(getattr(model, f"actuator_{kind}prm")[number, :3])
            # Constant gain and no bias are both 0, affine is 1.
            if shape > 1:
                raise Problem(f"actuator {number}: this {kind} cannot be exported")
            constant = values[:1] if kind == "gain" else [0.0]
            return values if shape == 1 else [*constant, 0.0, 0.0][:3]

        first, second = (int(target) for target in model.actuator_trnid[number])
        kind = int(model.actuator_trntype[number])
        if kind == mujoco.mjtTrn.mjTRN_JOINT:
            target = {"joint": first}
        elif kind == mujoco.mjtTrn.mjTRN_JOINTINPARENT:
            target = {"joint_in_parent": first}
        elif kind == mujoco.mjtTrn.mjTRN_SITE:
            reference = mount(second) if second >= 0 else None
            target = {"site": {"site": mount(first), "reference": reference}}
        else:
            raise Problem(f"actuator {number}: what it acts on cannot be exported")
        dynamics = DYNAMICS.get(int(model.actuator_dyntype[number]))
        if dynamics is None:
            raise Problem(f"actuator {number}: its dynamics cannot be exported")
        return {
            "name": model.actuator(number).name,
            "target": target,
            "gear": numbers(model.actuator_gear[number]),
            "dynamics": dynamics,
            "time_constant": float(model.actuator_dynprm[number, 0]),
            "gain": parameters("gain"),
            "bias": parameters("bias"),
            "control_range": limits("ctrl"),
            "force_range": limits("force"),
            "activation_range": limits("act"),
            "acts_early": bool(model.actuator_actearly[number]),
            "damping": float(model.actuator_damping[number]),
            "armature": float(model.actuator_armature[number]),
        }

    def joint(self, joint):
        model = self.model
        kind, positions, velocities = JOINTS[model.jnt_type[joint]]
        position, velocity = model.jnt_qposadr[joint], model.jnt_dofadr[joint]
        single = positions == 1
        for name in ("dof_damping", "dof_armature"):
            if len(set(getattr(model, name)[velocity : velocity + velocities])) != 1:
                raise Problem(f"joint {joint}: {name} differs between its velocities")
        content = {
            "name": model.joint(joint).name,
            "kind": kind,
            "axis": [float(value) + 0.0 for value in model.jnt_axis[joint]],
            "anchor": [float(value) + 0.0 for value in model.jnt_pos[joint]],
            "damping": float(model.dof_damping[velocity]),
            "stiffness": float(model.jnt_stiffness[joint]),
            "spring_reference": float(model.qpos_spring[position]) if single else 0.0,
            "reference": float(model.qpos0[position]) if single else 0.0,
            "armature": float(model.dof_armature[velocity]),
        }
        if model.jnt_actfrclimited[joint]:
            content["actuator_force_range"] = [float(v) for v in model.jnt_actfrcrange[joint]]
        return content

    def semi_axes(self, geom):
        """The ellipsoid that MuJoCo's fluid model uses for a shape."""
        size = self.model.geom_size[geom]
        shape = mujoco.mjtGeom(int(self.model.geom_type[geom]))
        if shape == mujoco.mjtGeom.mjGEOM_SPHERE:
            return [size[0]] * 3
        if shape == mujoco.mjtGeom.mjGEOM_CAPSULE:
            return [size[0], size[0], size[0] + size[1]]
        if shape == mujoco.mjtGeom.mjGEOM_CYLINDER:
            return [size[0], size[0], size[1]]
        if shape in (mujoco.mjtGeom.mjGEOM_ELLIPSOID, mujoco.mjtGeom.mjGEOM_BOX):
            return size
        raise Problem(f"geom {geom}: this shape has no ellipsoid here")

    def refuse_unknown(self):
        """Fails for anything that changes the motion but is not exported."""
        model = self.model
        world = model.geom_bodyid == 0
        for what, there in {
            "option flags": (model.opt.disableflags & ~int(mujoco.mjtDisableBit.mjDSBL_EULERDAMP))
            or model.opt.enableflags
            or model.opt.disableactuator,
            "nonlinear actuator damping": model.actuator_dampingpoly.any(),
            "delayed actuators": model.actuator_delay.any(),
            "equalities": model.neq,
            "tendons": model.ntendon,
            "flexible bodies": model.nflex,
            "mocap bodies": model.nmocap,
            "plugins": model.nplugin,
            "gravity compensation": model.body_gravcomp.any(),
            "joint limits": model.jnt_limited.any(),
            "friction loss": model.dof_frictionloss.any(),
            "nonlinear springs": model.jnt_stiffnesspoly.any() or model.jnt_springyield.any(),
            "nonlinear damping": model.dof_dampingpoly.any(),
            "fluid shapes on the world": (model.geom_fluid[world, 0] > 0).any(),
        }.items():
            if there:
                raise Problem(f"{self.folder / self.file}: {what} cannot be exported")


def compact(content):
    """JSON with lists of numbers on one line. The numbers keep all digits."""

    def text(value, indent):
        inner = indent + "  "
        if isinstance(value, dict) and value:
            lines = [f"{inner}{json.dumps(key)}: {text(item, inner)}" for key, item in value.items()]
            return "{\n" + ",\n".join(lines) + f"\n{indent}}}"
        if isinstance(value, list) and any(isinstance(item, dict) for item in value):
            lines = [inner + text(item, inner) for item in value]
            return "[\n" + ",\n".join(lines) + f"\n{indent}]"
        return json.dumps(value, allow_nan=False)

    return text(content, "")


def model_differences(old, new, path=""):
    """Describes how two exported models differ. The last digits may."""
    if isinstance(old, dict) and isinstance(new, dict) and old.keys() == new.keys():
        return [line for key in old for line in model_differences(old[key], new[key], f"{path}/{key}")]
    if isinstance(old, list) and isinstance(new, list) and len(old) == len(new):
        items = enumerate(zip(old, new))
        return [line for i, (a, b) in items for line in model_differences(a, b, f"{path}/{i}")]
    if isinstance(old, float) and isinstance(new, float):
        if math.isclose(old, new, rel_tol=1e-14, abs_tol=1e-15):
            return []
    elif old == new:
        return []
    return [f"model.json, {path}: stored {old}, now {new}"]
