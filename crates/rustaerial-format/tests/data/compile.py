"""Makes what the tests compare with, or checks it:

- the compiled.json of each folder in tests/models: the values that MuJoCo
  compiles from the models there. Files that others include are in folders inside
  these, and are not compiled themselves.
- a .json for each .txt in tests/mistakes: what MuJoCo says about each example
  there, or null if it accepts it. See tests/format/mistakes.rs for the format.

    python compile.py --write [name ...]
    python compile.py --check [name ...]

With names, only these folders and files, without .txt. It needs the MuJoCo
version of conformance/references/requirements.txt. Run it from another folder:
MuJoCo may write a log file into the current one.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

TESTS = Path(__file__).resolve().parents[1]

# What has names, its type and its count.
KINDS = {
    "body": (mujoco.mjtObj.mjOBJ_BODY, "nbody"),
    "joint": (mujoco.mjtObj.mjOBJ_JOINT, "njnt"),
    "geom": (mujoco.mjtObj.mjOBJ_GEOM, "ngeom"),
    "site": (mujoco.mjtObj.mjOBJ_SITE, "nsite"),
    "camera": (mujoco.mjtObj.mjOBJ_CAMERA, "ncam"),
    "light": (mujoco.mjtObj.mjOBJ_LIGHT, "nlight"),
    "mesh": (mujoco.mjtObj.mjOBJ_MESH, "nmesh"),
    "material": (mujoco.mjtObj.mjOBJ_MATERIAL, "nmat"),
    "texture": (mujoco.mjtObj.mjOBJ_TEXTURE, "ntex"),
    "tendon": (mujoco.mjtObj.mjOBJ_TENDON, "ntendon"),
    "equality": (mujoco.mjtObj.mjOBJ_EQUALITY, "neq"),
    "actuator": (mujoco.mjtObj.mjOBJ_ACTUATOR, "nactuator"),
    "sensor": (mujoco.mjtObj.mjOBJ_SENSOR, "nsensor"),
    "key": (mujoco.mjtObj.mjOBJ_KEY, "nkey"),
}

ARRAYS = """
    qpos0 qpos_spring dof_damping dof_armature dof_frictionloss
    body_parentid body_pos body_quat body_mass body_ipos body_iquat body_inertia body_mocapid
    jnt_type jnt_bodyid jnt_pos jnt_axis jnt_stiffness jnt_limited jnt_range
    jnt_actfrclimited jnt_actfrcrange
    geom_type geom_bodyid geom_pos geom_quat geom_size geom_rgba geom_group geom_matid
    geom_dataid geom_contype geom_conaffinity geom_fluid geom_castshadow
    site_bodyid site_pos site_quat site_type site_size
    cam_bodyid cam_pos cam_quat cam_fovy cam_mode cam_targetbodyid
    cam_projection cam_distortion cam_resolution cam_intrinsic cam_sensorsize
    light_bodyid light_pos light_dir light_type light_mode light_targetbodyid
    light_active light_castshadow light_diffuse light_specular light_ambient light_attenuation
    light_cutoff light_exponent light_intensity light_range light_softness light_bulbradius
    light_texid
    mesh_vertnum mesh_facenum mesh_pos mesh_quat mesh_vert mesh_face
    mesh_texcoordnum mesh_texcoord mesh_facetexcoord
    mat_rgba mat_emission mat_specular mat_shininess mat_metallic mat_roughness mat_texid
    mat_reflectance mat_texrepeat mat_texuniform
    tex_type tex_width tex_height tex_nchannel tex_colorspace tex_data
    actuator_trntype actuator_trnid actuator_gear actuator_dyntype actuator_dynprm
    actuator_gaintype actuator_gainprm actuator_biastype actuator_biasprm
    actuator_ctrllimited actuator_ctrlrange actuator_forcelimited actuator_forcerange
    actuator_actlimited actuator_actrange actuator_actadr actuator_actnum actuator_actearly
    actuator_damping actuator_armature
    sensor_dim sensor_adr sensor_cutoff sensor_interval sensor_delay
    key_time key_qpos key_qvel key_act key_ctrl
""".split()

# Only for models that have ties or such actuators.
TIES = """
    eq_type eq_objtype eq_obj1id eq_obj2id eq_active0 eq_solref eq_solimp eq_data
    tendon_type tendon_num tendon_limited tendon_range tendon_margin
    tendon_solref_lim tendon_solimp_lim tendon_solref_fri tendon_solimp_fri
    tendon_stiffness tendon_damping tendon_frictionloss tendon_lengthspring tendon_armature
    tendon_actfrclimited tendon_actfrcrange tendon_length0 tendon_width tendon_rgba tendon_matid
    wrap_type wrap_objid wrap_prm
""".split()
SERVOS = "actuator_ctrlnum actuator_ctrlspec".split()

OPTIONS = """
    timestep gravity wind magnetic density viscosity integrator disableflags disableactuator
""".split()


# After how many steps the readings of all sensors are stored.
READINGS = [1, 40]


def readings(model):
    """What the sensors show in flight, beginning with the first keyframe."""
    data = mujoco.MjData(model)
    if model.nkey:
        mujoco.mj_resetDataKeyframe(model, data, 0)
    values = {}
    for step in range(1, READINGS[-1] + 1):
        mujoco.mj_step(model, data)
        if step in READINGS:
            values[f"readings_{step}"] = data.sensordata.tolist()
    return values


def compiled(model):
    """The values of one model."""
    values = {"name": model.names[: model.names.index(b"\0")].decode()}
    for kind, (object_type, count) in KINDS.items():
        names = [mujoco.mj_id2name(model, object_type, i) for i in range(getattr(model, count))]
        if names:
            values[f"{kind}_names"] = [name or "" for name in names]
    for name in OPTIONS:
        values[f"opt_{name}"] = np.asarray(getattr(model.opt, name)).tolist()
    for name in ["active", "ambient", "diffuse", "specular"]:
        array = np.asarray(getattr(model.vis.headlight, name))
        values[f"headlight_{name}"] = array.astype(float).tolist()
    for name in ARRAYS:
        array = np.asarray(getattr(model, name))
        if array.size:
            values[name] = array.astype(float if array.dtype.kind == "f" else int).tolist()
    has_servos = (np.asarray(model.actuator_gaintype) > 2).any()
    for name in TIES + (SERVOS if has_servos else []):
        array = np.asarray(getattr(model, name))
        if array.size:
            values[name] = array.astype(float if array.dtype.kind == "f" else int).tolist()
    if model.nactuator:
        # Some have a gear for each of three outputs, but it is the same.
        values["actuator_gear"] = model.actuator_gear[model.actuator_outadr].tolist()
    if model.nsensor:
        values |= readings(model)
    return values


def models_text(folder):
    """One array in each line, so that a change is easy to see."""
    models = []
    for path in sorted(p for p in folder.iterdir() if p.suffix in (".xml", ".urdf")):
        values = compiled(mujoco.MjModel.from_xml_path(str(path)))
        lines = [f"  {json.dumps(k)}: {json.dumps(v)}" for k, v in values.items()]
        models.append(f"{json.dumps(path.name)}: {{\n" + ",\n".join(lines) + "\n}")
    return "{\n" + ",\n".join(models) + "\n}\n"


def examples(path):
    """The title and the files of each example."""
    found = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("# "):
            files = {"main.xml": []}
            found.append((line[2:], files))
            lines = files["main.xml"]
        elif line.startswith("@ "):
            lines = files[line[2:]] = []
        elif not line.startswith("> "):
            lines.append(line)
    return [(t, {n: "\n".join(lines) for n, lines in files.items()}) for t, files in found]


def error_of(files):
    """What MuJoCo says about a model, None if nothing."""
    others = {name: text.encode() for name, text in files.items() if name != "main.xml"}
    # Otherwise it reads meshes at the same time, and names any of the wrong ones.
    main = files["main.xml"]
    if main.startswith("<mujoco>"):
        main = main.replace("<mujoco>", '<mujoco><compiler usethread="false"/>', 1)
    try:
        mujoco.MjModel.from_xml_string(main, others)
    except ValueError as error:
        return " ".join(str(error).split())
    return None


def mistakes_text(path):
    errors = {title: error_of(files) for title, files in examples(path)}
    return json.dumps(errors, indent=1) + "\n"


def main():
    names = sys.argv[2:]
    del sys.argv[2:]
    # A folder and a file can have the same name. Then both are made.
    outputs = [
        (folder.name, folder / "compiled.json", lambda folder=folder: models_text(folder))
        for folder in sorted((TESTS / "models").iterdir())
    ] + [
        (path.stem, path.with_suffix(".json"), lambda path=path: mistakes_text(path))
        for path in sorted((TESTS / "mistakes").glob("*.txt"))
    ]
    unknown = set(names) - {name for name, _, _ in outputs}
    if unknown:
        sys.exit(f"there is no {', '.join(sorted(unknown))}")
    # All of them, so that one difference does not hide the next.
    problems = []
    for name, path, make in outputs:
        if not names or name in names:
            try:
                store(path, make)
            except SystemExit as problem:
                problems.append(str(problem))
    if problems:
        sys.exit("\n".join(problems))


if __name__ == "__main__":
    main()
