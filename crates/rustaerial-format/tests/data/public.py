"""Loads public models with our reader, and compares them:

- the models of MuJoCo Menagerie with what MuJoCo compiles from them,
- URDF robots with the total mass and the number of joints in their files.

    python public.py --fetch <folder>
    python public.py <folder>

The folder gets a checkout of each repository in SOURCES at the commit there: only
the folders with the models, about 400 MB. It must be outside of this repository,
because none of their files belong here. They are only read, never run. Comparing
needs the MuJoCo version of conformance/references/requirements.txt, and cargo.
"""

import json
import subprocess
import sys
import xml.etree.ElementTree
from pathlib import Path, PurePosixPath

import mujoco
import numpy as np

REPOSITORY = Path(__file__).resolve().parents[4]

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(REPOSITORY / "conformance/references"))
from common import Problem, check_versions

# By the name on GitHub: the commit and the models.
SOURCES = {
    "google-deepmind/mujoco_menagerie": (
        "0b8773ab17a2472e819ac366cd9f73d4df352435",
        """
        agility_cassie/scene.xml aloha/scene.xml anybotics_anymal_c/anymal_c.xml
        bitcraze_crazyflie_2/scene.xml google_barkour_v0/scene_barkour.xml
        google_barkour_vb/barkour_vb.xml kinova_gen3/gen3.xml kuka_iiwa_14/iiwa14.xml
        leap_hand/scene_left.xml low_cost_robot_arm/scene.xml robotiq_2f85/2f85.xml
        robotiq_2f85_v4/scene.xml shadow_hand/scene_right.xml skydio_x2/scene.xml
        trossen_vx300s/vx300s.xml trs_so_arm100/scene.xml ufactory_lite6/lite6.xml
        ufactory_xarm7/scene.xml umi_gripper/umi_gripper.xml unitree_a1/scene.xml
        unitree_go2/scene_mjx.xml unitree_h1/scene.xml wonik_allegro/left_hand.xml
        """,
    ),
    "utiasDSL/gym-pybullet-drones": (
        "cb844bf22426e1ccbc3011a14c61f87e4887978f",
        "gym_pybullet_drones/assets/cf2x.urdf gym_pybullet_drones/assets/racer.urdf",
    ),
    "bulletphysics/bullet3": (
        "d3afe76132fc76b0f9b2359cbaef47a3766e7fbb",
        "data/kuka_iiwa/model.urdf data/r2d2.urdf",
    ),
}

# That of the specification. Relative to the length of each vector, and absolute
# for places and attitudes below one. Both programs do some dozen operations with
# 1e-16 each, but the axes of meshes with nearly equal moments amplify them.
TOLERANCE = 1e-9

# What is compared: the numbers that belong together, and whether both signs of
# them mean the same.
ARRAYS = {
    "body_parentid": (1, False),
    "body_mass": (1, False),
    "body_pos": (3, False),
    "body_quat": (4, True),
    "body_ipos": (3, False),
    "jnt_type": (1, False),
    "jnt_bodyid": (1, False),
    "jnt_pos": (3, False),
    "jnt_axis": (3, False),
    "geom_type": (1, False),
    "geom_bodyid": (1, False),
    "geom_pos": (3, False),
    "geom_quat": (4, True),
    "site_bodyid": (1, False),
    "site_pos": (3, False),
    "site_quat": (4, True),
    "mesh_pos": (3, False),
    "mesh_quat": (4, True),
    "qpos0": (1, False),
}
# These have no absolute part, because they can be tiny.
MASSES = ("body_mass", "tensors")


def tensors(attitudes, moments):
    """The whole tensors, because the principal axes can come in any order."""
    found = []
    for attitude, principal in zip(np.reshape(attitudes, (-1, 4)), np.reshape(moments, (-1, 3))):
        axes = np.zeros(9)
        mujoco.mju_quat2Mat(axes, attitude)
        axes = axes.reshape(3, 3)
        found.append(axes @ np.diag(principal) @ axes.T)
    return np.reshape(found, (-1, 9))


def difference(name, theirs, ours, size, has_two_signs):
    """The largest relative difference, infinite if the counts differ."""
    theirs, ours = (np.reshape(np.asarray(v, float), (-1, size)) for v in (theirs, ours))
    if theirs.shape != ours.shape:
        return np.inf
    if has_two_signs:
        ours = ours * np.where((ours * theirs).sum(axis=1, keepdims=True) < 0, -1, 1)
    length = np.linalg.norm(theirs, axis=1)
    length = np.where(length == 0, 1, length) if name in MASSES else np.maximum(length, 1)
    return float((np.linalg.norm(ours - theirs, axis=1) / length).max(initial=0))


def compare_with_mujoco(path, ours):
    model = mujoco.MjModel.from_xml_path(str(path))
    # Free and ball joints have no axis.
    axes = np.reshape(np.array(ours["jnt_axis"], float), (-1, 3))
    if len(axes) == model.njnt:
        axes[model.jnt_type < 2] = model.jnt_axis[model.jnt_type < 2]
    ours["jnt_axis"] = axes
    found = {
        name: difference(name, getattr(model, name), ours[name], *how)
        for name, how in ARRAYS.items()
    }
    theirs = tensors(model.body_iquat, model.body_inertia)
    own = tensors(ours["body_iquat"], ours["body_inertia"])
    found["tensors"] = difference("tensors", theirs, own, 9, False)
    worst = max(found, key=found.get)
    text = f"{model.nbody} bodies, {model.njnt} joints, worst {found[worst]:.1e} in {worst}"
    # Not `<`, because a difference can be nan.
    return all(value <= TOLERANCE for value in found.values()), text


def compare_with_file(path, ours):
    """Reads only the numbers that need no knowledge of what URDF means."""
    robot = xml.etree.ElementTree.parse(path).getroot()
    mass = sum(float(mass.get("value")) for mass in robot.findall("link/inertial/mass"))
    joints = [joint for joint in robot.findall("joint") if joint.get("type") != "fixed"]
    found, count = sum(ours["body_mass"]), len(ours["jnt_type"])
    text = f"{found:.6g} kg and {count} joints, the file has {mass:.6g} kg and {len(joints)}"
    # Only the order of the sum differs.
    return abs(found - mass) <= 1e-12 * mass and count == len(joints), text


def fetch(folder):
    for name, (commit, models) in SOURCES.items():
        checkout = folder / name.partition("/")[2]
        folders = sorted({str(PurePosixPath(model).parent) for model in models.split()})
        checkout.mkdir(parents=True)
        for command in (
            ["init", "--quiet"],
            ["remote", "add", "origin", f"https://github.com/{name}"],
            ["sparse-checkout", "set", *folders],
            ["fetch", "--quiet", "--depth=1", "--filter=blob:none", "origin", commit],
            ["checkout", "--quiet", "--detach", commit],
        ):
            subprocess.run(["git", "-C", str(checkout), *command], check=True)


def model_paths(folder):
    paths = []
    for name, (commit, models) in SOURCES.items():
        checkout = folder / name.partition("/")[2]
        try:
            head = (checkout / ".git/HEAD").read_text(encoding="utf-8").strip()
        except OSError as error:
            raise Problem(f"there is no checkout: {error}") from error
        if head != commit:
            raise Problem(f"{checkout} is at '{head}', not at the commit {commit}")
        paths += [checkout / model for model in models.split()]
    return paths


def main():
    match sys.argv[1:]:
        case ["--fetch", folder]:
            fetch(Path(folder).resolve())
            return
        case [folder] if not folder.startswith("-"):
            pass
        case _:
            sys.exit(f"usage: python {sys.argv[0]} [--fetch] <folder>")
    try:
        check_versions()
        paths = model_paths(Path(folder).resolve())
    except Problem as problem:
        sys.exit(f"error: {problem}")
    command = ["cargo", "run", "-q", "--locked", "-p", "rustaerial-format", "--example", "compiled"]
    output = subprocess.run(
        [*command, "--", *map(str, paths)],
        cwd=REPOSITORY,
        stdout=subprocess.PIPE,
        encoding="utf-8",
        check=True,
    ).stdout
    is_good = True
    for path, line in zip(paths, output.splitlines(), strict=True):
        ours = json.loads(line)
        if "error" in ours:
            is_same, text = False, ours["error"]
        elif path.suffix == ".urdf":
            is_same, text = compare_with_file(path, ours)
        else:
            is_same, text = compare_with_mujoco(path, ours)
        is_good &= is_same
        print(f"{'same' if is_same else 'DIFFERENT':9} {path.parent.name}/{path.name}: {text}")
    if not is_good:
        sys.exit(1)


if __name__ == "__main__":
    main()
