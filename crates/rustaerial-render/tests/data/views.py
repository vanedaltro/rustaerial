"""Makes the pictures in "mujoco", or checks them: what MuJoCo's own renderer sees.

    python views.py --write
    python views.py --check

For each camera of the models in "scenes" there is a picture of which shape is where, and one
of distances. Shapes that let light through are left out: MuJoCo counts them, and we do not.
"textures" has a picture of its colours too, which do not depend on light there.

It needs the MuJoCo version of conformance/references/requirements.txt, and OpenGL. Without a
display, set MUJOCO_GL to "egl" or "osmesa" on Linux; macOS and Windows need nothing.
"""

import struct
import sys
import zlib
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import Problem, check_versions

FOLDER = Path(__file__).resolve().parent
SIZE = (160, 120)
COLOR_SIZE = (320, 240)
# Cards may see something else at the edges of shapes.
EDGES = 0.02
HIDDEN = 5
# Metres. Farther away the depth buffer of MuJoCo is too coarse to compare: on macOS, where it
# lacks ARB_clip_control, a floor 40 m away is wrong by 29 mm in the median, and below 20 m by
# less than 1 mm. The exact distances of a floor are in "places.rs" of the tests.
FARTHEST = 20
FAR_AWAY = 65535
# The kinds of numbers in a PNG file: greys and red, green and blue.
GREY, COLORS = 0, 2


def encode(pixels):
    """A PNG file without any tricks, so that no other package is needed."""
    height, width = pixels.shape[:2]
    kind = COLORS if pixels.ndim == 3 else GREY
    numbers = pixels.astype(pixels.dtype.newbyteorder(">"))
    rows = b"".join(b"\0" + row.tobytes() for row in numbers)

    def chunk(name, data):
        return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))

    header = struct.pack(">IIBBBBB", width, height, 8 * pixels.itemsize, kind, 0, 0, 0)
    data = chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 9)) + chunk(b"IEND", b"")
    return b"\x89PNG\r\n\x1a\n" + data


def decode(content, like):
    """The pixels of a file from encode(), with the same shape as others."""
    start = content.index(b"IDAT")
    size = struct.unpack(">I", content[start - 4 : start])[0]
    rows = zlib.decompress(content[start + 4 : start + 4 + size])
    rows = np.frombuffer(rows, np.uint8).reshape(like.shape[0], -1)[:, 1:]
    return np.frombuffer(rows.tobytes(), like.dtype.newbyteorder(">")).reshape(like.shape)


def pictures():
    """All pictures by name, each with the difference that a pixel may have."""
    for path in sorted((FOLDER / "scenes").glob("*.xml")):
        model = mujoco.MjModel.from_xml_path(str(path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        cameras = [model.camera(number).name for number in range(model.ncam)]
        if path.stem == "textures":
            with mujoco.Renderer(model, COLOR_SIZE[1], COLOR_SIZE[0]) as renderer:
                for camera in cameras:
                    renderer.update_scene(data, camera)
                    yield f"{path.stem}-{camera}-colors", renderer.render().copy(), 8
        # A shape without a colour of its own has that of its material.
        for shape in range(model.ngeom):
            material = model.geom_matid[shape]
            is_usual = np.allclose(model.geom_rgba[shape], [0.5, 0.5, 0.5, 1])
            colors = model.mat_rgba[material] if material >= 0 and is_usual else model.geom_rgba[shape]
            if colors[3] < 1:
                model.geom_group[shape] = HIDDEN
        with mujoco.Renderer(model, SIZE[1], SIZE[0]) as renderer:
            for camera in cameras:
                renderer.enable_segmentation_rendering()
                renderer.update_scene(data, camera)
                # 0 is nothing, and other numbers are those of the shape and one more.
                numbers = renderer.render()[:, :, 0] + 1
                yield f"{path.stem}-{camera}-shapes", numbers.astype(np.uint8), 0
                renderer.disable_segmentation_rendering()
                renderer.enable_depth_rendering()
                renderer.update_scene(data, camera)
                # Millimetres. The last number is all that is far away.
                distances = renderer.render()
                distances = np.where(distances < FARTHEST, np.rint(distances * 1000), FAR_AWAY)
                yield f"{path.stem}-{camera}-distances", distances.astype(np.uint16), 2
                renderer.disable_depth_rendering()


def main():
    if sys.argv[1:] not in (["--write"], ["--check"]):
        sys.exit(f"usage: python {sys.argv[0]} --write | --check")
    try:
        check_versions()
    except Problem as problem:
        sys.exit(f"error: {problem}")
    problems = []
    for name, pixels, tolerance in pictures():
        path = FOLDER / "mujoco" / f"{name}.png"
        if sys.argv[1] == "--write":
            path.parent.mkdir(exist_ok=True)
            path.write_bytes(encode(pixels))
            continue
        stored = decode(path.read_bytes(), pixels)
        share = np.mean(np.abs(stored.astype(int) - pixels.astype(int)) > tolerance)
        if share > EDGES:
            problems.append(f"{100 * share:.1f} % of {path.name} differ")
    if problems:
        sys.exit("\n".join(problems))
    if sys.argv[1] == "--check":
        print("the pictures of MuJoCo are up to date")


if __name__ == "__main__":
    main()
