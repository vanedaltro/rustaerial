"""Makes the mesh files of tests/models/meshes/files that are not text, or checks
them: a wedge without any symmetry. The .obj files there are written by hand.

    python meshes.py --write
    python meshes.py --check
"""

import struct
import sys
from pathlib import Path

FOLDER = Path(__file__).resolve().parents[1] / "models/meshes/files"

VERTICES = [(0, 0, 0), (0.3, 0, 0), (0, 0.2, 0), (0, 0, 0.5), (0.3, 0, 0.1), (0, 0.2, 0.1)]
FACES = [
    (0, 2, 1), (3, 4, 5), (0, 1, 4), (0, 4, 3), (0, 3, 5), (0, 5, 2), (1, 2, 5), (1, 5, 4),
]


def stl():
    data = b"\0" * 80 + struct.pack("<I", len(FACES))
    for face in FACES:
        data += struct.pack("<3f", 0, 0, 0)
        for corner in face:
            data += struct.pack("<3f", *VERTICES[corner])
        data += b"\0\0"
    return data


def msh():
    data = struct.pack("<4i", len(VERTICES), 0, 0, len(FACES))
    for vertex in VERTICES:
        data += struct.pack("<3f", *vertex)
    for face in FACES:
        data += struct.pack("<3i", *face)
    return data


def main():
    if sys.argv[1:] not in (["--write"], ["--check"]):
        sys.exit(__doc__)
    for name, data in [("wedge.STL", stl()), ("wedge.msh", msh())]:
        path = FOLDER / name
        if sys.argv[1] == "--write":
            path.write_bytes(data)
        elif path.read_bytes() != data:
            sys.exit(f"{path} is not what this script makes")


if __name__ == "__main__":
    main()
