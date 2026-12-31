"""Writes quadcopter.step, a small drone as an assembly, as CAD programs export it.

It needs nothing but Python: `python3 examples/cad/make_quadcopter.py`. All sizes are in mm
and chosen so that volumes follow from short formulas. With `--volumes` it prints them in
mm3 instead of writing the file, and with `--check` it compares the file with a new one.

x points forward, y to the left and z up. The frame is an X with motors at (+-80, +-80).
"""

import math
import pathlib
import re
import sys

FRAME_HEIGHT = 4.0
MOTOR_AT = 80.0
# Radius and height: the bell of the motor, and the shaft on it.
MOTOR = [(14.0, 16.0), (2.5, 14.0)]
PROPELLER_RADIUS = 63.5
PROPELLER_HEIGHT = 2.0
BATTERY = (75.0, 36.0, 30.0)

PATH = pathlib.Path(__file__).with_name("quadcopter.step")


def frame_outline():
    """An X: four arms of 24 mm and a square of 64 mm in the middle, turned by 45 degrees."""
    side = [(127.0, -12.0), (127.0, 12.0), (32.0, 12.0), (32.0, 32.0), (12.0, 32.0)]
    corners = []
    for quarter in range(4):
        c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][quarter]
        corners += [(c * u - s * v, s * u + c * v) for u, v in side]
    half = math.sqrt(0.5)
    return [((u - v) * half, (u + v) * half) for u, v in corners]


def frame_holes():
    """The holes for the screws and shafts of the motors, and for the electronics."""
    holes = [((x, y), 1.6) for x in (-15.25, 15.25) for y in (-15.25, 15.25)]
    for x in (-MOTOR_AT, MOTOR_AT):
        for y in (-MOTOR_AT, MOTOR_AT):
            holes.append(((x, y), 3.0))
            holes += [((x + a, y + b), 1.6) for a, b in ((8, 0), (0, 8), (-8, 0), (0, -8))]
    return holes


def propeller_outline(turn):
    """Two blades, each with its broad side behind. `turn` is 1 against the clock."""
    tip = [(PROPELLER_RADIUS * math.cos(a), PROPELLER_RADIUS * math.sin(a)) for a in (-0.08, 0.04)]
    blade = [(8.0, -8.0), (25.0, -9.0), tip[0], tip[1], (25.0, 4.0), (8.0, 8.0)]
    corners = blade + [(-x, -y) for x, y in blade]
    return corners if turn > 0 else [(x, -y) for x, y in reversed(corners)]


def area(outline):
    """The area inside a line of corners that goes against the clock."""
    pairs = zip(outline, outline[1:] + outline[:1])
    return 0.5 * sum(a[0] * b[1] - a[1] * b[0] for a, b in pairs)


def spread(outline):
    """The integral of x2 + y2 over the area inside such a line."""
    pairs = zip(outline, outline[1:] + outline[:1])
    return sum(
        (a[0] * b[1] - a[1] * b[0]) * sum(a[k] ** 2 + a[k] * b[k] + b[k] ** 2 for k in (0, 1))
        for a, b in pairs
    ) / 12


def volumes():
    round_area = lambda holes: sum(math.pi * r * r for _, r in holes)
    return {
        "frame": (area(frame_outline()) - round_area(frame_holes())) * FRAME_HEIGHT,
        "motor": sum(math.pi * r * r * h for r, h in MOTOR),
        "propeller": (area(propeller_outline(1)) - math.pi * 2.6**2) * PROPELLER_HEIGHT,
        "battery": math.prod(BATTERY),
        # In mm5: the inertia about its axis at a density of one.
        "propeller, spread": (spread(propeller_outline(1)) - math.pi / 2 * 2.6**4)
        * PROPELLER_HEIGHT,
    }


class Step:
    """The records of a file. Each method adds some and returns the number of the last."""

    def __init__(self):
        self.lines = []
        self.styles = []
        self.add("APPLICATION_CONTEXT('automotive design')")
        self.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))")
        self.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))")
        self.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())")
        self.add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#2,'distance','')")
        self.context = self.add(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#5))"
            "GLOBAL_UNIT_ASSIGNED_CONTEXT((#2,#3,#4))REPRESENTATION_CONTEXT('',''))"
        )
        self.product_context = self.add("PRODUCT_CONTEXT('',#1,'mechanical')")
        self.definition_context = self.add(
            "PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design')"
        )

    def add(self, record):
        self.lines.append(f"#{len(self.lines) + 1}={record};")
        return len(self.lines)

    def vector(self, kind, values):
        # Adding zero makes -0 the same as 0, and nine digits are the same everywhere.
        numbers = ",".join(repr(round(float(v), 9) + 0.0) for v in values)
        return self.add(f"{kind}('',({numbers}))")

    def axes(self, at, z=(0, 0, 1), x=(1, 0, 0)):
        at = self.vector("CARTESIAN_POINT", at)
        z, x = self.vector("DIRECTION", z), self.vector("DIRECTION", x)
        return self.add(f"AXIS2_PLACEMENT_3D('',#{at},#{z},#{x})")

    def corner(self, at):
        return at, self.add(f"VERTEX_POINT('',#{self.vector('CARTESIAN_POINT', at)})")

    def line(self, a, b):
        (start, first), (end, last) = a, b
        way = [q - p for p, q in zip(start, end)]
        length = math.hypot(*way)
        along = self.vector("DIRECTION", [v / length for v in way])
        point = self.vector("CARTESIAN_POINT", start)
        along = self.add(f"VECTOR('',#{along},1.)")
        line = self.add(f"LINE('',#{point},#{along})")
        return self.add(f"EDGE_CURVE('',#{first},#{last},#{line},.T.)")

    def circle(self, x, y, z, radius):
        """A round edge against the clock, with its only corner."""
        corner = self.corner((x + radius, y, z))
        circle = self.add(f"CIRCLE('',#{self.axes((x, y, z))},{radius!r})")
        return self.add(f"EDGE_CURVE('',#{corner[1]},#{corner[1]},#{circle},.T.)"), corner

    def face(self, surface, loops, same=True):
        """A face within loops of edges, each with whether it goes along its edge."""
        flag = lambda value: ".T." if value else ".F."
        bounds = []
        for place, loop in enumerate(loops):
            edges = [self.add(f"ORIENTED_EDGE('',*,*,#{edge},{flag(along)})") for edge, along in loop]
            edges = ",".join(f"#{edge}" for edge in edges)
            loop = self.add(f"EDGE_LOOP('',({edges}))")
            kind = "FACE_BOUND" if place else "FACE_OUTER_BOUND"
            bounds.append(self.add(f"{kind}('',#{loop},.T.)"))
        bounds = ",".join(f"#{bound}" for bound in bounds)
        return self.add(f"ADVANCED_FACE('',({bounds}),#{surface},{flag(same)})")

    def flat(self, z, loops, up):
        direction = (0, 0, 1 if up else -1)
        plane = self.add(f"PLANE('',#{self.axes((0, 0, z), direction)})")
        return self.face(plane, loops)

    def wall(self, x, y, radius, low, high, outside):
        """The side of a pin or hole between two round edges."""
        (below, a), (above, b) = low, high
        seam = self.line(a, b)
        surface = self.add(f"CYLINDRICAL_SURFACE('',#{self.axes((x, y, a[0][2]))},{radius!r})")
        loop = [(below, outside), (seam, True), (above, not outside), (seam, False)]
        return self.face(surface, [loop], outside)

    def solid(self, name, faces, color):
        faces = ",".join(f"#{face}" for face in faces)
        shell = self.add(f"CLOSED_SHELL('',({faces}))")
        solid = self.add(f"MANIFOLD_SOLID_BREP('{name}',#{shell})")
        red, green, blue = color
        color = self.add(f"COLOUR_RGB('',{red},{green},{blue})")
        style = self.add(f"FILL_AREA_STYLE_COLOUR('',#{color})")
        style = self.add(f"FILL_AREA_STYLE('',(#{style}))")
        style = self.add(f"SURFACE_STYLE_FILL_AREA(#{style})")
        style = self.add(f"SURFACE_SIDE_STYLE('',(#{style}))")
        style = self.add(f"SURFACE_STYLE_USAGE(.BOTH.,#{style})")
        style = self.add(f"PRESENTATION_STYLE_ASSIGNMENT((#{style}))")
        self.styles.append(self.add(f"STYLED_ITEM('',(#{style}),#{solid})"))
        return solid

    def prism(self, name, outline, holes, height, color):
        """An outline that is pulled up, with round holes."""
        rims, rounds = [], []
        for z in (0.0, height):
            corners = [self.corner((x, y, z)) for x, y in outline]
            rims.append((corners, [self.line(a, b) for a, b in zip(corners, corners[1:] + corners[:1])]))
            rounds.append([self.circle(x, y, z, radius) for (x, y), radius in holes])
        faces = []
        for up in (False, True):
            edges = rims[up][1]
            outer = [(edge, up) for edge in (edges if up else reversed(edges))]
            faces.append(self.flat(height * up, [outer] + [[(edge, not up)] for edge, _ in rounds[up]], up))
        posts = [self.line(a, b) for a, b in zip(rims[0][0], rims[1][0])]
        for k, (a, b) in enumerate(zip(outline, outline[1:] + outline[:1])):
            way = (b[0] - a[0], b[1] - a[1])
            length = math.hypot(*way)
            normal = (way[1] / length, -way[0] / length, 0)
            along = (way[0] / length, way[1] / length, 0)
            plane = self.add(f"PLANE('',#{self.axes((*a, 0), normal, along)})")
            loop = [(rims[0][1][k], True), (posts[(k + 1) % len(posts)], True), (rims[1][1][k], False), (posts[k], False)]
            faces.append(self.face(plane, [loop]))
        for ((x, y), radius), low, high in zip(holes, *rounds):
            faces.append(self.wall(x, y, radius, low, high, False))
        return self.solid(name, faces, color)

    def stack(self, name, steps, color):
        """Cylinders on each other, each thinner than the one below."""
        z, faces, inner = 0.0, [], None
        for number, (radius, height) in enumerate(steps):
            low, high = self.circle(0, 0, z, radius), self.circle(0, 0, z + height, radius)
            if number == 0:
                faces.append(self.flat(z, [[(low[0], False)]], False))
            else:
                faces.append(self.flat(z, [[(inner, True)], [(low[0], False)]], True))
            faces.append(self.wall(0, 0, radius, low, high, True))
            z, inner = z + height, high[0]
        faces.append(self.flat(z, [[(inner, True)]], True))
        return self.solid(name, faces, color)

    def product(self, name, solids=()):
        """A part or an assembly: its definition, its shape, and the axes of that."""
        product = self.add(f"PRODUCT('{name}','{name}','',(#{self.product_context}))")
        formation = self.add(f"PRODUCT_DEFINITION_FORMATION('','',#{product})")
        definition = self.add(f"PRODUCT_DEFINITION('design','',#{formation},#{self.definition_context})")
        about = self.add(f"PRODUCT_DEFINITION_SHAPE('','',#{definition})")
        axes = self.axes((0, 0, 0))
        items = ",".join(f"#{item}" for item in (axes, *solids))
        kind = "ADVANCED_BREP_SHAPE_REPRESENTATION" if solids else "SHAPE_REPRESENTATION"
        shape = self.add(f"{kind}('{name}',({items}),#{self.context})")
        self.add(f"SHAPE_DEFINITION_REPRESENTATION(#{about},#{shape})")
        return definition, shape, axes

    def place(self, whole, part, name, at, turned=0.0):
        """Puts a part into an assembly, turned about z by an angle in degrees."""
        angle = math.radians(turned)
        axes = self.axes(at, x=(math.cos(angle), math.sin(angle), 0))
        change = self.add(f"ITEM_DEFINED_TRANSFORMATION('','',#{part[2]},#{axes})")
        relation = self.add(
            f"(REPRESENTATION_RELATIONSHIP('','',#{part[1]},#{whole[1]})"
            f"REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{change})"
            "SHAPE_REPRESENTATION_RELATIONSHIP())"
        )
        use = self.add(f"NEXT_ASSEMBLY_USAGE_OCCURRENCE('{name}','{name}','',#{whole[0]},#{part[0]},$)")
        about = self.add(f"PRODUCT_DEFINITION_SHAPE('','',#{use})")
        self.add(f"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relation},#{about})")

    def text(self):
        styles = ",".join(f"#{style}" for style in self.styles)
        self.add(f"MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({styles}),#{self.context})")
        records = "\n".join(self.lines)
        return f"""ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('example of rustaerial, made by make_quadcopter.py'),'2;1');
FILE_NAME('quadcopter.step','2026-12-31T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));
ENDSEC;
DATA;
{records}
ENDSEC;
END-ISO-10303-21;
"""


def quadcopter():
    step = Step()
    frame = step.product(
        "frame", [step.prism("frame", frame_outline(), frame_holes(), FRAME_HEIGHT, (0.15, 0.15, 0.17))]
    )
    motor = step.product("motor", [step.stack("motor", MOTOR, (0.7, 0.2, 0.15))])
    hole = [((0.0, 0.0), 2.6)]
    propellers = [
        step.product(name, [step.prism(name, propeller_outline(turn), hole, PROPELLER_HEIGHT, (0.9, 0.6, 0.1))])
        for name, turn in (("propeller ccw", 1), ("propeller cw", -1))
    ]
    length, width, height = BATTERY
    box = [(-length / 2, -width / 2), (length / 2, -width / 2), (length / 2, width / 2), (-length / 2, width / 2)]
    battery = step.product("battery", [step.prism("battery", box, [], height, (0.2, 0.35, 0.7))])

    whole = step.product("quadcopter")
    step.place(whole, frame, "frame", (0, 0, 0))
    step.place(whole, battery, "battery", (0, 0, FRAME_HEIGHT))
    corners = [("front left", 1, 1), ("rear left", -1, 1), ("rear right", -1, -1), ("front right", 1, -1)]
    for number, (name, x, y) in enumerate(corners):
        at = (x * MOTOR_AT, y * MOTOR_AT)
        step.place(whole, motor, f"motor {name}", (*at, FRAME_HEIGHT))
        # Those across from each other turn the same way, as in examples/quadrotor.xml.
        turn = propellers[1 - number % 2]
        height = FRAME_HEIGHT + MOTOR[0][1] + 4.0
        step.place(whole, turn, f"propeller {name}", (*at, height), 20.0 + 35.0 * number)
    return step.text()


def is_same(old, new):
    """Whether two files are the same but for the last digits, which the sines and cosines of
    computers differ in."""
    number = re.compile(r"-?\d+\.\d*(?:E-?\d+)?")
    numbers = zip(number.findall(old), number.findall(new))
    return number.sub("0.", old) == number.sub("0.", new) and all(
        abs(float(a) - float(b)) < 1e-9 for a, b in numbers
    )


if __name__ == "__main__":
    if "--volumes" in sys.argv[1:]:
        for name, volume in volumes().items():
            print(name, volume)
    elif "--check" in sys.argv[1:]:
        if not is_same(PATH.read_text(encoding="ascii"), quadcopter()):
            sys.exit(f"{PATH.name} is not what this script writes")
    else:
        PATH.write_text(quadcopter(), encoding="ascii", newline="\n")
