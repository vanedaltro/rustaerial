"""Cases for trim_with_jsbsim.py. Each file here has a list CASES, and is found by itself."""

from dataclasses import dataclass, field


@dataclass(frozen=True)
class Free:
    """A number that both programs look for: where they begin, and its limits."""

    start: float
    lower: float
    upper: float


@dataclass(frozen=True)
class Case:
    """A steady flight that both programs look for.

    `flight` has numbers in SI units, under the names of
    crates/rustaerial-analysis/examples/trim.rs, and `controls` names of JSBSim. `vanish` are the
    accelerations of JSBSim that have to be zero, as many as there are free numbers.
    """

    name: str
    aircraft: str
    flight: dict
    controls: dict
    vanish: tuple
    # Metres above sea level.
    height: float = 500.0
    # Values of the aircraft that are set before.
    given: dict = field(default_factory=dict)
    # Whether only the plane of symmetry matters.
    longitudinal: bool = False
    # Whether the aircraft is one that JSBSim publishes, and not one of ours.
    is_published: bool = False
    # Whether it has an electric engine. See INERTIA.
    has_engine: bool = False
    # What is changed in its files for both programs: a file, a pattern, and what comes instead.
    edits: tuple = ()


@dataclass(frozen=True)
class Mode:
    """A flight that JSBSim's own trim looks for.

    `flight` is the one at the start, in SI units: speed, climb angle and bank, but with an angle of
    attack and a sideslip of zero. `mode` is the question for
    crates/rustaerial-analysis/examples/trim.rs.
    """

    name: str
    aircraft: str
    # The number that it has in JSBSim.
    number: int
    mode: object
    flight: dict
    # The numbers that both programs move, by their names in JSBSim, and the range of each there.
    moved: dict
    height: float = 500.0
    load_factor: float | None = None
    # The largest difference as a share of the range, where the specification asks for 1 percent.
    # JSBSim leaves 1e-3 ft/s^2 at most, which a few 1e-6 rad of the angle of attack make.
    allowed: float = 1e-4
    given: dict = field(default_factory=dict)
    is_published: bool = False
    has_engine: bool = False
    edits: tuple = ()


# JSBSim lets a propeller turn up to its steady speed with steps of half a second. A light one, as
# electric engines have, takes less than that, and then its speed swings more and more until it is
# zero, with a thrust of nonsense. With a hundred times the inertia, the speed and the thrust at the
# end are the same, and JSBSim finds them. The expression matches what has to be replaced.
INERTIA = r'<ixx unit="KG\*M2">[^<]*</ixx>'


def slow(inertia):
    """The moment of inertia of a propeller, in kg m^2, for an edit."""
    return f'<ixx unit="KG*M2"> {100 * inertia!r} </ixx>'


LONGITUDINAL = (
    "accelerations/udot-ft_sec2",
    "accelerations/wdot-ft_sec2",
    "accelerations/qdot-rad_sec2",
)
ALL = (
    *LONGITUDINAL,
    "accelerations/vdot-ft_sec2",
    "accelerations/pdot-rad_sec2",
    "accelerations/rdot-rad_sec2",
)
