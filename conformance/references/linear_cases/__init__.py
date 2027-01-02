"""Cases for linear_with_jsbsim.py. Each file here has a list CASES, and is found by itself."""

from dataclasses import dataclass, field


@dataclass(frozen=True)
class Case:
    """A steady glide around which both programs compute a linear model.

    `controls` are names of JSBSim with a start and limits. Our trim finds their values, and they
    are the inputs of the linear models.
    """

    name: str
    aircraft: str
    # Metres in a second, and metres above sea level.
    speed: float
    controls: dict
    height: float = 1000.0
    # Values of the aircraft that are set before.
    given: dict = field(default_factory=dict)
    # Whether the aircraft is one that JSBSim publishes, and not one of ours.
    is_published: bool = False
