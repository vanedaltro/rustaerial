"""The cases of air_with_jsbsim.py, one file for each topic. Each has a list CASES."""

from dataclasses import dataclass, field

FOOT = 0.3048


@dataclass
class Case:
    """A flight of our test aircraft `brick` in both programs."""

    name: str
    # What is set in JSBSim after its start, and here.
    theirs: dict = field(default_factory=dict)
    ours: dict = field(default_factory=dict)
    # Where and how fast it starts: names below `ic/` of JSBSim.
    start: dict = field(default_factory=dict)
    # The names that are compared, each with the largest relative difference.
    read: dict = field(default_factory=dict)
    # Seconds for which it flies, and how many samples on the way are compared. Zero seconds
    # compare the moment of the start.
    seconds: float = 0.0
    samples: int = 1
    gravity: float = 9.80665
    # Elements in the <wind> of our model, if it needs some.
    wind: str = ""
    # Names of JSBSim that are set in both programs when everything else has its value.
    then: dict = field(default_factory=dict)
