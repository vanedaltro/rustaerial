"""The models and tasks that come with the package."""

from __future__ import annotations

import difflib
from pathlib import Path

_FOLDER = Path(__file__).parent / "examples"


def example(name: str) -> Path:
    """The path of a file that comes with the package, such as `quadrotor.xml`."""
    path = _FOLDER / name
    if not path.is_file():
        names = sorted(
            file.relative_to(_FOLDER).as_posix() for file in _FOLDER.rglob("*") if file.is_file()
        )
        raise FileNotFoundError(f"there is no example '{name}'{suggestion(name, names)}")
    return path


def tasks() -> list[str]:
    """The names of the tasks that come with the package, such as `hover`."""
    return sorted(path.stem for path in _FOLDER.glob("*.toml"))


def suggestion(name: str, names: list[str]) -> str:
    """The end of a message about an unknown name."""
    nearest = difflib.get_close_matches(name, names, 1)
    return f"; did you mean '{nearest[0]}'?" if nearest else f"; there are {', '.join(names)}"
