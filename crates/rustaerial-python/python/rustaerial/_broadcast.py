"""Lets the terminal app watch a training."""

from __future__ import annotations

import weakref
from pathlib import Path
from types import TracebackType

from rustaerial import _engine
from rustaerial._batch import Batch


class Broadcast:
    """Lets other programs of the same user watch a training while it runs.

    ```python
    broadcast = rustaerial.Broadcast("hover, seed 1")
    broadcast.show(batch)
    ```

    `rustaerial tui --training` then shows it in another terminal on this machine. It opens a
    local socket, which only this user can open, and no network port. It only reads: results
    are the same to the last bit, and the training waits for nobody who watches. It ends with
    `close`, at the end of a `with` block, or with the program.
    """

    def __init__(self, title: str = "", *, folder: str | Path | None = None) -> None:
        """`title` is what people read in the list of trainings.

        `folder` is another place for the socket, in which the app looks only if the variable
        `RUSTAERIAL_TRAININGS` names it too. The folder must belong to this user alone.
        """
        self._engine = _engine.Broadcast(title, folder)
        # Also when Python ends, so that watchers know that the training did not crash.
        self._end = weakref.finalize(self, self._engine.close)

    @property
    def path(self) -> Path:
        """The socket."""
        return Path(self._engine.path())

    def show(self, batch: Batch) -> None:
        """Shows these environments from now on, instead of others. What was counted before
        stays, so a training can go on with another task."""
        batch._engine.show_on(self._engine)

    def close(self) -> None:
        """Tells the watchers that the training is over, and removes the socket."""
        self._end()

    def __enter__(self) -> Broadcast:
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        trace: TracebackType | None,
    ) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"Broadcast({str(self.path)!r})"
