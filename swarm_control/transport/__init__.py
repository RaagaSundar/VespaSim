"""Pluggable transports for the swarm contract."""

from .base import Handler, Transport, topic_matches
from .local import LocalTransport

__all__ = ["Handler", "Transport", "topic_matches", "LocalTransport", "make_transport"]


def make_transport(kind: str = "local", **kwargs: object) -> Transport:
    """Factory so the runner and mission files can name a transport by string.

    ``ros2`` is not implemented yet — ROS 2 is not installed in this environment and the
    sim-core track has not yet declared its transport (contract §7). The stub exists so the
    seam is visible and the error is explicit rather than an import failure deep in a run.
    """
    if kind == "local":
        return LocalTransport(**kwargs)  # type: ignore[arg-type]
    if kind == "ros2":
        from .ros2 import Ros2Transport

        return Ros2Transport(**kwargs)  # type: ignore[arg-type]
    raise ValueError(f"unknown transport {kind!r}; expected 'local' or 'ros2'")
