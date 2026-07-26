"""ROS 2 transport backend — NOT YET IMPLEMENTED.

Intentionally a stub. Two things are missing and neither is ours to decide alone:

1. ROS 2 is not installed in this environment (no ``/opt/ros``, ``rclpy`` unavailable).
2. The sim-core track has not declared its transport or message mapping — contract §7's
   implementation register is still ``TBD``, and open question O4 (VELOCITY vs POSITION) is
   unresolved.

When both land, implementing this class is the *only* change required on the swarm-layer side.
Nothing under ``swarm_control/behaviors/``, ``comms.py``, ``belief.py`` or ``degradation.py``
imports a transport implementation — they receive a ``Transport`` and speak contract dataclasses.

Implementation notes for whoever picks this up:

- Map each schema in contract §4 to a ``.msg`` with field names and units unchanged.
- ``stamp_ns`` must carry the **sim** clock, not wall clock (assumption A1). Subscribe to
  ``/clock`` and run the node with ``use_sim_time:=true``.
- State subscriptions want ``SensorDataQoS`` (best-effort, small depth): a dropped pose is
  better than a late one, and the belief store already handles gaps.
- Command publishers want reliable QoS with depth 1 — the newest setpoint always wins.
- Bridge ``rclpy``'s executor thread to this module's asyncio loop with
  ``asyncio.run_coroutine_threadsafe``; do not block the event loop in a spin callback.
"""

from __future__ import annotations

from typing import Any

from .base import Handler, Transport


class Ros2Transport(Transport):
    def __init__(self, **_: object) -> None:
        raise NotImplementedError(
            "ROS 2 transport is not implemented yet. ROS 2 is not installed in this "
            "environment and the sim-core track has not declared its transport "
            "(see interface/swarm_contract.md §7 and open question O4). "
            "Use transport='local' until integration."
        )

    async def start(self) -> None: ...
    async def stop(self) -> None: ...
    async def publish(self, topic: str, payload: dict[str, Any]) -> None: ...
    def subscribe(self, pattern: str, handler: Handler) -> None: ...
