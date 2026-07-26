"""Transport abstraction.

The contract (``interface/swarm_contract.md`` §1) deliberately does not mandate a transport.
Behaviour code never imports a transport implementation directly — it is handed a ``Transport``
and speaks only contract dataclasses. Swapping the in-process bus for ROS 2 must not require
touching anything under ``swarm_control/behaviors/``.

Topic patterns support a single-segment ``+`` wildcard, MQTT-style:
``/swarm/agent/+/state`` matches ``/swarm/agent/uav_00/state`` but not ``/swarm/agent/a/b/state``.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any, Awaitable, Callable

Handler = Callable[[str, dict[str, Any]], Awaitable[None] | None]
"""Called as ``handler(topic, payload_dict)``. May be sync or async."""


def topic_matches(pattern: str, topic: str) -> bool:
    """MQTT-style single-segment wildcard match."""
    if pattern == topic:
        return True
    p_parts = pattern.split("/")
    t_parts = topic.split("/")
    if len(p_parts) != len(t_parts):
        return False
    return all(p == "+" or p == t for p, t in zip(p_parts, t_parts))


class Transport(ABC):
    """Named-topic pub/sub carrying JSON-shaped dicts."""

    @abstractmethod
    async def start(self) -> None:
        """Bring the transport up. Idempotent."""

    @abstractmethod
    async def stop(self) -> None:
        """Tear the transport down. Idempotent."""

    @abstractmethod
    async def publish(self, topic: str, payload: dict[str, Any]) -> None:
        """Publish one message. Must not raise if nobody is subscribed."""

    @abstractmethod
    def subscribe(self, pattern: str, handler: Handler) -> None:
        """Register ``handler`` for topics matching ``pattern``.

        Handlers that raise must not kill the transport; implementations log and continue,
        because one malformed message from the sim core should not take down the swarm layer.
        """

    async def __aenter__(self) -> "Transport":
        await self.start()
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self.stop()
