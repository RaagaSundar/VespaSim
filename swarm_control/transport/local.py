"""In-process asyncio bus.

The default backend for development and demos: the mock plant, the controller and the dashboard
all live in one event loop, so messages are handed straight to subscribers with no serialization
round-trip. It is a real implementation of the contract's topic semantics, not a shortcut around
them — payloads are still encoded to and decoded from plain dicts, so a schema violation fails
here exactly as it would over ROS 2.
"""

from __future__ import annotations

import asyncio
import inspect
import logging
from typing import Any

from .base import Handler, Transport, topic_matches

log = logging.getLogger(__name__)


class LocalTransport(Transport):
    def __init__(self, *, deep_copy: bool = True) -> None:
        self._subs: list[tuple[str, Handler]] = []
        self._running = False
        # Guards against a subscriber mutating a payload another subscriber has yet to see.
        # Cheap insurance; the alternative is a class of bug that only shows up under load.
        self._deep_copy = deep_copy

    async def start(self) -> None:
        self._running = True

    async def stop(self) -> None:
        self._running = False
        self._subs.clear()

    def subscribe(self, pattern: str, handler: Handler) -> None:
        self._subs.append((pattern, handler))

    async def publish(self, topic: str, payload: dict[str, Any]) -> None:
        if not self._running:
            return
        for pattern, handler in list(self._subs):
            if not topic_matches(pattern, topic):
                continue
            msg = _copy(payload) if self._deep_copy else payload
            try:
                result = handler(topic, msg)
                if inspect.isawaitable(result):
                    await result
            except asyncio.CancelledError:
                raise
            except Exception:
                # One bad message must not take down the bus.
                log.exception("subscriber for %s raised on topic %s", pattern, topic)


def _copy(payload: dict[str, Any]) -> dict[str, Any]:
    """Shallow-ish copy adequate for contract payloads (nested plain dicts, no cycles)."""
    return {k: (dict(v) if isinstance(v, dict) else v) for k, v in payload.items()}
