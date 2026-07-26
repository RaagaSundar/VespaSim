"""Behaviour interface.

A behaviour maps ``AgentView -> desired velocity`` in the world frame. It does not build
commands, does not touch the transport, and cannot reach global state — its only input is the
view, which by construction contains only what the agent could have received.

Behaviours are also *stateless with respect to comms*. They do not implement fallbacks; they
express what the agent would like to do given what it believes. The fallback ladder lives in
``degradation.py`` and wraps the behaviour's output. Keeping those separate is what stops
"formation flying" and "what to do when jammed" from tangling into one unreadable function.
"""

from __future__ import annotations

from abc import ABC, abstractmethod

from ..contract import Vec3
from ..view import AgentView


class Behavior(ABC):
    name: str = "behavior"

    @abstractmethod
    def desired_velocity(self, view: AgentView) -> Vec3:
        """Return the desired world-frame velocity in m/s.

        Must be a pure function of ``view``. Returning a zero vector means "no opinion", which
        the controller treats as hover.
        """

    def reset(self) -> None:
        """Clear any internal state. Called on runtime behaviour switch."""


def altitude_hold(view: AgentView, gain: float = 0.8, limit: float = 3.0) -> float:
    """Vertical velocity that holds the pre-briefed cruise altitude.

    Altitude is pre-briefed, so this keeps working with no comms at all — which is why the
    fallback rungs can safely reuse it.
    """
    err = view.briefing.cruise_altitude_m - view.position.z
    return max(-limit, min(limit, err * gain))
