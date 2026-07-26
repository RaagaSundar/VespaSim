"""Decentralised flocking: separation, alignment, cohesion, plus goal seeking.

Each term is computed only over neighbours this agent currently *believes* in. There is no
global centroid and no leader — which is why flocking degrades differently from formation:
a jammed agent keeps flying its pre-briefed goal, it just stops being part of a flock. The
swarm visibly loosens and spreads rather than breaking in a specific place.

The one asymmetry worth calling out is deliberate:

    separation trusts stale beliefs *longer* than cohesion and alignment do.

Being wrong about where a neighbour is matters far more for not hitting it than for grouping
with it. The naive implementation drops a neighbour from every term at the same TTL, which
means the instant an agent is jammed it loses collision avoidance at exactly the moment its
neighbours are least predictable. The belief store therefore exposes two confidences and this
module uses the right one for each term.
"""

from __future__ import annotations

from ..contract import Vec3
from ..view import AgentView
from .base import Behavior, altitude_hold


class FlockingBehavior(Behavior):
    name = "flocking"

    def __init__(
        self,
        *,
        separation_gain: float = 2.4,
        alignment_gain: float = 1.0,
        cohesion_gain: float = 0.6,
        goal_gain: float = 1.1,
        separation_radius_m: float = 18.0,
        max_speed_mps: float = 14.0,
        min_speed_mps: float = 1.5,
    ) -> None:
        self.separation_gain = separation_gain
        self.alignment_gain = alignment_gain
        self.cohesion_gain = cohesion_gain
        self.goal_gain = goal_gain
        self.separation_radius_m = separation_radius_m
        self.max_speed_mps = max_speed_mps
        self.min_speed_mps = min_speed_mps

    def desired_velocity(self, view: AgentView) -> Vec3:
        sep = self._separation(view)
        ali = self._alignment(view)
        coh = self._cohesion(view)
        goal = self._goal(view)

        cmd = (
            sep * self.separation_gain
            + ali * self.alignment_gain
            + coh * self.cohesion_gain
            + goal * self.goal_gain
        ).with_z(0.0)

        # Keep moving. A flock that stalls to zero looks broken and stops covering ground.
        if cmd.norm_xy() < self.min_speed_mps:
            heading = view.velocity.with_z(0.0)
            if heading.norm_xy() > 1e-3:
                cmd = cmd + heading.normalized() * self.min_speed_mps

        return cmd.clamped(self.max_speed_mps).with_z(altitude_hold(view))

    def _separation(self, view: AgentView) -> Vec3:
        """Repulsion from believed neighbours. Uses the slow-decaying confidence on purpose."""
        acc = Vec3()
        for nbr in view.neighbors:
            w = nbr.confidence_separation
            if w <= 0.0:
                continue
            # Widen the stand-off by how unsure we are of where this neighbour actually is.
            # A ghost we last heard four seconds ago earns a wider berth than one we can see.
            radius = self.separation_radius_m + nbr.uncertainty_m
            delta = (view.position - nbr.position).with_z(0.0)
            d = delta.norm_xy()
            if d >= radius or d < 1e-6:
                continue
            # Scale by how far inside the radius we are; 1.0 at contact, 0.0 at the edge.
            strength = (radius - d) / radius
            acc = acc + delta.normalized() * (strength * w)
        return acc

    def _alignment(self, view: AgentView) -> Vec3:
        acc, total = Vec3(), 0.0
        for nbr in view.neighbors:
            w = nbr.confidence_social
            if w <= 0.0:
                continue
            acc = acc + nbr.velocity.with_z(0.0) * w
            total += w
        if total < 1e-6:
            return Vec3()
        # Steer toward the believed average heading, not to it absolutely.
        return (acc / total - view.velocity.with_z(0.0)) * 0.5

    def _cohesion(self, view: AgentView) -> Vec3:
        acc, total = Vec3(), 0.0
        for nbr in view.neighbors:
            w = nbr.confidence_social
            if w <= 0.0:
                continue
            acc = acc + nbr.position.with_z(0.0) * w
            total += w
        if total < 1e-6:
            return Vec3()
        centroid = acc / total
        return (centroid - view.position).with_z(0.0).clamped(self.max_speed_mps) * 0.35

    def _goal(self, view: AgentView) -> Vec3:
        """Goal seeking. Pre-briefed, so it survives total comms loss."""
        if view.goal is None:
            return Vec3()
        to_goal = (view.goal - view.position).with_z(0.0)
        d = to_goal.norm_xy()
        if d < 1e-6:
            return Vec3()
        # Ease off inside 20 m so agents settle on the waypoint instead of orbiting it.
        speed = min(self.max_speed_mps, d * 0.5 + 1.0)
        return to_goal.normalized() * speed
