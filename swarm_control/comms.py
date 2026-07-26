"""Radio link model: who can hear whom, right now.

Under contract assumption A5 the sim core models no comms at all, so the entire link topology
is computed here from ground-truth positions and the mission's denied zones. Computing the graph
from truth is correct — that *is* the physics of radio. The discipline that makes denial real is
downstream: the graph is used to decide what each agent gets told, and behaviours only ever see
the filtered result (``view.py``).

Three decisions worth stating, because the obvious implementations of each are wrong:

**Links are symmetric.** A link exists only if the distance is within *both* endpoints' effective
range. The tempting one-sided version ("agent A is jammed so A loses its links") lets a healthy
agent outside the zone keep hearing a jammed agent inside it, which is not how a range collapse
works — if the jammed radio cannot close the link, nobody closes it.

**Jamming caps link range uniformly, whether you are in the zone or shooting through it.**
Rather than special-casing transit as a binary cut, a zone crossed by the link path imposes its
``effective_range_m`` as a cap exactly as it would for an endpoint inside it. That keeps the two
cases coherent and keeps symmetry automatic.

**The worst jammer wins.** Overlapping zones take the minimum effective range, not the last or
the average.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .contract import Vec3
from .mission import CommsSpec, DeniedZone

LEADER_NODE = "__leader__"
"""The virtual leader participates in the graph as a real node.

The formation reference is a broadcast, and a broadcast has an origin: the lead ship's position.
So when the leader itself flies into a jammer, its beacon range collapses too and the *whole*
formation loses its anchor at once — which is both realistic and the most visible failure in the
demo. Modelling the leader as an abstract always-available reference would quietly delete the
most interesting behaviour in the system.
"""


@dataclass(frozen=True, slots=True)
class NodeRadio:
    """One node's radio situation, derived from where it is standing."""

    effective_range_m: float
    zone_id: str | None

    @property
    def denied(self) -> bool:
        return self.zone_id is not None


@dataclass(slots=True)
class LinkGraph:
    """Undirected link topology for one tick."""

    neighbors: dict[str, set[str]] = field(default_factory=dict)
    radios: dict[str, NodeRadio] = field(default_factory=dict)

    def peers(self, node: str) -> set[str]:
        return self.neighbors.get(node, set())

    def hears_leader(self, node: str) -> bool:
        return LEADER_NODE in self.neighbors.get(node, set())

    def agent_peers(self, node: str) -> set[str]:
        """Peers excluding the virtual leader."""
        return {n for n in self.neighbors.get(node, set()) if n != LEADER_NODE}

    def radio(self, node: str) -> NodeRadio:
        return self.radios.get(node, NodeRadio(0.0, None))

    def link_count(self) -> int:
        return sum(len(v) for v in self.neighbors.values()) // 2


class CommsModel:
    def __init__(self, spec: CommsSpec, zones: tuple[DeniedZone, ...] = ()) -> None:
        self.spec = spec
        self.zones = zones

    # --- range ------------------------------------------------------------------------

    def radio_at(self, p: Vec3) -> NodeRadio:
        """Effective transmit/receive range for a node standing at ``p``."""
        best = self.spec.nominal_range_m
        zone_id: str | None = None
        for z in self.zones:
            if z.contains(p) and z.effective_range_m < best:
                best = z.effective_range_m
                zone_id = z.id
        return NodeRadio(effective_range_m=best, zone_id=zone_id)

    def link_range(self, a: Vec3, b: Vec3) -> float:
        """The maximum distance at which this particular link could close.

        Starts at nominal and is capped by every zone that touches the link — either by
        containing an endpoint or, if ``blocks_transit``, by lying across the path.
        """
        limit = self.spec.nominal_range_m
        for z in self.zones:
            touches = z.contains(a) or z.contains(b)
            if not touches and z.blocks_transit and _segment_hits_zone(z, a, b):
                touches = True
            if touches:
                limit = min(limit, z.effective_range_m)
        return limit

    def link_up(self, a: Vec3, b: Vec3) -> bool:
        return (a - b).norm() <= self.link_range(a, b)

    # --- graph ------------------------------------------------------------------------

    def build_graph(
        self, positions: dict[str, Vec3], leader_position: Vec3 | None = None
    ) -> LinkGraph:
        """Compute the full undirected link graph for one tick.

        ``positions`` is ground truth from the sim core. ``leader_position`` adds the virtual
        leader as a node when the mission enables the leader broadcast.
        """
        nodes = dict(positions)
        if leader_position is not None and self.spec.leader_broadcast:
            nodes[LEADER_NODE] = leader_position

        graph = LinkGraph(
            neighbors={n: set() for n in nodes},
            radios={n: self.radio_at(p) for n, p in nodes.items()},
        )
        names = list(nodes)
        for i, a in enumerate(names):
            for b in names[i + 1 :]:
                if a == LEADER_NODE and b == LEADER_NODE:
                    continue
                if self.link_up(nodes[a], nodes[b]):
                    graph.neighbors[a].add(b)
                    graph.neighbors[b].add(a)
        return graph

    def zone_containing(self, p: Vec3) -> DeniedZone | None:
        worst: DeniedZone | None = None
        for z in self.zones:
            if z.contains(p) and (worst is None or z.effective_range_m < worst.effective_range_m):
                worst = z
        return worst


# --- geometry ---------------------------------------------------------------------------


def _segment_hits_zone(zone: DeniedZone, a: Vec3, b: Vec3) -> bool:
    """Does the straight-line path a->b pass through the zone? Evaluated in the XY plane."""
    if zone.shape == "circle":
        return _segment_point_distance_xy(a, b, zone.center) <= zone.radius_m
    return _segment_hits_aabb(a, b, zone.bounds)


def _segment_point_distance_xy(a: Vec3, b: Vec3, c: tuple[float, float]) -> float:
    """Distance from point ``c`` to segment ``a``-``b``, in XY."""
    abx, aby = b.x - a.x, b.y - a.y
    len_sq = abx * abx + aby * aby
    if len_sq < 1e-12:
        return math.hypot(c[0] - a.x, c[1] - a.y)
    t = ((c[0] - a.x) * abx + (c[1] - a.y) * aby) / len_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(c[0] - (a.x + abx * t), c[1] - (a.y + aby * t))


def _segment_hits_aabb(a: Vec3, b: Vec3, bounds: tuple[float, float, float, float]) -> bool:
    """Liang-Barsky slab clip: does segment a->b intersect the axis-aligned box?"""
    min_x, min_y, max_x, max_y = bounds
    dx, dy = b.x - a.x, b.y - a.y
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, a.x - min_x), (dx, max_x - a.x), (-dy, a.y - min_y), (dy, max_y - a.y)):
        if abs(p) < 1e-12:
            # Parallel to this slab: reject only if it starts outside it.
            if q < 0:
                return False
            continue
        r = q / p
        if p < 0:
            if r > t1:
                return False
            t0 = max(t0, r)
        else:
            if r < t0:
                return False
            t1 = min(t1, r)
    return t0 <= t1
