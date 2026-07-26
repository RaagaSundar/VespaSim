"""Runtime entity spawn/despawn via the world's UserCommands services.

The world SDF must load gz-sim-user-commands-system or none of these services exist.

WHY THE /blocking VARIANTS
--------------------------
UserCommands advertises every service twice (UserCommands.cc lines 738-799). The plain
name is asynchronous: it queues the command and returns data:true *unconditionally*,
before the spawn has been attempted. A `true` from /world/<w>/create therefore says
nothing about whether anything spawned. Only the /blocking variant waits for the real
result. Everything here uses /blocking; the server-side timeout is a hardcoded 5000 ms.

WHY WE SPAWN INSTEAD OF LETTING PX4 DO IT
-----------------------------------------
PX4's px4-rc.gzsim spawns with allow_renaming:false and sends the service output to
/dev/null (line 127), so a name collision fails silently and only shows up later as an
opaque gz_bridge error. Owning creation here makes naming, pose and failure explicit, and
PX4 attaches to the result via PX4_GZ_MODEL_NAME.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node

from .config import REPO_ROOT, AgentSpec, Pose

DEFAULT_TIMEOUT_MS = 8000


class SpawnError(RuntimeError):
    pass


def model_sdf_path(model: str) -> Path:
    p = REPO_ROOT / "models" / model / "model.sdf"
    if not p.is_file():
        raise SpawnError(f"model SDF not found: {p}")
    return p


def _quat_from_yaw(yaw: float):
    return (math.cos(yaw / 2.0), math.sin(yaw / 2.0))  # (w, z) for a yaw-only rotation


@dataclass
class SwarmSpawner:
    world: str
    model: str
    timeout_ms: int = DEFAULT_TIMEOUT_MS

    def __post_init__(self) -> None:
        self._node = Node()
        self._sdf_path = str(model_sdf_path(self.model))

    # ------------------------------------------------------------------ helpers

    def _factory_msg(self, spec: AgentSpec) -> EntityFactory:
        req = EntityFactory()
        # sdf_filename (not sdf) so gz resolves model:// includes such as x500_base
        # against GZ_SIM_RESOURCE_PATH the same way the world loader does.
        req.sdf_filename = self._sdf_path
        req.name = spec.model_name
        # Deliberately false: we want a hard failure on a duplicate name rather than gz
        # silently creating vespa_x500_3_0 and breaking the agent_id <-> model_name
        # invariant the contract depends on.
        req.allow_renaming = False
        p: Pose = spec.pose
        req.pose.position.x = p.x
        req.pose.position.y = p.y
        req.pose.position.z = p.z
        w, z = _quat_from_yaw(p.yaw)
        req.pose.orientation.w = w
        req.pose.orientation.z = z
        return req

    def _assert_ok(self, ok: bool, rep: Boolean, what: str) -> None:
        if not ok:
            raise SpawnError(
                f"{what}: service call failed or timed out after {self.timeout_ms} ms. "
                f"Is the gz server running with world '{self.world}' and does that world "
                f"load gz-sim-user-commands-system?"
            )
        if not rep.data:
            raise SpawnError(
                f"{what}: the server rejected the request. The usual cause is a duplicate "
                f"model name (allow_renaming is false), or an SDF that failed to parse."
            )

    # ------------------------------------------------------------------ public

    def spawn(self, specs: Sequence[AgentSpec]) -> None:
        """Spawn many agents atomically via /create_multiple/blocking.

        All entries are created in a single PreUpdate with no sim steps in between, so the
        swarm appears together rather than trickling in over several frames.
        """
        specs = list(specs)
        if not specs:
            return

        req = EntityFactory_V()
        for s in specs:
            req.data.append(self._factory_msg(s))

        service = f"/world/{self.world}/create_multiple/blocking"
        ok, rep = self._node.request(
            service, req, EntityFactory_V, Boolean, self.timeout_ms
        )
        names = ", ".join(s.model_name for s in specs)
        self._assert_ok(ok, rep, f"spawning [{names}]")

    def spawn_one(self, spec: AgentSpec) -> None:
        service = f"/world/{self.world}/create/blocking"
        ok, rep = self._node.request(
            service, self._factory_msg(spec), EntityFactory, Boolean, self.timeout_ms
        )
        self._assert_ok(ok, rep, f"spawning {spec.model_name}")

    def remove(self, model_name: str) -> None:
        """Remove a model. It must be a direct child of the world (UserCommands.cc:1147)."""
        req = Entity()
        req.name = model_name
        req.type = Entity.MODEL
        service = f"/world/{self.world}/remove/blocking"
        ok, rep = self._node.request(service, req, Entity, Boolean, self.timeout_ms)
        self._assert_ok(ok, rep, f"removing {model_name}")

    def live_models(self, prefix: str | None = None) -> List[str]:
        """Model names currently publishing odometry.

        Derived from advertised topics rather than the scene graph: a model only matters
        to the contract once its telemetry is actually flowing.
        """
        prefix = prefix if prefix is not None else self.model
        found = []
        for t in self._node.topic_list():
            # /model/<name>/odometry
            if t.startswith("/model/") and t.endswith("/odometry"):
                name = t[len("/model/"):-len("/odometry")]
                if "/" not in name and name.startswith(prefix):
                    found.append(name)
        return sorted(found)


def next_free_ids(existing: Iterable[str], model: str, how_many: int = 1) -> List[int]:
    """Allocate agent ids that were never used before.

    The contract states ids are never recycled, so a consumer that saw agent 2 die can
    never be confused by a different agent 2 appearing later.
    """
    used = set()
    for name in existing:
        if name.startswith(model + "_"):
            tail = name[len(model) + 1:]
            if tail.isdigit():
                used.add(int(tail))
    start = (max(used) + 1) if used else 0
    return list(range(start, start + how_many))
