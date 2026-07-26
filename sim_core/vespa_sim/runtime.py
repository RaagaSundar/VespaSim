"""Adapter layer over the simulation engine's Python bindings.

Every engine symbol the project uses is imported here and re-exported. No other module in
this codebase imports from the engine package directly -- they all do:

    from .runtime import Node, Odometry, StringMsg

WHY THIS LAYER EXISTS
---------------------
The engine's Python package names carry its version in the module path (the message and
transport packages are versioned independently and both bump on a major release). Importing
them directly from twenty call sites means a runtime upgrade is a twenty-file change and the
engine's identity is smeared across the whole project. Funnelling them through one module
makes the upgrade a one-file edit and keeps the rest of the codebase written against
VespaSim's own vocabulary.

If the engine is not installed, importing this module raises a single clear error naming the
missing dependency, rather than an ImportError from whichever file happened to load first.

This is the ONLY module permitted to import from the engine package. sim_core/scripts/
check_no_engine_imports.py enforces that.
"""

from __future__ import annotations

_MISSING = (
    "VespaSim's simulation engine Python bindings are not importable.\n"
    "They ship with the engine's OS package and are not installable from PyPI -- a pip\n"
    "install will not fix this. Confirm the runtime package for this project's pinned\n"
    "release is installed and that you are running the system interpreter it registered\n"
    "against (a fresh virtualenv will not see it unless created with --system-site-packages)."
)

try:
    from gz.transport13 import Node

    from gz.msgs10.battery_state_pb2 import BatteryState
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.stringmsg_pb2 import StringMsg
except ImportError as exc:  # pragma: no cover - environment-dependent
    raise ImportError(f"{_MISSING}\n\noriginal error: {exc}") from exc

__all__ = [
    "Node",
    "BatteryState",
    "Boolean",
    "Entity",
    "EntityFactory",
    "EntityFactory_V",
    "Odometry",
    "StringMsg",
]
