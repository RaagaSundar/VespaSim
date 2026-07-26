"""VespaSim simulation core.

Brings up N PX4-flown drone agents in one Gazebo Harmonic world and exposes each agent's
state and command topics per interface/swarm_contract.md.

Layout:
    config.py  swarm.yaml loading, validation, formation geometry
    ports.py   per-instance PX4 port allocation (see the 14549 clamp notes)
    world.py   SDF world rendering from the Jinja template
    spawn.py   gz entity create/remove via the world's UserCommands services
"""

__all__ = ["config", "ports", "world", "spawn"]
