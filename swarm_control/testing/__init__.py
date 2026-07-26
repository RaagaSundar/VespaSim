"""Disposable test scaffolding for the swarm layer.

Everything here is deleted once ``feature/sim-core`` lands. Nothing in production code paths
may import from this package.
"""

from .mock_plant import MockPlant, PlantParams

__all__ = ["MockPlant", "PlantParams"]
