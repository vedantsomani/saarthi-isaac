"""Simulated mesh network for the Saarthi desktop simulator.

``link`` and ``mesh`` are pure Python and deterministic. ``vajra_adapter`` runs
the external VAJRA implementation when its source tree is available and reports
BLOCKED otherwise. Importing this package never imports VAJRA.
"""

from .link import CLASSES, LinkConfig, LinkCounters, LinkEmulator
from .mesh import Network, NoRouteError, Topology

__all__ = [
    "CLASSES",
    "LinkConfig",
    "LinkCounters",
    "LinkEmulator",
    "Network",
    "NoRouteError",
    "Topology",
]
