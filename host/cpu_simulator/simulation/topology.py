from __future__ import annotations

import math
from enum import Enum
from typing import List


class TopologyType(Enum):
    FULLY_CONNECTED = "fully_connected"  # wired, direct link between every pair
    BUS             = "bus"              # wired shared bus, one hop, contention not modeled
    RING            = "ring"             # wired ring, hops = shortest path around ring
    MESH            = "mesh"             # wired 2-D grid, hops = Manhattan distance
    WIRELESS        = "wireless"         # wireless broadcast, one hop but higher latency


# Cycles per hop for each link type.
_WIRED_CYCLES_PER_HOP    = 2
_WIRELESS_CYCLES_PER_HOP = 10


class Topology:
    """
    Defines logical communication structure and per-link latency.

    Latency is measured in abstract cycles (not wall-clock time).
    In an event-based simulator the value is attached to messages
    so upper layers can model queuing or stall counts if desired.
    """

    def __init__(self, num_cores: int,
                 topology_type: TopologyType = TopologyType.FULLY_CONNECTED):
        self.num_cores    = num_cores
        self.topology_type = topology_type

        if topology_type == TopologyType.MESH:
            side = int(math.isqrt(num_cores))
            if side * side != num_cores:
                raise ValueError(
                    f"MESH requires a perfect-square core count "
                    f"(got {num_cores}). Try {side*side} or {(side+1)*(side+1)}."
                )
            self._mesh_side = side

    # ------------------------------------------------------------------
    # Reachability
    # ------------------------------------------------------------------

    def neighbors(self, core_id: int) -> List[int]:
        """Return cores that core_id can directly send a message to."""
        t = self.topology_type
        n = self.num_cores

        if t in (TopologyType.FULLY_CONNECTED,
                 TopologyType.BUS,
                 TopologyType.WIRELESS):
            return [i for i in range(n) if i != core_id]

        if t == TopologyType.RING:
            return [
                (core_id - 1) % n,
                (core_id + 1) % n,
            ]

        if t == TopologyType.MESH:
            s  = self._mesh_side
            r, c = divmod(core_id, s)
            result = []
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nr, nc = r + dr, c + dc
                if 0 <= nr < s and 0 <= nc < s:
                    result.append(nr * s + nc)
            return result

        return []

    def all_cores(self) -> List[int]:
        return list(range(self.num_cores))

    # ------------------------------------------------------------------
    # Latency model
    # ------------------------------------------------------------------

    def hop_count(self, src: int, dst: int) -> int:
        """Minimum number of hops between src and dst."""
        if src == dst:
            return 0

        t = self.topology_type
        n = self.num_cores

        if t in (TopologyType.FULLY_CONNECTED,
                 TopologyType.BUS,
                 TopologyType.WIRELESS):
            return 1

        if t == TopologyType.RING:
            diff = abs(src - dst)
            return min(diff, n - diff)

        if t == TopologyType.MESH:
            s        = self._mesh_side
            r1, c1   = divmod(src, s)
            r2, c2   = divmod(dst, s)
            return abs(r1 - r2) + abs(c1 - c2)

        return 1

    def link_latency(self, src: int, dst: int) -> int:
        """Latency in cycles for a single message from src to dst."""
        hops = self.hop_count(src, dst)
        if self.topology_type == TopologyType.WIRELESS:
            return hops * _WIRELESS_CYCLES_PER_HOP
        return hops * _WIRED_CYCLES_PER_HOP

    def is_wireless(self) -> bool:
        return self.topology_type == TopologyType.WIRELESS

    def describe(self) -> str:
        label = self.topology_type.value
        if self.topology_type == TopologyType.MESH:
            s = self._mesh_side
            label += f" ({s}×{s})"
        link = "wireless" if self.is_wireless() else "wired"
        return f"{label} [{link}]"
