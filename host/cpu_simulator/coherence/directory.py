from dataclasses import dataclass, field
from typing import Dict, Set, Optional


@dataclass
class DirectoryEntry:
    owner: Optional[int] = None
    sharers: Set[int] = field(default_factory=set)
    dirty: bool = False


class Directory:
    """
    Central directory for cache coherence tracking.

    In real systems:
    - this is distributed or hierarchical
    - later you can map this to SDR nodes
    """

    def __init__(self):
        self.table: Dict[int, DirectoryEntry] = {}

    def get(self, address: int) -> DirectoryEntry:
        if address not in self.table:
            self.table[address] = DirectoryEntry()
        return self.table[address]

    def read_request(self, core_id: int, address: int) -> Set[int]:
        entry = self.get(address)
        entry.sharers.add(core_id)
        return entry.sharers

    def write_request(self, core_id: int, address: int) -> Set[int]:
        entry = self.get(address)

        # invalidate all other sharers
        invalidated = set(entry.sharers)
        invalidated.discard(core_id)

        entry.sharers = {core_id}
        entry.owner = core_id
        entry.dirty = True

        return invalidated

    def invalidate(self, address: int, core_id: int):
        entry = self.get(address)
        entry.sharers.discard(core_id)

    def __repr__(self):
        return str(self.table)