import time
from dataclasses import dataclass
from typing import Dict, List, Optional


@dataclass
class LatencyRecord:
    core_id: int
    address: int
    start_time: float
    end_time: Optional[float] = None

    def complete(self):
        self.end_time = time.perf_counter()

    def latency(self) -> Optional[float]:
        if self.end_time is None:
            return None
        return self.end_time - self.start_time


class LatencyTracker:
    """
    Tracks memory operation latency per core and address.
    """

    def __init__(self):
        self.pending: Dict[tuple, LatencyRecord] = {}
        self.completed: List[LatencyRecord] = []

    def start(self, core_id: int, address: int):
        key = (core_id, address)
        self.pending[key] = LatencyRecord(
            core_id=core_id,
            address=address,
            start_time=time.perf_counter(),
        )

    def end(self, core_id: int, address: int):
        key = (core_id, address)

        if key not in self.pending:
            return None

        record = self.pending.pop(key)
        record.complete()
        self.completed.append(record)

        return record.latency()

    def average_latency(self) -> float:
        vals = [r.latency() for r in self.completed if r.latency() is not None]
        return sum(vals) / len(vals) if vals else 0.0