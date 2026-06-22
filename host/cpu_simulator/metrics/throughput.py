import time
from dataclasses import dataclass


@dataclass
class ThroughputSample:
    timestamp: float
    count: int


class ThroughputTracker:
    """
    Measures operations per second.
    """

    def __init__(self):
        self.count = 0
        self.start_time = time.perf_counter()

    def record(self, n: int = 1):
        self.count += n

    def ops_per_second(self) -> float:
        elapsed = time.perf_counter() - self.start_time
        if elapsed == 0:
            return 0.0
        return self.count / elapsed

    def reset(self):
        self.count = 0
        self.start_time = time.perf_counter()