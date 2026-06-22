from dataclasses import dataclass, field
from typing import Dict, Any

from .latency import LatencyTracker
from .throughput import ThroughputTracker


@dataclass
class Statistics:
    core_id: int = -1

    latency:    LatencyTracker    = field(default_factory=LatencyTracker)
    throughput: ThroughputTracker = field(default_factory=ThroughputTracker)

    # Simulation-cycle latency accumulated from the topology model.
    cycle_latency_total: int = 0
    cycle_latency_count: int = 0

    # Custom per-category counters (hits, misses, invalidations, …).
    counters: Dict[str, int] = field(default_factory=dict)

    # ------------------------------------------------------------------

    def record_op(self, core_id: int, address: int) -> None:
        self.throughput.record()

    def start_latency(self, core_id: int, address: int) -> None:
        self.latency.start(core_id, address)

    def end_latency(self, core_id: int, address: int) -> None:
        self.latency.end(core_id, address)

    def record_cycle_latency(self, cycles: int) -> None:
        self.cycle_latency_total += cycles
        self.cycle_latency_count += 1

    def increment(self, key: str, value: int = 1) -> None:
        self.counters[key] = self.counters.get(key, 0) + value

    # ------------------------------------------------------------------

    def summary(self) -> Dict[str, Any]:
        ops        = self.throughput.count
        cycle_avg  = (self.cycle_latency_total / self.cycle_latency_count
                      if self.cycle_latency_count else 0.0)
        hits       = self.counters.get("hits", 0)
        misses     = self.counters.get("misses", 0)
        accesses   = hits + misses
        hit_rate   = hits / accesses if accesses else 0.0

        return {
            "core_id":            self.core_id,
            "ops":                ops,
            "ops_per_sec":        self.throughput.ops_per_second(),
            "wall_latency_avg_s": self.latency.average_latency(),
            "cycle_latency_total": self.cycle_latency_total,
            "cycle_latency_avg":  cycle_avg,
            "hits":               hits,
            "misses":             misses,
            "hit_rate":           hit_rate,
            "counters":           dict(self.counters),
        }

    def report(self) -> str:
        s        = self.summary()
        inv_sent = s["counters"].get("invalidations_sent", 0)
        inv_recv = s["counters"].get("invalidations_received", 0)

        lines = [
            f"--- Core {s['core_id']} ---",
            f"  Ops/sec          : {s['ops_per_sec']:.1f}",
            f"  Wall latency avg : {s['wall_latency_avg_s'] * 1e6:.2f} µs",
            f"  Cycle latency    : {s['cycle_latency_total']} total"
                f"  |  {s['cycle_latency_avg']:.1f} cycles/op avg",
            f"  Invalidations    : sent={inv_sent}  received={inv_recv}",
        ]
        return "\n".join(lines)
