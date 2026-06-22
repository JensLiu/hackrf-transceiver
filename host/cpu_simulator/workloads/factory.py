import inspect

from .simple import SimpleWorkload
from .memory_patterns import StreamingWorkload, HotspotWorkload, RandomRWWorkload
from .trace import TraceWorkload


class BenchmarkWorkloadFactory:
    """Central workload selector."""

    _registry = {
        "simple":   SimpleWorkload,
        "stream":   StreamingWorkload,
        "hotspot":  HotspotWorkload,
        "random":   RandomRWWorkload,
        "randomrw": RandomRWWorkload,  # legacy alias
        "trace":    TraceWorkload,
    }

    @staticmethod
    def create(name: str, **kwargs):
        key = name.lower()
        cls = BenchmarkWorkloadFactory._registry.get(key)
        if cls is None:
            valid = ", ".join(BenchmarkWorkloadFactory._registry)
            raise ValueError(f"Unknown workload '{name}'. Valid: {valid}")
        # Only pass kwargs the constructor actually accepts.
        sig = inspect.signature(cls.__init__)
        accepted = {k: v for k, v in kwargs.items() if k in sig.parameters}
        return cls(**accepted)