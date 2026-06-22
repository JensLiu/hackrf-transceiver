import random
from .base import Workload, MemoryOp, MemoryOpType


class StreamingWorkload(Workload):
    """Sequential memory access — high cache locality."""

    def __init__(self, base_address: int = 0, stride: int = 1):
        self._base = base_address
        self._stride = stride
        self._step: int = 0

    def next_op(self, core_id: int) -> MemoryOp:
        address = self._base + self._step * self._stride
        self._step += 1
        return MemoryOp(MemoryOpType.READ, address)


class HotspotWorkload(Workload):
    """Most cores hammer the same small region — exercises coherence heavily."""

    def __init__(self, hotspot_size: int = 8):
        self._hotspot_size = hotspot_size
        self._step: int = 0

    def next_op(self, core_id: int) -> MemoryOp:
        address = self._step % self._hotspot_size
        op_type = MemoryOpType.WRITE if core_id % 2 == 0 else MemoryOpType.READ
        value = core_id * self._step if op_type == MemoryOpType.WRITE else 0
        self._step += 1
        return MemoryOp(op_type, address, value)


class RandomRWWorkload(Workload):
    """Uniformly random reads and writes across a large address space."""

    def __init__(self, seed: int = 1, max_addr: int = 1024, write_ratio: float = 0.3):
        self._rng = random.Random(seed)
        self._max_addr = max_addr
        self._write_ratio = write_ratio
        self._step: int = 0

    def next_op(self, core_id: int) -> MemoryOp:
        op_type = MemoryOpType.WRITE if self._rng.random() < self._write_ratio else MemoryOpType.READ
        address = self._rng.randint(0, self._max_addr)
        value = core_id + self._step if op_type == MemoryOpType.WRITE else 0
        self._step += 1
        return MemoryOp(op_type, address, value)