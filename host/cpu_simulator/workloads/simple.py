import random
from .base import Workload, MemoryOp, MemoryOpType


class SimpleWorkload(Workload):
    """
    Random read/write workload.
    Good for stress testing coherence + SDR.
    """

    def __init__(self, seed: int = 0, address_space: int = 256):
        self._rng = random.Random(seed)
        self._address_space = address_space
        self._step: int = 0

    def next_op(self, core_id: int) -> MemoryOp:
        op_type = self._rng.choice([MemoryOpType.READ, MemoryOpType.WRITE])
        address = self._rng.randint(0, self._address_space - 1)
        value = core_id * 1000 + self._step if op_type == MemoryOpType.WRITE else 0
        self._step += 1
        return MemoryOp(op_type, address, value)