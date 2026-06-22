from dataclasses import dataclass
from enum import Enum, auto
from abc import ABC, abstractmethod


class MemoryOpType(Enum):
    READ = auto()
    WRITE = auto()


@dataclass(frozen=True)
class MemoryOp:
    op_type: MemoryOpType
    address: int
    value: int = 0
    size: int = 4


class Workload(ABC):
    """
    Base class for all workloads.
    """

    @abstractmethod
    def next_op(self, core_id: int) -> MemoryOp:
        pass