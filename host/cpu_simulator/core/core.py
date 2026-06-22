from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, auto
import asyncio
import inspect
from typing import Any, Awaitable, Callable, Dict, Optional, Protocol, runtime_checkable

from workloads.base import MemoryOp, MemoryOpType, Workload


class CacheLineState(Enum):
    INVALID = auto()
    SHARED = auto()
    EXCLUSIVE = auto()
    MODIFIED = auto()


@dataclass
class CacheLine:
    value: Optional[int] = None
    state: CacheLineState = CacheLineState.INVALID
    last_access_step: int = 0


@dataclass
class CoreStats:
    ops_issued: int = 0
    reads: int = 0
    writes: int = 0
    local_hits: int = 0
    local_misses: int = 0
    remote_ops: int = 0
    completed_ops: int = 0


@runtime_checkable
class MemoryHandler(Protocol):
    def __call__(self, core_id: int, op: MemoryOp) -> Any:
        ...


@dataclass
class Core:
    """
    Lightweight simulated core.

    This is intentionally simple:
    - it generates memory operations from a workload,
    - it can use a handler to forward ops to coherence / SDR later,
    - and it keeps a tiny local cache model for early testing.

    Expected handler return values:
    - None: the core falls back to local emulation
    - dict with optional keys:
        - value: int
        - state: CacheLineState or string
        - latency_ns: int/float
        - hit: bool
    """

    core_id: int
    workload: Workload
    line_size: int = 64
    memory_handler: Optional[MemoryHandler] = None
    cache_capacity_lines: int = 128

    cache: Dict[int, CacheLine] = field(default_factory=dict)
    stats: CoreStats = field(default_factory=CoreStats)
    step_count: int = 0

    def __post_init__(self) -> None:
        if self.core_id < 0:
            raise ValueError("core_id must be >= 0")
        if self.line_size <= 0:
            raise ValueError("line_size must be > 0")
        if self.cache_capacity_lines <= 0:
            raise ValueError("cache_capacity_lines must be > 0")

    def _line_addr(self, address: int) -> int:
        return (address // self.line_size) * self.line_size

    def _ensure_capacity(self) -> None:
        if len(self.cache) < self.cache_capacity_lines:
            return

        # Evict a deterministic oldest-ish entry: the least recently touched line.
        oldest_line = min(self.cache.items(), key=lambda kv: kv[1].last_access_step)[0]
        del self.cache[oldest_line]

    def _local_read(self, op: MemoryOp) -> int:
        line = self._line_addr(op.address)
        entry = self.cache.get(line)

        if entry is None or entry.state == CacheLineState.INVALID:
            self._ensure_capacity()
            entry = CacheLine(value=0, state=CacheLineState.SHARED, last_access_step=self.step_count)
            self.cache[line] = entry
        else:
            entry.last_access_step = self.step_count

        return entry.value if entry.value is not None else 0

    def _local_write(self, op: MemoryOp) -> None:
        line = self._line_addr(op.address)
        entry = self.cache.get(line)

        if entry is None or entry.state == CacheLineState.INVALID:
            self._ensure_capacity()
            entry = CacheLine(value=op.value, state=CacheLineState.MODIFIED, last_access_step=self.step_count)
            self.cache[line] = entry
        else:
            entry.value = op.value
            entry.state = CacheLineState.MODIFIED
            entry.last_access_step = self.step_count

    async def _maybe_await(self, value: Any) -> Any:
        if inspect.isawaitable(value):
            return await value
        return value

    async def process_op(self, op: MemoryOp) -> Dict[str, Any]:
        """
        Process one memory operation.

        If memory_handler is present, it is called first. Otherwise a local
        cache-only emulation is used.
        """
        self.step_count += 1
        self.stats.ops_issued += 1

        if op.op_type == MemoryOpType.READ:
            self.stats.reads += 1
        else:
            self.stats.writes += 1

        # Hit/miss reflects the L1 state at access time, regardless of handler.
        _line = self._line_addr(op.address)
        _entry = self.cache.get(_line)
        if _entry is None or _entry.state == CacheLineState.INVALID:
            self.stats.local_misses += 1
        else:
            self.stats.local_hits += 1

        result: Any = None
        if self.memory_handler is not None:
            result = await self._maybe_await(self.memory_handler(self.core_id, op))

        # Local fallback if no handler exists or handler returns None.
        if result is None:
            if op.op_type == MemoryOpType.READ:
                value = self._local_read(op)
                result = {
                    "value": value,
                    "hit": True,
                    "latency_ns": 0,
                    "source": "local",
                }
            else:
                self._local_write(op)
                result = {
                    "ack": True,
                    "hit": True,
                    "latency_ns": 0,
                    "source": "local",
                }
        else:
            # If the handler returns useful data, we still keep the local cache
            # loosely updated so the core has some state.
            if isinstance(result, dict):
                if op.op_type == MemoryOpType.READ and "value" in result:
                    line = self._line_addr(op.address)
                    self.cache[line] = CacheLine(
                        value=result["value"],
                        state=CacheLineState.SHARED,
                        last_access_step=self.step_count,
                    )
                elif op.op_type == MemoryOpType.WRITE:
                    line = self._line_addr(op.address)
                    self.cache[line] = CacheLine(
                        value=op.value,
                        state=CacheLineState.MODIFIED,
                        last_access_step=self.step_count,
                    )

        self.stats.completed_ops += 1
        if result.get("source") not in {None, "local"}:
            self.stats.remote_ops += 1

        return result if isinstance(result, dict) else {"result": result}

    def step(self) -> MemoryOp:
        """
        Generate the next operation from the workload without processing it.
        """
        return self.workload.next_op(self.core_id)

    async def run(
        self,
        steps: Optional[int] = None,
        tick_seconds: float = 0.0,
    ) -> None:
        """
        Run the core for a fixed number of steps, or forever if steps is None.

        tick_seconds can be used to slow the simulator down a little when you are
        debugging, so the output is readable.
        """
        count = 0
        while steps is None or count < steps:
            op = self.step()
            await self.process_op(op)
            count += 1
            if tick_seconds > 0:
                await asyncio.sleep(tick_seconds)

    def reset_stats(self) -> None:
        self.stats = CoreStats()

    def invalidate_line(self, address: int) -> None:
        line = self._line_addr(address)
        entry = self.cache.get(line)
        if entry is not None:
            entry.state = CacheLineState.INVALID

    def set_line(self, address: int, value: Optional[int], state: CacheLineState) -> None:
        line = self._line_addr(address)
        self.cache[line] = CacheLine(
            value=value,
            state=state,
            last_access_step=self.step_count,
        )