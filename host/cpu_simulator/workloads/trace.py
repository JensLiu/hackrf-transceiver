"""
Trace-replay workload.

Loads a memory-access trace from disk and replays it as MemoryOps.
Three trace formats are supported and auto-detected:

1. Simple (recommended, easy to produce from any tool):
       R 0x400000 4
       W 0x7fff0000 4 42
   Columns: op(R/W)  address(hex)  size(bytes)  [value(hex, writes only)]

2. gem5 debug log  (--debug-flags=MemoryAccess):
       1000: system.cpu0.dcache: ReadReq [0x00400000:0x0040003f] (...)
       1200: system.cpu0.dcache: WriteReq [0x7fff0000:0x7fff003f] (...)

3. Valgrind lackey (valgrind --tool=lackey --trace-mem=yes):
        L 04001000,4      (Load)
        S 7fff0000,8      (Store)
        M 7fff0010,4      (Modify = load+store, counted as write)
        I ...             (Instruction fetch — skipped)

Usage
-----
In your gem5 SE-mode run, capture a trace with:

    gem5.opt \\
        --debug-flags=MemoryAccess \\
        --debug-file=mem_trace.txt \\
        configs/example/se.py --cpu-type=O3CPU -c ./mybinary

Then feed it to the simulator:

    python3 main.py --workload trace --trace-file mem_trace.txt

Or, for a portable simple format, use the provided gem5 probe script
(tools/gem5_memtrace.py) or convert from Valgrind lackey output:

    valgrind --tool=lackey --trace-mem=yes ./mybinary 2> lackey.txt
    python3 main.py --workload trace --trace-file lackey.txt
"""

import re
from typing import List, Optional

from .base import MemoryOp, MemoryOpType, Workload


# -----------------------------------------------------------------------
# Parsers
# -----------------------------------------------------------------------

def _parse_simple(line: str) -> Optional[MemoryOp]:
    """R/W  0xADDR  SIZE  [VALUE]"""
    line = line.strip()
    if not line or line.startswith("#"):
        return None
    parts = line.split()
    if len(parts) < 3:
        return None
    op_char = parts[0].upper()
    if op_char not in ("R", "W"):
        return None
    try:
        addr  = int(parts[1], 16)
        size  = int(parts[2], 0)
        value = int(parts[3], 16) if len(parts) >= 4 else 0
        op_type = MemoryOpType.READ if op_char == "R" else MemoryOpType.WRITE
        return MemoryOp(op_type=op_type, address=addr, size=size, value=value)
    except ValueError:
        return None


# gem5: "1000: system.cpu0.dcache: ReadReq [0x00400000:0x0040003f]"
_GEM5_RE = re.compile(
    r"(?:Read|Write)Req\s+\[0x([0-9a-fA-F]+):",
    re.IGNORECASE,
)

def _parse_gem5(line: str) -> Optional[MemoryOp]:
    m = _GEM5_RE.search(line)
    if not m:
        return None
    addr    = int(m.group(1), 16)
    is_read = "ReadReq" in line
    return MemoryOp(
        op_type=MemoryOpType.READ if is_read else MemoryOpType.WRITE,
        address=addr,
        size=64,   # gem5 default cache-line request
    )


# Valgrind lackey: " L 04001000,4"  " S 7fff0000,8"  " M 7fff0010,4"
_LACKEY_RE = re.compile(r"^\s+([LSMI])\s+([0-9a-fA-F]+),(\d+)")

def _parse_lackey(line: str) -> Optional[MemoryOp]:
    m = _LACKEY_RE.match(line)
    if not m:
        return None
    kind = m.group(1)
    if kind == "I":            # instruction fetch — ignore
        return None
    addr = int(m.group(2), 16)
    size = int(m.group(3))
    # M (modify) = RMW — treat as write for coherence purposes
    op_type = MemoryOpType.READ if kind == "L" else MemoryOpType.WRITE
    return MemoryOp(op_type=op_type, address=addr, size=size)


def _detect_and_parse(path: str) -> List[MemoryOp]:
    """
    Read a trace file, auto-detect its format from the first non-blank
    non-comment line, then parse every line with the matching parser.
    """
    ops: List[MemoryOp] = []

    with open(path, "r", errors="replace") as fh:
        lines = fh.readlines()

    # Detect format from a sample of the first 20 meaningful lines.
    sample = [l for l in lines if l.strip() and not l.strip().startswith("#")][:20]
    fmt = "simple"   # default
    for l in sample:
        if _GEM5_RE.search(l):
            fmt = "gem5"
            break
        if _LACKEY_RE.match(l):
            fmt = "lackey"
            break
        if l.strip() and l.strip()[0].upper() in ("R", "W"):
            fmt = "simple"
            break

    parser = {"simple": _parse_simple, "gem5": _parse_gem5, "lackey": _parse_lackey}[fmt]

    skipped = 0
    for line in lines:
        op = parser(line)
        if op is not None:
            ops.append(op)
        elif line.strip() and not line.strip().startswith("#"):
            skipped += 1

    print(f"[TraceWorkload] loaded {len(ops)} ops from '{path}' "
          f"(format={fmt}, skipped={skipped} unparseable lines)")
    if not ops:
        raise ValueError(f"No memory ops found in '{path}'. "
                         f"Check the format (simple / gem5 / lackey).")
    return ops


# -----------------------------------------------------------------------
# Workload class
# -----------------------------------------------------------------------

class TraceWorkload(Workload):
    """
    Replays a recorded memory-access trace.

    Parameters
    ----------
    trace_file : str
        Path to the trace file (simple / gem5 / Valgrind lackey format).
    loop : bool
        If True (default), wrap around when the trace is exhausted so the
        simulator can run for more steps than the trace contains.
    core_id_filter : int or None
        Future: only load ops for a specific core.  Not yet used — gem5
        multi-core traces may have per-cpu annotations; this field is a
        placeholder for that filtering pass.
    """

    def __init__(
        self,
        trace_file: str,
        loop: bool = True,
        core_id_filter: Optional[int] = None,
        seed: int = 0,   # accepted but unused — keeps factory kwargs uniform
    ):
        self._ops  = _detect_and_parse(trace_file)
        self._loop = loop
        self._pos  = 0

    def next_op(self, core_id: int) -> MemoryOp:
        op        = self._ops[self._pos]
        self._pos += 1
        if self._pos >= len(self._ops):
            if self._loop:
                self._pos = 0
            else:
                self._pos = len(self._ops) - 1
        return op

    def __len__(self) -> int:
        return len(self._ops)
