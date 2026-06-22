"""
Convert a gem5 --debug-flags=MemoryAccess log to the simple trace format.

Usage
-----
1. Run gem5 with debug tracing:

    build/X86/gem5.opt                        \\
        --debug-flags=MemoryAccess            \\
        --debug-file=/tmp/mem_raw.txt         \\
        configs/example/se.py                 \\
        --cpu-type=TimingSimpleCPU            \\
        --cmd ./mybinary

2. Convert:

    python3 tools/gem5_convert.py /tmp/mem_raw.txt mem_trace.txt

3. Run the simulator:

    python3 main.py --workload trace --trace-file mem_trace.txt

Output format
-------------
    R 0x7fff0000 4
    W 0x7fff0010 4

Instruction fetches (icache) are dropped; only dcache / data accesses
are kept.  64-byte cache-line requests are preserved as-is.
"""

import re
import sys

# gem5 MemoryAccess debug line (format varies slightly by version):
#   "  1000: system.cpu.dcache: ReadReq [0x00400000:0x0040003f] ..."
#   "  1000: system.cpu0.dcache: access: ReadReq addr=0x400000 size=64"
_LINE_RE = re.compile(
    r"(Read|Write)Req.*?\[0x([0-9a-fA-F]+):0x([0-9a-fA-F]+)\]"
    r"|"
    r"(Read|Write)Req.*?addr=0x([0-9a-fA-F]+)\s+size=(\d+)",
    re.IGNORECASE,
)


def convert(src: str, dst: str) -> None:
    total = skipped = written = 0
    with open(src, "r", errors="replace") as fin, open(dst, "w") as fout:
        fout.write("# converted from gem5 MemoryAccess debug log\n")
        fout.write("# source: " + src + "\n")
        for line in fin:
            total += 1
            # Skip instruction-cache lines
            if "icache" in line.lower():
                skipped += 1
                continue
            m = _LINE_RE.search(line)
            if not m:
                skipped += 1
                continue
            if m.group(1):          # bracket form: [start:end]
                op   = "R" if m.group(1).lower() == "read" else "W"
                addr = int(m.group(2), 16)
                size = int(m.group(3), 16) - addr
            else:                    # addr=... size=... form
                op   = "R" if m.group(4).lower() == "read" else "W"
                addr = int(m.group(5), 16)
                size = int(m.group(6))
            fout.write(f"{op} 0x{addr:016x} {size}\n")
            written += 1

    print(f"Converted {written} ops  ({skipped} skipped)  from {total} lines")
    print(f"Output: {dst}")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("Usage: python3 gem5_convert.py <gem5_debug_log> <output_trace>")
        sys.exit(1)
    convert(sys.argv[1], sys.argv[2])
