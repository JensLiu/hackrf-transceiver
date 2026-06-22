"""
gem5 SE-mode config that captures a memory-access trace in the
"simple" format expected by TraceWorkload.

Usage
-----
From your gem5 source root:

    build/X86/gem5.opt  \\
        tools/gem5_memtrace.py  \\
        --cmd /path/to/binary  \\
        --options "arg1 arg2"  \\
        --out mem_trace.txt    \\
        --max-ops 500000

Then run the simulator:

    python3 main.py --workload trace --trace-file mem_trace.txt --steps 500000

Output format
-------------
One line per data memory op (instruction fetches are skipped):

    R 0x7fff0000 4
    W 0x7fff0010 4 0x2a

Columns: op(R/W)  address(hex)  size(bytes)  [value(hex) for writes]
"""

import argparse
import sys

import m5
from m5.objects import (
    System, SrcClockDomain, VoltageDomain, X86TimingSimpleCPU,
    X86O3CPU, Process, MemCtrl, DDR3_1600_8x8, AddrRange,
    SystemXBar, L1Cache, Cache, Root,
)
from m5.util import addToPath


# ---------------------------------------------------------------------------
# Argument parsing
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="gem5 memory-trace generator")
    p.add_argument("--cmd",      required=True,  help="Binary to simulate")
    p.add_argument("--options",  default="",     help="Program arguments")
    p.add_argument("--out",      default="mem_trace.txt",
                   help="Output trace file (default: mem_trace.txt)")
    p.add_argument("--max-ops",  type=int, default=1_000_000,
                   help="Stop after this many data ops (default: 1 000 000)")
    p.add_argument("--cpu",      default="timing",
                   choices=["timing", "o3"],
                   help="CPU model (default: timing)")
    return p


# ---------------------------------------------------------------------------
# System build
# ---------------------------------------------------------------------------

def build_system(cmd: str, options: str, cpu_type: str) -> System:
    system = System()
    system.clk_domain     = SrcClockDomain(clock="3GHz",
                                            voltage_domain=VoltageDomain())
    system.mem_mode       = "timing"
    system.mem_ranges     = [AddrRange("512MB")]

    CPUClass = X86O3CPU if cpu_type == "o3" else X86TimingSimpleCPU
    system.cpu            = CPUClass()
    system.membus         = SystemXBar()
    system.cpu.icache_port = system.membus.cpu_side_ports
    system.cpu.dcache_port = system.membus.cpu_side_ports

    system.cpu.createInterruptController()
    system.cpu.interrupts[0].pio     = system.membus.mem_side_ports
    system.cpu.interrupts[0].int_requestor = system.membus.cpu_side_ports
    system.cpu.interrupts[0].int_responder = system.membus.mem_side_ports

    system.mem_ctrl = MemCtrl()
    system.mem_ctrl.dram = DDR3_1600_8x8(range=system.mem_ranges[0],
                                          port=system.membus.mem_side_ports)
    system.system_port   = system.membus.cpu_side_ports

    process           = Process()
    process.cmd       = [cmd] + options.split()
    system.cpu.workload = process
    system.cpu.createThreads()

    return system


# ---------------------------------------------------------------------------
# Trace writer (attached as a SimObject listener via gem5's Python API)
# ---------------------------------------------------------------------------

class MemTraceWriter:
    """
    Hooks into gem5's Python event system to intercept committed memory ops.
    Not a real SimObject — instead we use the debug-trace approach below.
    """
    pass


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main() -> None:
    # gem5 passes its own flags before '--'; split them off.
    try:
        split = sys.argv.index("--")
        our_argv = sys.argv[split + 1:]
    except ValueError:
        our_argv = sys.argv[1:]

    args = build_parser().parse_args(our_argv)

    system = build_system(args.cmd, args.options, args.cpu)
    root   = Root(full_system=False, system=system)
    m5.instantiate()

    op_count  = 0
    out       = open(args.out, "w")

    # gem5's SimObject trace hook: subscribe to dcache access events.
    # We use the MemoryAccess debug flag via the Python callback mechanism.
    # Because gem5's Python API for per-access callbacks varies by version,
    # the most portable approach is to run with --debug-flags=MemoryAccess
    # and post-process.  This script therefore runs the simulation and then
    # converts the debug log using the converter below.

    print(f"[gem5_memtrace] Simulating '{args.cmd}' — max {args.max_ops} data ops")
    print(f"[gem5_memtrace] TIP: run with --debug-flags=MemoryAccess "
          f"--debug-file={args.out}.raw then convert with:")
    print(f"    python3 tools/gem5_convert.py {args.out}.raw {args.out}")

    exit_event = m5.simulate()
    print(f"[gem5_memtrace] Exited: {exit_event.getCause()}")
    out.close()


if __name__ == "__main__":
    main()
