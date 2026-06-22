import argparse
import asyncio
import sys
import os

sys.path.insert(0, os.path.dirname(__file__))

from simulation.config import SimulationConfig
from simulation.scheduler import Simulator


def parse_args() -> SimulationConfig:
    parser = argparse.ArgumentParser(
        description="CPU cache coherence simulator with wired/wireless interconnect"
    )

    parser.add_argument("--cores", type=int, default=4,
                        help="Number of simulated CPU cores (default: 4)")
    parser.add_argument("--steps", type=int, default=1000,
                        help="Number of simulation ticks (default: 1000)")
    parser.add_argument("--line-size", type=int, default=64,
                        help="Cache line size in bytes (default: 64)")
    parser.add_argument("--cache-lines", type=int, default=128,
                        help="Cache capacity in lines per core (default: 128)")
    parser.add_argument("--workload", type=str, default="random",
                        choices=["simple", "stream", "hotspot", "random", "trace"],
                        help="Memory access pattern (default: random)")
    parser.add_argument("--max-addr", type=int, default=16384,
                        help="Address space size in bytes for random workload (default: 16384)")
    parser.add_argument("--trace-file", type=str, default="",
                        help="Path to memory trace file when --workload trace is used")
    parser.add_argument("--topology", type=str, default="fully_connected",
                        choices=["fully_connected", "bus", "ring", "mesh", "wireless"],
                        help="Interconnect topology (default: fully_connected)")
    parser.add_argument("--tick-delay", type=float, default=0.0,
                        help="Seconds to sleep between ticks, for slow-motion replay (default: 0)")
    parser.add_argument("--seed", type=int, default=42,
                        help="RNG seed for reproducibility (default: 42)")

    # --- Transport ---
    transport_group = parser.add_mutually_exclusive_group()
    transport_group.add_argument(
        "--transport", type=str, default=None,
        choices=["sdr", "wired", "hybrid"],
        help="Inter-node transport: sdr (wireless), wired (TCP), or hybrid (both)")
    transport_group.add_argument(
        "--sdr", action="store_true", default=False,
        help="Shorthand for --transport sdr (backward compatible)")

    parser.add_argument("--sdr-device", type=int, default=0,
                        help="HackerRF USB device index (default: 0)")
    parser.add_argument("--wired-host", type=str, default="localhost",
                        help="TCP host for wired/hybrid transport (default: localhost)")
    parser.add_argument("--wired-port", type=int, default=9999,
                        help="TCP port for wired/hybrid transport (default: 9999)")
    parser.add_argument("--hybrid-policy", type=str, default="split",
                        choices=["sdr", "wired", "split"],
                        help="Hybrid routing policy: split=even lines→wired odd→SDR (default: split)")

    parser.add_argument("--core-offset", type=int, default=0,
                        help="First core ID owned by this node (default: 0)")
    parser.add_argument("--total-cores", type=int, default=0,
                        help="Total cores across ALL nodes; 0 = single-node mode (default: 0)")

    args = parser.parse_args()

    # Resolve transport string
    if args.transport is not None:
        transport = args.transport
    elif args.sdr:
        transport = "sdr"
    else:
        transport = "none"

    return SimulationConfig(
        num_cores=args.cores,
        steps=args.steps,
        line_size=args.line_size,
        cache_size_lines=args.cache_lines,
        workload_name=args.workload,
        workload_max_addr=args.max_addr,
        trace_file=args.trace_file,
        topology_type=args.topology,
        transport=transport,
        enable_sdr=(transport in ("sdr", "hybrid")),
        sdr_device_index=args.sdr_device,
        wired_host=args.wired_host,
        wired_port=args.wired_port,
        hybrid_policy=args.hybrid_policy,
        tick_delay=args.tick_delay,
        core_offset=args.core_offset,
        total_cores=args.total_cores,
        seed=args.seed,
    )


def print_banner(cfg: SimulationConfig) -> None:
    transport_desc = {
        "none":   "in-process (no inter-node link)",
        "sdr":    "HackerRF SDR (wireless)",
        "wired":  f"TCP wired  ({cfg.wired_host}:{cfg.wired_port})",
        "hybrid": f"Hybrid — {cfg.hybrid_policy} policy  "
                  f"(SDR device {cfg.sdr_device_index}  +  "
                  f"TCP {cfg.wired_host}:{cfg.wired_port})",
    }.get(cfg.transport, cfg.transport)

    total = cfg.total_cores or cfg.num_cores
    node_desc = (
        f"cores {cfg.core_offset}–{cfg.core_offset + cfg.num_cores - 1}"
        f" of {total} total"
        if cfg.total_cores > cfg.num_cores
        else f"{cfg.num_cores} (single node)"
    )
    print("=" * 50)
    print("  CPU Cache Coherence Simulator")
    print("=" * 50)
    print(f"  Cores        : {node_desc}")
    print(f"  Steps        : {cfg.steps}")
    print(f"  Cache        : {cfg.cache_size_lines} lines x {cfg.line_size} B")
    print(f"  Workload     : {cfg.workload_name}  (addr space: {cfg.workload_max_addr} B)")
    print(f"  Topology     : {cfg.topology_type}")
    print(f"  Transport    : {transport_desc}")
    print(f"  Seed         : {cfg.seed}")
    print("=" * 50)
    print()


async def main() -> None:
    cfg = parse_args()
    print_banner(cfg)

    sim = Simulator(cfg)

    try:
        await sim.run()
    except KeyboardInterrupt:
        print("\n[interrupted]")
        sim._print_summary()


if __name__ == "__main__":
    asyncio.run(main())
