from dataclasses import dataclass


@dataclass
class SimulationConfig:
    num_cores: int = 2
    steps: int = 1000

    line_size: int = 64
    cache_size_lines: int = 128

    workload_name: str = "random"
    workload_max_addr: int = 16384   # address space size; tune vs cache_size_lines × line_size
    trace_file: str = ""             # path to trace file when workload_name == "trace"
    topology_type: str = "fully_connected"

    # Transport selection: "none" | "sdr" | "wired" | "hybrid"
    transport: str = "none"
    sdr_device_index: int = 0
    wired_host: str = "localhost"
    wired_port: int = 9999
    hybrid_policy: str = "split"   # "sdr" | "wired" | "split"
    tick_delay: float = 0.0

    # Legacy flag kept for backward compatibility: --sdr sets transport="sdr"
    enable_sdr: bool = True

    # Multi-node (Option A) settings.
    # core_offset: first core ID owned by this node.
    # total_cores: total cores across ALL nodes (0 = single-node, same as num_cores).
    core_offset: int = 0
    total_cores: int = 0

    seed: int = 42