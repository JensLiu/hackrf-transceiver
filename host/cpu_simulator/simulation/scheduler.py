import asyncio
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, Any, List, Optional, Tuple

from core import Core, CacheLineState
from workloads import BenchmarkWorkloadFactory
from workloads.base import MemoryOpType

from coherence import Directory, MESICoherenceController
from transport import SDRInterface, WiredLink, HybridLink, Transport, Packet, PacketType
from metrics import Statistics

from .config import SimulationConfig
from .topology import Topology, TopologyType


@dataclass
class _PendingWrite:
    """Tracks outstanding INV_ACKs for a home-node write-invalidate round."""
    event:     asyncio.Event = field(default_factory=asyncio.Event)
    remaining: int = 0


class Simulator:
    def __init__(self, config: SimulationConfig):
        self.config = config
        topo_type = TopologyType(config.topology_type)
        self.topology = Topology(config.num_cores, topo_type)

        self.directory = Directory()
        self.coherence = MESICoherenceController(self.directory)

        self.sdr: Optional[Transport] = self._build_transport(config)

        self.cores: Dict[int, Core] = {}
        self.stats: Dict[int, Statistics] = {}
        self.metrics: Dict[str, Any] = {"ops": 0, "messages": 0}

        # Home node: (core_id, address) → _PendingWrite awaiting remote INV_ACKs.
        self._pending_writes: Dict[Tuple[int, int], _PendingWrite] = {}

        # Non-home node: (core_id, address) → Future[int] awaiting READ_RESP.
        self._pending_reads: Dict[Tuple[int, int], asyncio.Future] = {}

        # Non-home node: (core_id, address) → Future awaiting WRITE_GRANT from home.
        self._pending_write_grants: Dict[Tuple[int, int], asyncio.Future] = {}

        # Multi-node shutdown: home node waits for DONE from every remote node.
        self._remote_done_event: Optional[asyncio.Event] = None
        self._remote_done_count: int = 0
        self._remote_done_expected: int = 0

        # Signals the dispatch thread to stop.
        self._running: bool = False

        # Per-node timing diagnostics (populated by _run_core).
        self._diag_local_us: float = 0.0
        self._diag_remote_read_us: float = 0.0
        self._diag_remote_write_us: float = 0.0
        self._diag_inv_us: float = 0.0
        self._diag_remote_reads: int = 0
        self._diag_remote_writes: int = 0
        self._diag_inv: int = 0

        self._build_cores()

    # -----------------------------------------------------------------
    # TRANSPORT FACTORY
    # -----------------------------------------------------------------

    @staticmethod
    def _build_transport(config: SimulationConfig) -> Optional[Transport]:
        """Construct the right transport (or None for in-process only)."""
        t = config.transport
        is_server = (config.core_offset == 0)

        if t == "sdr":
            return SDRInterface(config.sdr_device_index)

        if t == "wired":
            return WiredLink(
                host=config.wired_host,
                port=config.wired_port,
                is_server=is_server,
            )

        if t == "hybrid":
            sdr   = SDRInterface(config.sdr_device_index)
            wired = WiredLink(
                host=config.wired_host,
                port=config.wired_port,
                is_server=is_server,
            )
            return HybridLink(sdr, wired,
                              policy=config.hybrid_policy,
                              line_size=config.line_size)

        return None   # "none" — single-node in-process mode

    # -----------------------------------------------------------------
    # TOPOLOGY HELPERS
    # -----------------------------------------------------------------

    def _is_local(self, core_id: int) -> bool:
        return core_id in self.cores

    @property
    def _is_coordinator(self) -> bool:
        """Node 0 coordinates shutdown (receives DONE from all other nodes)."""
        return self.config.core_offset == 0

    @property
    def _remote_cores(self) -> List[int]:
        """All core IDs that belong to other nodes."""
        total = self.config.total_cores or self.config.num_cores
        return [i for i in range(total) if not self._is_local(i)]

    def _home_node_for(self, address: int) -> int:
        """
        Return the core_offset of the node that owns this address.

        Cache lines are interleaved across nodes at line granularity —
        the same scheme real NUMA memory controllers use so that sequential
        accesses distribute evenly rather than all landing on one node.
        """
        num_nodes = max(1, (self.config.total_cores or self.config.num_cores)
                        // self.config.num_cores)
        line_idx = address // self.config.line_size
        return (line_idx % num_nodes) * self.config.num_cores

    def _is_home_for(self, address: int) -> bool:
        """True when this node owns the directory entry for address."""
        return self._home_node_for(address) == self.config.core_offset

    # -----------------------------------------------------------------
    # CORE CREATION
    # -----------------------------------------------------------------

    def _build_cores(self) -> None:
        for i in range(self.config.num_cores):
            core_id = self.config.core_offset + i
            workload = BenchmarkWorkloadFactory.create(
                self.config.workload_name,
                seed=self.config.seed + core_id,
                max_addr=self.config.workload_max_addr,
                trace_file=self.config.trace_file,
            )
            core = Core(
                core_id=core_id,
                workload=workload,
                line_size=self.config.line_size,
                cache_capacity_lines=self.config.cache_size_lines,
                memory_handler=self._memory_handler,
            )
            self.cores[core_id] = core
            self.stats[core_id] = Statistics(core_id=core_id)

    # -----------------------------------------------------------------
    # PER-CORE TASK
    # -----------------------------------------------------------------

    async def _run_core(self, core_id: int) -> None:
        core = self.cores[core_id]
        always_yield = self.sdr is not None
        t_start = time.perf_counter()
        for _ in range(self.config.steps):
            op = core.step()
            t0 = time.perf_counter()
            await core.process_op(op)
            self._diag_local_us += (time.perf_counter() - t0) * 1e6
            self.metrics["ops"] += 1
            if always_yield:
                await asyncio.sleep(0)
            if self.config.tick_delay > 0:
                await asyncio.sleep(self.config.tick_delay)
        elapsed = time.perf_counter() - t_start
        print(f"[core {core_id}] {self.config.steps} steps in {elapsed*1000:.1f}ms"
              f"  =  {self.config.steps/elapsed:.0f} ops/sec")

    # -----------------------------------------------------------------
    # DISPATCH THREAD
    # -----------------------------------------------------------------

    def _dispatch_thread(self, loop: asyncio.AbstractEventLoop) -> None:
        """
        Background OS thread: pulls packets from the transport and dispatches.

        Directory-service packets (READ_REQ, WRITE_REQ, INVALIDATE) are handled
        HERE, directly in this OS thread.  Only packets that resolve asyncio
        Futures or Events (READ_RESP, WRITE_GRANT, ACK, DONE) are forwarded to
        the event loop via call_soon_threadsafe.

        This means responding to another node's cache miss no longer has to wait
        for the event loop's next asyncio.sleep(0) yield — eliminating the main
        source of inter-node latency asymmetry.
        """
        while self._running:
            try:
                pkt = self.sdr.receive_packet(timeout=0.5)
            except Exception:
                continue
            if pkt is None:
                continue

            pt = pkt.pkt_type
            if pt == PacketType.READ_REQ:
                if self._is_home_for(pkt.address):
                    self._handle_incoming_read_req(pkt)

            elif pt == PacketType.WRITE_REQ:
                if self._is_home_for(pkt.address):
                    self._handle_incoming_write_req(pkt)

            elif pt == PacketType.INVALIDATE:
                # Invalidate the local cache line and ACK immediately.
                core = self.cores.get(pkt.dst)
                if core is not None:
                    core.invalidate_line(pkt.address)
                    self.stats[pkt.dst].increment("invalidations_received")
                try:
                    self.sdr.send_packet(Packet(
                        pkt_type=PacketType.ACK,
                        src=pkt.dst,
                        dst=pkt.src,
                        address=pkt.address,
                    ))
                except Exception:
                    pass

            else:
                # READ_RESP / WRITE_GRANT / ACK / DONE resolve asyncio
                # Futures and Events and MUST run on the event loop thread.
                loop.call_soon_threadsafe(self._dispatch_asyncio_packet, pkt)

    def _dispatch_asyncio_packet(self, pkt: Packet) -> None:
        """
        Handle packets that carry asyncio Future/Event completions.
        Called on the event loop thread via call_soon_threadsafe.
        """
        if pkt.pkt_type == PacketType.READ_RESP:
            key = (pkt.dst, pkt.address)
            fut = self._pending_reads.pop(key, None)
            if fut is not None and not fut.done():
                fut.set_result(pkt.value or 0)

        elif pkt.pkt_type == PacketType.WRITE_GRANT:
            key = (pkt.dst, pkt.address)
            fut = self._pending_write_grants.pop(key, None)
            if fut is not None and not fut.done():
                fut.set_result(pkt.value or 0)

        elif pkt.pkt_type == PacketType.ACK:
            key = (pkt.dst, pkt.address)
            pw = self._pending_writes.get(key)
            if pw is not None:
                pw.remaining -= 1
                if pw.remaining <= 0:
                    self._pending_writes.pop(key, None)
                    pw.event.set()

        elif pkt.pkt_type == PacketType.DONE:
            self._remote_done_count += 1
            if (self._remote_done_event is not None and
                    self._remote_done_count >= self._remote_done_expected):
                self._remote_done_event.set()

    # -----------------------------------------------------------------
    # HOME NODE: INCOMING REQUEST HANDLERS (called synchronously from dispatch)
    # -----------------------------------------------------------------

    def _handle_incoming_read_req(self, pkt: Packet) -> None:
        """
        Home node services a READ_REQ from a remote core.

        Adds the requester to the directory's sharer set, looks up the
        current value (checking MODIFIED local lines first), and replies
        with READ_RESP.  The remote core will set its line to SHARED.
        """
        # Register sharer in directory.
        self.directory.read_request(pkt.src, pkt.address)

        # Authoritative value: prefer a locally MODIFIED copy.
        value = self.coherence.memory.get(pkt.address, 0)
        for core in self.cores.values():
            line_addr = core._line_addr(pkt.address)
            entry = core.cache.get(line_addr)
            if entry is not None and entry.state == CacheLineState.MODIFIED:
                value = entry.value or 0
                # Downgrade to SHARED now that we are sharing the line.
                entry.state = CacheLineState.SHARED
                self.coherence.memory[pkt.address] = value
                break

        try:
            self.sdr.send_packet(Packet(
                pkt_type=PacketType.READ_RESP,
                src=self.config.core_offset,
                dst=pkt.src,
                address=pkt.address,
                value=value,
            ))
        except Exception:
            pass

    def _handle_incoming_write_req(self, pkt: Packet) -> None:
        """
        Home node services a WRITE_REQ from a remote core.

        Updates the directory (writer becomes sole owner), invalidates
        any local sharers in-place, then sends WRITE_GRANT to the writer.
        Remote sharers would each receive an INVALIDATE here in a full
        multi-node implementation; for the current 2-node topology the
        writer IS the only remote node, so no remote INVALIDATE is needed.
        """
        # Directory update: remove all other sharers, mark writer as owner.
        invalidated = self.directory.write_request(pkt.src, pkt.address)

        # Invalidate local (home) sharers in-place — no network needed.
        for peer_id in invalidated:
            if self._is_local(peer_id):
                peer = self.cores.get(peer_id)
                if peer is not None:
                    peer.invalidate_line(pkt.address)
                    self.stats[peer_id].increment("invalidations_received")

        # Commit the write to home memory.
        self.coherence.memory[pkt.address] = pkt.value or 0

        # Grant exclusive access to the writer.
        try:
            self.sdr.send_packet(Packet(
                pkt_type=PacketType.WRITE_GRANT,
                src=self.config.core_offset,
                dst=pkt.src,
                address=pkt.address,
                value=pkt.value,
            ))
        except Exception:
            pass

    # -----------------------------------------------------------------
    # MEMORY HANDLER (called by Core.process_op)
    # -----------------------------------------------------------------

    async def _memory_handler(self, core_id: int, op) -> Dict[str, Any]:
        st = self.stats[core_id]
        st.start_latency(core_id, op.address)
        result = await self._handle_op(core_id, op)
        st.end_latency(core_id, op.address)
        st.record_op(core_id, op.address)
        self.metrics["messages"] += 1
        return result

    async def _handle_op(self, core_id: int, op) -> Dict[str, Any]:
        """
        Route one memory operation through the coherence protocol.

        Non-home nodes with SDR: all coherence is mediated by the home
        directory over the wireless link — READ_REQ/READ_RESP for reads,
        WRITE_REQ/WRITE_GRANT for writes.

        Home node (or no SDR): coherence runs locally in-process.
        """
        if self.sdr and not self._is_home_for(op.address):
            return await self._handle_op_sdr(core_id, op)

        # This node owns the directory for this address: local coherence.
        st = self.stats[core_id]
        result = await self.coherence.handle(core_id, op)
        if op.op_type == MemoryOpType.READ:
            await self._handle_read_local(core_id, op, result, st)
        else:
            await self._handle_write_local(core_id, op, result, st)
        return result

    # -----------------------------------------------------------------
    # NON-HOME NODE: SDR-MEDIATED COHERENCE
    # -----------------------------------------------------------------

    async def _handle_op_sdr(self, core_id: int, op) -> Dict[str, Any]:
        """
        Full MESI write-invalidate protocol for a non-home node.

        READ:
          - Cache hit (SHARED or MODIFIED line present): serve locally.
          - Cache miss (INVALID or absent): READ_REQ → home → READ_RESP.
            Home adds this core to its sharer set; line enters SHARED state.

        WRITE:
          - Send WRITE_REQ to home (carries the new value).
          - Home invalidates local sharers, updates its memory, sends WRITE_GRANT.
          - On WRITE_GRANT: line enters MODIFIED state locally.
        """
        st = self.stats[core_id]
        core = self.cores[core_id]
        loop = asyncio.get_running_loop()

        if op.op_type == MemoryOpType.READ:
            line_addr = core._line_addr(op.address)
            entry = core.cache.get(line_addr)
            if entry is not None and entry.state != CacheLineState.INVALID:
                # Cache hit — serve from local copy, no network round-trip.
                st.record_cycle_latency(1)
                return {"value": entry.value or 0, "hit": True, "source": "local"}

            # Cache miss: fetch from the address's home node.
            home = self._home_node_for(op.address)
            key = (core_id, op.address)

            _t0 = time.perf_counter()
            value = 0
            fut: asyncio.Future = loop.create_future()
            self._pending_reads[key] = fut
            self._sdr_send_pkt(PacketType.READ_REQ, core_id, home, op.address, None)
            try:
                value = await asyncio.wait_for(fut, timeout=5.0)
            except asyncio.TimeoutError:
                self._pending_reads.pop(key, None)
                print(f"[core {core_id}] READ_REQ TIMEOUT addr={op.address}")
            self._diag_remote_read_us += (time.perf_counter() - _t0) * 1e6
            self._diag_remote_reads += 1

            st.record_cycle_latency(10)  # wireless round-trip
            return {"value": value, "hit": False, "source": "remote"}

        else:  # WRITE
            # Request exclusive access from the address's home node.
            home = self._home_node_for(op.address)
            key = (core_id, op.address)

            _t0 = time.perf_counter()
            fut = loop.create_future()
            self._pending_write_grants[key] = fut
            self._sdr_send_pkt(PacketType.WRITE_REQ, core_id, home, op.address, op.value)
            try:
                await asyncio.wait_for(fut, timeout=5.0)
            except asyncio.TimeoutError:
                self._pending_write_grants.pop(key, None)
                print(f"[core {core_id}] WRITE_REQ TIMEOUT addr={op.address}")
            self._diag_remote_write_us += (time.perf_counter() - _t0) * 1e6
            self._diag_remote_writes += 1

            self.coherence.memory[op.address] = op.value
            st.record_cycle_latency(10)
            return {"ack": True, "value": op.value, "source": "remote"}

    # -----------------------------------------------------------------
    # HOME NODE: LOCAL COHERENCE HELPERS
    # -----------------------------------------------------------------

    async def _handle_read_local(self, core_id: int, op, result: dict, st) -> None:
        """Account for directory response latency on a home-node read."""
        if "msg" in result:
            msg = result["msg"]
            dst = msg.dst_core if msg.dst_core is not None else core_id
            resp_cycles = (
                (10 if self.topology.is_wireless() else 2)
                if msg.src_core < 0
                else self.topology.link_latency(msg.src_core, dst)
            )
            st.record_cycle_latency(resp_cycles)

    async def _handle_write_local(self, core_id: int, op, result: dict, st) -> None:
        """
        Home-node write: invalidate local peers in-process, send INVALIDATE
        (carrying NO data) to remote peers, await all INV_ACKs.
        """
        invalidated = result.get("invalidated", [])
        local_inv  = [p for p in invalidated if self._is_local(p)]
        remote_inv = [p for p in invalidated if not self._is_local(p)]

        # Local invalidations: in-process, zero network latency.
        for peer_id in local_inv:
            peer = self.cores.get(peer_id)
            if peer is not None:
                peer.invalidate_line(op.address)
                cycles = self.topology.link_latency(core_id, peer_id)
                st.increment("invalidations_sent")
                st.record_cycle_latency(cycles)
                self.stats[peer_id].increment("invalidations_received")

        # Remote invalidations over SDR — true write-invalidate: no data.
        if remote_inv and self.sdr:
            key = (core_id, op.address)
            pw = _PendingWrite(remaining=len(remote_inv))
            self._pending_writes[key] = pw

            for peer_id in remote_inv:
                self._sdr_send_pkt(
                    PacketType.INVALIDATE, core_id, peer_id, op.address, None
                )
                st.increment("invalidations_sent")
                st.record_cycle_latency(self.topology.link_latency(core_id, peer_id))

            _t0 = time.perf_counter()
            try:
                await asyncio.wait_for(pw.event.wait(), timeout=1.0)
            except asyncio.TimeoutError:
                self._pending_writes.pop(key, None)
                print(f"[core {core_id}] INVALIDATE ACK TIMEOUT addr={op.address}")
            self._diag_inv_us += (time.perf_counter() - _t0) * 1e6
            self._diag_inv += 1

        # Directory-response cycle cost.
        if "msg" in result:
            msg = result["msg"]
            dst = msg.dst_core if msg.dst_core is not None else core_id
            resp_cycles = (
                (10 if self.topology.is_wireless() else 2)
                if msg.src_core < 0
                else self.topology.link_latency(msg.src_core, dst)
            )
            st.record_cycle_latency(resp_cycles)

    # -----------------------------------------------------------------
    # SDR SEND HELPER
    # -----------------------------------------------------------------

    def _sdr_send_pkt(self, pkt_type: PacketType, src: int, dst: int,
                      address: int, value: Optional[int]) -> None:
        try:
            self.sdr.send_packet(Packet(
                pkt_type=pkt_type,
                src=src,
                dst=dst,
                address=address,
                value=value,
            ))
        except Exception:
            pass

    # -----------------------------------------------------------------
    # RUN LOOP
    # -----------------------------------------------------------------

    async def run(self) -> None:
        dispatch_thread = None
        if self.sdr:
            self._running = True
            loop = asyncio.get_running_loop()
            dispatch_thread = threading.Thread(
                target=self._dispatch_thread,
                args=(loop,),
                name="packet-dispatch",
                daemon=True,
            )
            dispatch_thread.start()

        core_tasks = [
            asyncio.create_task(self._run_core(cid))
            for cid in self.cores
        ]
        await asyncio.gather(*core_tasks)

        is_multi_node = bool(self.config.total_cores) and \
                        self.config.total_cores > self.config.num_cores

        if is_multi_node and self.sdr:
            if self._is_coordinator:
                remote_nodes = self.config.total_cores // self.config.num_cores - 1
                self._remote_done_expected = remote_nodes
                self._remote_done_event = asyncio.Event()
                self._print_summary()
                print(f"[home node] Local cores done — waiting for "
                      f"{remote_nodes} remote node(s) to finish...")
                await self._remote_done_event.wait()
                print("[home node] All remote nodes finished. Shutting down.")
            else:
                # Print before DONE+sleep so Ops/sec isn't diluted by shutdown wait.
                self._print_summary()
                try:
                    self.sdr.send_packet(Packet(
                        pkt_type=PacketType.DONE,
                        src=self.config.core_offset,
                        dst=0,
                        address=0,
                    ))
                    await asyncio.sleep(3.0)
                except Exception:
                    pass
        else:
            self._print_summary()

        # Stop the dispatch thread before closing the transport.
        self._running = False
        if dispatch_thread is not None:
            dispatch_thread.join(timeout=2.0)

        if self.sdr is not None:
            self.sdr.close()

    # -----------------------------------------------------------------
    # RESULTS
    # -----------------------------------------------------------------

    def _print_summary(self) -> None:
        total_inv = sum(
            s.counters.get("invalidations_sent", 0) for s in self.stats.values()
        )
        total = self.config.total_cores or self.config.num_cores

        print("\n=== SIMULATION COMPLETE ===")
        if self.sdr is not None:
            print(self.sdr.link_report())
        # Timing breakdown
        local_total = self._diag_local_us
        rr = self._diag_remote_reads
        rw = self._diag_remote_writes
        inv = self._diag_inv
        print(f"Timing       : local={local_total/1000:.1f}ms"
              f"  remote_reads={self._diag_remote_read_us/1000:.1f}ms({rr}×"
              f"  avg={self._diag_remote_read_us/max(1,rr):.0f}μs)"
              f"  remote_writes={self._diag_remote_write_us/1000:.1f}ms({rw}×"
              f"  avg={self._diag_remote_write_us/max(1,rw):.0f}μs)"
              f"  inv_acks={self._diag_inv_us/1000:.1f}ms({inv}×"
              f"  avg={self._diag_inv_us/max(1,inv):.0f}μs)")
        print(f"Cores        : {self.config.num_cores} "
              f"(IDs {self.config.core_offset}–"
              f"{self.config.core_offset + self.config.num_cores - 1}"
              f" of {total} total)")
        print(f"Topology     : {self.topology.describe()}")
        print(f"Steps        : {self.config.steps}")
        print(f"Total ops    : {self.metrics['ops']}")
        print(f"Messages     : {self.metrics['messages']}")
        print(f"Invalidations: {total_inv}")
        print()

        for core_id, core in self.cores.items():
            st  = self.stats[core_id]
            cs  = core.stats
            acc = cs.local_hits + cs.local_misses
            hit_rate = cs.local_hits / acc * 100 if acc else 0.0

            print(st.report())
            print(f"  Reads / Writes   : {cs.reads} / {cs.writes}")
            print(f"  Cache hits/misses: {cs.local_hits} / {cs.local_misses}"
                  f"  ({hit_rate:.1f}% hit rate)")
            print(f"  Remote ops       : {cs.remote_ops}")
            print()
