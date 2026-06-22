"""
HybridLink — routes packets across a wired (TCP) link and an SDR (wireless)
link according to a configurable policy.

Routing policies
----------------
sdr      All traffic over SDR.
wired    All traffic over TCP.
split    Even-numbered cache lines → wired, odd → SDR.
         With line_size=64 this means addresses 0–63 go wired,
         64–127 go SDR, 128–191 go wired, …
         Both channels carry ~50 % of the traffic, making BER vs
         latency comparisons straightforward.

Receiving
---------
A bridge thread per link drains each transport's receive_packet() and
merges them into a single queue so the scheduler sees one unified stream.
"""

import queue
import threading
from typing import Optional

from .packet import Packet, PacketType
from .wired import Transport


class HybridLink(Transport):

    POLICIES = ("sdr", "wired", "split")

    def __init__(self, sdr: Transport, wired: Transport,
                 policy: str = "split", line_size: int = 64):
        if policy not in self.POLICIES:
            raise ValueError(f"policy must be one of {self.POLICIES}")
        self._sdr       = sdr
        self._wired     = wired
        self._policy    = policy
        self._line_size = line_size
        self._running   = True

        self._rx_queue: queue.Queue = queue.Queue()

        # Bridge threads: drain each transport into the shared rx queue.
        for name, transport in (("hybrid-sdr-rx", sdr), ("hybrid-wired-rx", wired)):
            t = threading.Thread(target=self._bridge, args=(transport,),
                                 name=name, daemon=True)
            t.start()

    # ------------------------------------------------------------------
    # Routing
    # ------------------------------------------------------------------

    def _use_wired(self, packet: Packet) -> bool:
        if self._policy == "wired":
            return True
        if self._policy == "sdr":
            return False
        # split: route by cache-line index parity
        line_idx = packet.address // self._line_size
        return (line_idx % 2) == 0

    # ------------------------------------------------------------------
    # Transport interface
    # ------------------------------------------------------------------

    def send_packet(self, packet: Packet) -> None:
        if self._use_wired(packet):
            self._wired.send_packet(packet)
        else:
            self._sdr.send_packet(packet)

    def receive_packet(self, timeout: float = 2.0) -> Optional[Packet]:
        try:
            return self._rx_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def close(self) -> None:
        self._running = False
        self._sdr.close()
        self._wired.close()

    def link_report(self) -> str:
        sdr_report   = self._sdr.link_report()
        wired_report = self._wired.link_report()
        return (f"Hybrid ({self._policy}):\n"
                f"  [SDR]   {sdr_report}\n"
                f"  [Wired] {wired_report}")

    # ------------------------------------------------------------------
    # Bridge thread
    # ------------------------------------------------------------------

    def _bridge(self, transport: Transport) -> None:
        """Drain one transport's rx queue into the shared hybrid queue."""
        while self._running:
            pkt = transport.receive_packet(timeout=0.1)
            if pkt is not None:
                self._rx_queue.put(pkt)
