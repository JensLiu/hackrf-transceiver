"""
Wired inter-node transport (TCP socket) and abstract Transport base class.

WiredLink connects two simulation nodes over TCP — node 0 listens,
node 1 connects.  On the same machine this is a localhost loopback;
over a LAN it is a real Ethernet link.

Packets are length-prefixed (2-byte little-endian header) so the
stream can be split into discrete messages reliably.
"""

import queue
import socket
import struct
import threading
from abc import ABC, abstractmethod
from typing import Optional

from .packet import Packet, PACKET_WIRE_SIZE


# ---------------------------------------------------------------------------
# Abstract base shared by all transports
# ---------------------------------------------------------------------------

class Transport(ABC):
    """
    Common interface for SDRInterface, WiredLink, and HybridLink.
    The scheduler works exclusively against this interface.
    """

    @abstractmethod
    def send_packet(self, packet: Packet) -> None: ...

    @abstractmethod
    def receive_packet(self, timeout: float = 2.0) -> Optional[Packet]: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def link_report(self) -> str:
        """Short summary line printed at the end of each simulation run."""
        ...


# ---------------------------------------------------------------------------
# TCP wired link
# ---------------------------------------------------------------------------

_FRAME_HEADER = struct.Struct("<H")   # 2-byte length prefix


class WiredLink(Transport):
    """
    Reliable point-to-point link over a TCP socket.

    Node 0 (is_server=True)  → binds and waits for one client.
    Node 1 (is_server=False) → connects to host:port.

    A background thread continuously reads incoming frames and pushes
    decoded Packets into an rx queue, mirroring SDRInterface's design.
    """

    def __init__(self, host: str = "localhost", port: int = 9999,
                 is_server: bool = True):
        self._host      = host
        self._port      = port
        self._is_server = is_server
        self._running   = False

        self._tx_queue: queue.Queue = queue.Queue()
        self._rx_queue: queue.Queue = queue.Queue()

        self.packets_sent:     int = 0
        self.packets_received: int = 0

        self._conn: Optional[socket.socket] = None
        self._connect()

        self._running = True
        self._thread = threading.Thread(
            target=self._rx_loop, name="wired-rx", daemon=True
        )
        self._thread.start()

    # ------------------------------------------------------------------
    # Connection setup
    # ------------------------------------------------------------------

    def _connect(self) -> None:
        if self._is_server:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((self._host, self._port))
            srv.listen(1)
            print(f"[WiredLink] listening on {self._host}:{self._port} …")
            self._conn, addr = srv.accept()
            srv.close()
            print(f"[WiredLink] client connected from {addr}")
        else:
            self._conn = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            print(f"[WiredLink] connecting to {self._host}:{self._port} …")
            self._conn.connect((self._host, self._port))
            print(f"[WiredLink] connected")
        self._conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def send_packet(self, packet: Packet) -> None:
        payload = packet.to_bytes()
        frame   = _FRAME_HEADER.pack(len(payload)) + payload
        try:
            self._conn.sendall(frame)
            self.packets_sent += 1
        except OSError:
            pass

    def receive_packet(self, timeout: float = 2.0) -> Optional[Packet]:
        try:
            return self._rx_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def close(self) -> None:
        self._running = False
        try:
            self._conn.close()
        except OSError:
            pass

    def link_report(self) -> str:
        return (f"Wired link   : sent={self.packets_sent}  "
                f"received={self.packets_received}  (TCP, 0 BER)")

    # ------------------------------------------------------------------
    # Background RX thread
    # ------------------------------------------------------------------

    def _rx_loop(self) -> None:
        """Read length-prefixed frames from the socket and decode them."""
        header_size = _FRAME_HEADER.size
        while self._running:
            try:
                raw_len = self._recv_exact(header_size)
                if raw_len is None:
                    break
                (length,) = _FRAME_HEADER.unpack(raw_len)
                payload   = self._recv_exact(length)
                if payload is None:
                    break
                if len(payload) >= PACKET_WIRE_SIZE:
                    pkt = Packet.from_bytes(payload)
                    self.packets_received += 1
                    self._rx_queue.put(pkt)
            except Exception:
                if self._running:
                    continue
                break

    def _recv_exact(self, n: int) -> Optional[bytes]:
        """Read exactly n bytes from the socket, or return None on close."""
        buf = bytearray()
        while len(buf) < n:
            try:
                chunk = self._conn.recv(n - len(buf))
            except OSError:
                return None
            if not chunk:
                return None
            buf += chunk
        return bytes(buf)
