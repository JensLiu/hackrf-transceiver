import queue
import threading
from typing import Optional, Tuple

from .usb_backend import USBBackend
from .packet import Packet, PACKET_WIRE_SIZE
from .wired import Transport

# MAC protocol opcodes (must match firmware mac_protocol.h)
OP_POLL     = 0x01   # host → firmware: are you ready?
OP_READY    = 0x02   # firmware → host: ready response (2 bytes)
OP_DATA     = 0x10   # bidirectional: [0x10, len, payload...]
OP_REQ_SLOT = 0x08   # firmware → host: I have a TX slot, send me data

MAX_PAYLOAD = 64     # firmware frame limit (MAX_PAYLOAD_BYTES in protocol.h)


class SDRInterface(Transport):
    """
    High-level SDR interface for the CPU simulator.

    Wraps the MAC protocol used by host_ctrl.py:
      - performs the OP_POLL handshake on construction
      - runs a background thread that drives the firmware MAC loop
      - exposes thread-safe send_packet / receive_packet queues

    TX is pull-based: the firmware issues OP_REQ_SLOT when it has a TX
    slot free; the background thread responds with the next queued packet
    (or an empty frame if nothing is queued).

    RX: when the firmware delivers an OP_DATA frame from the air, the
    background thread decodes the payload as a Packet and queues it.

    BER: every packet carries a known PRBS test payload (8 bytes) derived
    from the sequence number.  On receipt, the expected pattern is
    regenerated from seq and XOR'd against what arrived, giving a
    per-packet bit-error count that accumulates into ber_bit_errors /
    ber_bits_received for a running BER estimate.
    """

    def __init__(self, device_index: int = 0):
        self.backend = USBBackend(device_index)
        self._tx_queue: queue.Queue = queue.Queue()
        self._rx_queue: queue.Queue = queue.Queue()
        self._running = False

        # TX sequence counter — stamped onto each outgoing packet.
        self._seq: int = 0

        # BER counters (updated from the MAC thread; read from the main thread).
        self.packets_sent:     int = 0
        self.packets_received: int = 0
        self.ber_bit_errors:   int = 0
        self.ber_bits_received: int = 0

        self._handshake()

        self._running = True
        self._thread = threading.Thread(
            target=self._mac_loop, name="sdr-mac-loop", daemon=True
        )
        self._thread.start()

    # ------------------------------------------------------------------
    # PUBLIC API
    # ------------------------------------------------------------------

    def send_packet(self, packet: Packet) -> None:
        """Stamp a sequence number, then enqueue for the next OP_REQ_SLOT."""
        packet.seq = self._seq
        self._seq = (self._seq + 1) & 0xFFFF   # 16-bit rollover
        payload = packet.to_bytes()
        if len(payload) > MAX_PAYLOAD:
            raise ValueError(f"Packet too large: {len(payload)} > {MAX_PAYLOAD}")
        self._tx_queue.put(payload)
        self.packets_sent += 1

    def receive_packet(self, timeout: float = 2.0) -> Optional[Packet]:
        """
        Block until a packet arrives from the air (or timeout expires).
        Called from a thread-executor in the scheduler's receive loop.
        """
        try:
            return self._rx_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def close(self) -> None:
        """Stop the background MAC thread."""
        self._running = False

    def link_report(self) -> str:
        """Return a formatted BER/PER summary string."""
        if self.ber_bits_received == 0:
            return "SDR link     : no data received"
        ber = self.ber_bit_errors / self.ber_bits_received
        per = (1 - self.packets_received / self.packets_sent
               if self.packets_sent else 0)
        return (
            f"SDR link     : BER={ber:.2e} "
            f"({self.ber_bit_errors} errors / {self.ber_bits_received} bits)  "
            f"sent={self.packets_sent}  received={self.packets_received}  "
            f"PER={per:.2%}"
        )

    # keep old name as alias so any existing callers don't break
    def ber_report(self) -> str:
        return self.link_report()

    # ------------------------------------------------------------------
    # HANDSHAKE
    # ------------------------------------------------------------------

    def _handshake(self) -> None:
        """
        Send OP_POLL, wait for the 2-byte ready response.
        Mirrors host_ctrl.py's startup sequence exactly.
        """
        poll_frame = bytes([OP_POLL, 0x00])
        self.backend.write(poll_frame)
        resp = self.backend.read(2)
        if len(resp) < 2 or resp[0] != OP_READY:
            got = f"0x{resp[0]:02x}" if resp else "nothing"
            raise RuntimeError(
                f"Handshake failed: expected OP_READY (0x{OP_READY:02x}), got {got} "
                f"({len(resp)} byte(s))"
            )

    # ------------------------------------------------------------------
    # MAC LOOP (background thread)
    # ------------------------------------------------------------------

    def _mac_loop(self) -> None:
        """
        Continuously read frames from the firmware and react:
          OP_DATA     → decode payload as Packet, measure BER, push to rx_queue
          OP_REQ_SLOT → pop from tx_queue (or empty) and send as OP_DATA
        """
        while self._running:
            try:
                opcode, length ,payload = self._read_frame()
            except Exception as e:
                if not self._running:
                    break
                print(f"[SDR] read error: {e}")
                continue

            if opcode == OP_DATA:
                if len(payload) >= PACKET_WIRE_SIZE:
                    try:
                        pkt = Packet.from_bytes(payload)
                        self._accumulate_ber(pkt)
                        self._rx_queue.put(pkt)
                    except Exception as e:
                        print(f"[SDR] parse error: {e}  "
                              f"raw[0]={payload[0] if payload else 'empty':#04x}")

            elif opcode == OP_REQ_SLOT:
                try:
                    data = self._tx_queue.get_nowait()
                except queue.Empty:
                    data = b""
                try:
                    self._send_data(data)
                except Exception as e:
                    print(f"[SDR] send error: {e}")
                    if data:
                        self._tx_queue.put(data)  # rescue: put back so next slot can retry

    def _accumulate_ber(self, pkt: Packet) -> None:
        """Count bit errors in this packet's PRBS test payload."""
        self.packets_received += 1
        errors = pkt.count_bit_errors()
        if errors is not None:
            self.ber_bit_errors   += errors
            self.ber_bits_received += len(pkt.make_test_payload(pkt.seq)) * 8

    # ------------------------------------------------------------------
    # FRAME HELPERS
    # ------------------------------------------------------------------

    def _read_frame(self) -> Tuple[int, bytes]:
        """Read one MAC frame. Returns (opcode, payload)."""
        raw = self.backend.read(258)   # 2-byte header + up to 256 payload
        if len(raw) < 2:
            return (0, b"")
        opcode  = raw[0]
        length  = raw[1]
        payload = raw[2: 2 + length]
        return (opcode, length, payload)

    def _send_data(self, payload: bytes) -> None:
        """Wrap payload in an OP_DATA frame and write it."""
        frame = bytes([OP_DATA, len(payload)]) + payload
        self.backend.write(frame)
