from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional

# Bytes appended to every packet for BER measurement.
# Long enough for a meaningful bit-error sample without blowing the 128-byte
# firmware frame limit (total wire size is HEADER_SIZE + TEST_PAYLOAD_LEN = 21 B).
TEST_PAYLOAD_LEN = 8

# Total wire size: 1+1+1+4+4+2+8 = 21 bytes.
PACKET_WIRE_SIZE = 13 + TEST_PAYLOAD_LEN


class PacketType(Enum):
    READ_REQ   = auto()
    READ_RESP  = auto()
    WRITE_REQ  = auto()
    INVALIDATE = auto()
    ACK        = auto()
    DONE       = auto()        # non-home node → home node: all my cores finished
    WRITE_GRANT = auto()       # home node → writer: exclusive access granted + current value


@dataclass
class Packet:
    pkt_type: PacketType
    src:      int
    dst:      int
    address:  int
    value:    Optional[int] = None
    seq:      int           = 0                        # assigned by SDRInterface on TX
    # Received test bytes (None on the TX side before serialisation).
    _rx_test_payload: Optional[bytes] = field(default=None, repr=False, compare=False)

    # ------------------------------------------------------------------
    # PRBS TEST PAYLOAD
    # ------------------------------------------------------------------

    @staticmethod
    def make_test_payload(seq: int) -> bytes:
        """
        Deterministic PRBS payload from sequence number.

        Uses a 32-bit LCG (Knuth parameters) so both sender and receiver
        can independently regenerate the same bit pattern without any
        side channel — just the sequence number that travels in the header.
        """
        state = (seq ^ 0xDEADBEEF) & 0xFFFFFFFF
        result = bytearray(TEST_PAYLOAD_LEN)
        for i in range(TEST_PAYLOAD_LEN):
            state = (state * 1664525 + 1013904223) & 0xFFFFFFFF
            result[i] = (state >> 16) & 0xFF
        return bytes(result)

    # ------------------------------------------------------------------
    # SERIALISATION
    # ------------------------------------------------------------------

    def to_bytes(self) -> bytes:
        """
        Wire format (21 bytes):
          [0]      packet type
          [1]      src core
          [2]      dst core
          [3:7]    address        (little-endian)
          [7:11]   value          (little-endian, 0 if None)
          [11:13]  seq            (little-endian)
          [13:21]  PRBS test payload (8 bytes, generated from seq)
        """
        b = bytearray()
        b.append(self.pkt_type.value & 0xFF)
        b.append(self.src & 0xFF)
        b.append(self.dst & 0xFF)
        b += self.address.to_bytes(4, "little")
        b += (0 if self.value is None else self.value).to_bytes(4, "little")
        b += self.seq.to_bytes(2, "little")
        b += self.make_test_payload(self.seq)
        return bytes(b)

    @staticmethod
    def from_bytes(data: bytes) -> "Packet":
        pkt_type = PacketType(data[0])
        src      = data[1]
        dst      = data[2]
        address  = int.from_bytes(data[3:7],   "little")
        value    = int.from_bytes(data[7:11],  "little")
        seq      = int.from_bytes(data[11:13], "little")
        rx_test  = bytes(data[13:21]) if len(data) >= 21 else None

        pkt = Packet(
            pkt_type=pkt_type,
            src=src,
            dst=dst,
            address=address,
            value=value,
            seq=seq,
        )
        pkt._rx_test_payload = rx_test
        return pkt

    # ------------------------------------------------------------------
    # BER HELPER
    # ------------------------------------------------------------------

    def count_bit_errors(self) -> Optional[int]:
        """
        Compare received test bytes against the expected PRBS pattern.
        Returns number of differing bits, or None if no test payload arrived.
        """
        if self._rx_test_payload is None:
            return None
        expected = self.make_test_payload(self.seq)
        return sum(
            bin(rx ^ ex).count("1")
            for rx, ex in zip(self._rx_test_payload, expected)
        )
