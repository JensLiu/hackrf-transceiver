from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional


class MessageType(Enum):
    READ_REQ = auto()
    READ_RESP = auto()
    WRITE_REQ = auto()
    INVALIDATE = auto()
    ACK = auto()
    WRITEBACK = auto()


@dataclass
class CoherenceMessage:
    msg_type: MessageType
    src_core: int
    dst_core: Optional[int]
    address: int
    value: Optional[int] = None
    line_state: Optional[str] = None

    def to_bytes(self) -> bytes:
        """
        Simple serialization for SDR transport later.
        Keep it minimal and stable.
        """
        b = bytearray()

        b.append(self.msg_type.value & 0xFF)
        b.append(self.src_core & 0xFF)

        b.append(0xFF if self.dst_core is None else self.dst_core & 0xFF)

        # 4-byte address (simplified)
        b += self.address.to_bytes(4, "little", signed=False)

        if self.value is None:
            b += (0).to_bytes(4, "little")
        else:
            b += self.value.to_bytes(4, "little", signed=False)

        return bytes(b)

    @staticmethod
    def from_bytes(data: bytes) -> "CoherenceMessage":
        msg_type = MessageType(data[0])
        src = data[1]
        dst = None if data[2] == 0xFF else data[2]

        address = int.from_bytes(data[3:7], "little")
        value = int.from_bytes(data[7:11], "little")

        return CoherenceMessage(
            msg_type=msg_type,
            src_core=src,
            dst_core=dst,
            address=address,
            value=value,
        )