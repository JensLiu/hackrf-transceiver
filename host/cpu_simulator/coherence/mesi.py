from typing import Dict, Optional, Any

from .messages import MessageType, CoherenceMessage
from .directory import Directory


class MESICoherenceController:
    """
    Simplified MESI-like controller.

    This is NOT cycle accurate.
    It is event based (perfect for SDR mapping).
    """

    def __init__(self, directory: Directory):
        self.directory = directory

        # optional local memory model
        self.memory: Dict[int, int] = {}

    async def handle(self, core_id: int, op: Any) -> Dict[str, Any]:
        """
        Entry point from Core.process_op()
        """

        if op.op_type.name == "READ":
            return self._handle_read(core_id, op.address)

        elif op.op_type.name == "WRITE":
            return self._handle_write(core_id, op.address, op.value)

        return {}

    def _handle_read(self, core_id: int, address: int) -> Dict[str, Any]:
        sharers = self.directory.read_request(core_id, address)

        value = self.memory.get(address, 0)

        msg = CoherenceMessage(
            msg_type=MessageType.READ_RESP,
            src_core=-1,
            dst_core=core_id,
            address=address,
            value=value,
        )

        return {
            "value": value,
            "hit": True,
            "source": "coherence",
            "msg": msg,
            "sharers": list(sharers),
        }

    def _handle_write(self, core_id: int, address: int, value: int) -> Dict[str, Any]:
        invalidated = self.directory.write_request(core_id, address)

        self.memory[address] = value

        ack = CoherenceMessage(
            msg_type=MessageType.ACK,
            src_core=core_id,
            dst_core=core_id,
            address=address,
            value=value,
        )

        return {
            "ack": True,
            "value": value,
            "invalidated": list(invalidated),
            "source": "coherence",
            "msg": ack,
        }