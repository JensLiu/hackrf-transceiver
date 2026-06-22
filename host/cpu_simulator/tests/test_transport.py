from transport.packet import Packet, PacketType


def test_packet_serialization():
    pkt = Packet(
        pkt_type=PacketType.WRITE_REQ,
        src=1,
        dst=2,
        address=0x1234,
        value=99
    )

    data = pkt.to_bytes()
    pkt2 = Packet.from_bytes(data)

    assert pkt.src == pkt2.src
    assert pkt.dst == pkt2.dst
    assert pkt.address == pkt2.address
    assert pkt.value == pkt2.value