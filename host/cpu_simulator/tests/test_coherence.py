from coherence import Directory, MESICoherenceController
from core.workload import Operation


def test_directory_read_write():
    d = Directory()

    sharers = d.read_request(0, 0x10)
    assert 0 in sharers

    invalidated = d.write_request(1, 0x10)
    assert 0 in invalidated
    assert 1 in d.get(0x10).sharers


def test_mesi_read():
    d = Directory()
    m = MESICoherenceController(d)

    op = Operation.read(address=0x10)

    result = m._handle_read(0, 0x10)

    assert "value" in result
    assert result["hit"] is True


def test_mesi_write_invalidation():
    d = Directory()
    m = MESICoherenceController(d)

    d.read_request(0, 0x20)

    result = m._handle_write(1, 0x20, 99)

    assert 0 in result["invalidated"]
    assert d.get(0x20).owner == 1