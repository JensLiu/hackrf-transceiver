from metrics import LatencyTracker, ThroughputTracker


def test_latency_tracker():
    lt = LatencyTracker()

    lt.start(0, 0x10)
    lt.end(0, 0x10)

    assert len(lt.completed) == 1
    assert lt.average_latency() >= 0


def test_throughput_tracker():
    t = ThroughputTracker()

    t.record(5)
    t.record(5)

    assert t.ops_per_second() > 0