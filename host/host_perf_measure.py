#!/usr/bin/env python3
# Build: pip install pyusb
# Run (measurer, node 0):  python3 host_perf_measure.py 0 --count 50 --repeats 10 --output run0
# Run (echo node, node 1): python3 host_perf_measure.py 1
#
# Performance measurement variant of host_ctrl.py. Node 0 sends sequenced
# test payloads around the token ring and measures round-trip latency,
# bit-error rate and throughput from the echoed reply. Node 1 (or any other
# index) just echoes back whatever it receives, incremented by one per byte,
# exactly like host_ctrl.py.
#
# Node 0 repeats the full --count-packet measurement --repeats times in a
# single process invocation, and writes:
#   <output>_detail.csv   one row per packet, tagged with its run number
#   <output>_summary.csv  one row per run with aggregated stats

import argparse
import csv
import sys
import time

import usb.core
import usb.util

VENDOR_ID   = 0x1d50
PRODUCT_ID  = 0x6089
IFACE       = 0
EP_BULK_OUT = 0x02
EP_BULK_IN  = 0x81
TIMEOUT_MS  = 1500000  # matches host_ctrl.py / firmware blocking behaviour

OP_READY    = 0x02
OP_REQ_SLOT = 0x08
OP_DATA     = 0x10

PACKET_TIMEOUT_S = 30.0  # how long to wait for a round trip before declaring it lost


def open_hackrf(wanted_index):
    devices = list(usb.core.find(idVendor=VENDOR_ID, idProduct=PRODUCT_ID, find_all=True))
    if not devices or wanted_index >= len(devices):
        raise RuntimeError(f"HackRF device index {wanted_index} not found")
    dev = devices[wanted_index]
    dev.set_configuration()
    try:
        if dev.is_kernel_driver_active(IFACE):
            dev.detach_kernel_driver(IFACE)
    except usb.core.USBError:
        pass
    usb.util.claim_interface(dev, IFACE)
    return dev


def bulk_write(dev, data):
    tx = dev.write(EP_BULK_OUT, data, TIMEOUT_MS)
    if tx != len(data):
        raise RuntimeError("bulk_write: short write")


def bulk_read(dev, length):
    return bytes(dev.read(EP_BULK_IN, length, TIMEOUT_MS))


def handshake(dev):
    bulk_write(dev, bytes([0x01, 0x00]))  # OP_POLL
    rx = bulk_read(dev, 2)
    print(f"Response ready frame len={len(rx)} {rx[0]:02x} {rx[1]:02x}")


def make_payload(seq: int, size: int) -> bytes:
    return bytes(((seq + i) & 0xFF) for i in range(size))


def count_bit_errors(a: bytes, b: bytes) -> int:
    return sum(bin(x ^ y).count("1") for x, y in zip(a, b))


def run_echo(dev) -> None:
    """Plain ring participant: echo back received payload incremented by 1/byte."""
    saved_payload = b""
    while True:
        rx = bulk_read(dev, 258)
        if rx[0] == OP_DATA:
            payload_size = rx[1]
            saved_payload = rx[2 : 2 + payload_size]
        elif rx[0] == OP_REQ_SLOT:
            if len(saved_payload) == 0:
                data_frame = bytes([OP_DATA, 0])
            else:
                incremented = bytes((b + 1) & 0xFF for b in saved_payload)
                data_frame = bytes([OP_DATA, len(saved_payload)]) + incremented
            bulk_write(dev, data_frame)


def run_measurer(dev, packet_count: int, payload_size: int):
    """Run one measurement of `packet_count` packets. Returns (results, sent, lost, total_time_s)."""
    results = []

    current_seq = 0
    pending_seq = None
    pending_payload = None
    pending_send_time = None

    sent = 0
    lost = 0
    run_start = time.monotonic()

    def finalize_loss():
        nonlocal pending_seq, pending_payload, pending_send_time, lost
        results.append({
            "seq": pending_seq,
            "send_time": pending_send_time,
            "recv_time": None,
            "rtt_ms": None,
            "payload_bytes": len(pending_payload),
            "bit_errors": None,
            "total_bits": len(pending_payload) * 8,
            "ber": None,
            "throughput_bps": None,
            "lost": True,
        })
        lost += 1
        pending_seq = None
        pending_payload = None
        pending_send_time = None

    try:
        while sent < packet_count or pending_payload is not None:
            if pending_payload is not None and time.monotonic() - pending_send_time > PACKET_TIMEOUT_S:
                finalize_loss()

            rx = bulk_read(dev, 258)

            if rx[0] == OP_DATA:
                payload_size_rx = rx[1]
                data = rx[2 : 2 + payload_size_rx]

                if pending_payload is not None and len(data) == len(pending_payload):
                    decremented = bytes((b - 1) & 0xFF for b in data)

                    # Reject stale/late echoes from an earlier (already
                    # timed-out) packet: they can have the same length and
                    # would otherwise be wrongly matched to this pending one.
                    if decremented[0] != (pending_seq & 0xFF):
                        continue

                    now = time.monotonic()
                    bit_errors = count_bit_errors(decremented, pending_payload)
                    total_bits = len(pending_payload) * 8
                    rtt = now - pending_send_time

                    results.append({
                        "seq": pending_seq,
                        "send_time": pending_send_time,
                        "recv_time": now,
                        "rtt_ms": rtt * 1000.0,
                        "payload_bytes": len(pending_payload),
                        "bit_errors": bit_errors,
                        "total_bits": total_bits,
                        "ber": bit_errors / total_bits,
                        "throughput_bps": (len(pending_payload) * 8) / rtt if rtt > 0 else None,
                        "lost": False,
                    })

                    pending_seq = None
                    pending_payload = None
                    pending_send_time = None

            elif rx[0] == OP_REQ_SLOT:
                if pending_payload is None:
                    payload = make_payload(current_seq, payload_size)
                    data_frame = bytes([OP_DATA, len(payload)]) + payload
                    bulk_write(dev, data_frame)

                    pending_seq = current_seq
                    pending_payload = payload
                    pending_send_time = time.monotonic()
                    current_seq = (current_seq + 1) & 0xFF
                    sent += 1
                else:
                    # previous round trip still in flight: resend the SAME
                    # pending payload rather than a blank frame, so an extra
                    # OP_REQ_SLOT never clobbers data that hasn't gone out yet
                    data_frame = bytes([OP_DATA, len(pending_payload)]) + pending_payload
                    bulk_write(dev, data_frame)

    except KeyboardInterrupt:
        print("Interrupted, saving results so far...")

    if pending_payload is not None:
        finalize_loss()

    total_time_s = time.monotonic() - run_start

    return results, sent, lost, total_time_s


def run_experiment(dev, repeats: int, packet_count: int, payload_size: int, detail_csv_path: str, summary_csv_path: str) -> None:
    all_rows = []
    run_summaries = []

    for run_idx in range(1, repeats + 1):
        print(f"\n--- Run {run_idx}/{repeats} ---")
        results, sent, lost, total_time_s = run_measurer(dev, packet_count, payload_size)

        for row in results:
            row_with_run = {"run": run_idx, **row}
            all_rows.append(row_with_run)

        succeeded = [r for r in results if not r["lost"]]
        summary = {
            "run": run_idx,
            "sent": sent,
            "succeeded": len(succeeded),
            "lost": lost,
            "loss_rate": lost / sent if sent else None,
            "total_time_s": total_time_s,
            "avg_rtt_ms": sum(r["rtt_ms"] for r in succeeded) / len(succeeded) if succeeded else None,
            "avg_ber": sum(r["ber"] for r in succeeded) / len(succeeded) if succeeded else None,
            "avg_throughput_bps": sum(r["throughput_bps"] for r in succeeded) / len(succeeded) if succeeded else None,
        }
        run_summaries.append(summary)
        print_summary(results, sent, lost, total_time_s)

    write_detail_csv(detail_csv_path, all_rows)
    write_summary_csv(summary_csv_path, run_summaries)
    print_overall_summary(run_summaries)


def write_detail_csv(path: str, rows) -> None:
    fieldnames = [
        "run", "seq", "send_time", "recv_time", "rtt_ms", "payload_bytes",
        "bit_errors", "total_bits", "ber", "throughput_bps", "lost",
    ]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)
    print(f"Saved {len(rows)} packet rows to {path}")


def write_summary_csv(path: str, run_summaries) -> None:
    fieldnames = [
        "run", "sent", "succeeded", "lost", "loss_rate", "total_time_s",
        "avg_rtt_ms", "avg_ber", "avg_throughput_bps",
    ]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in run_summaries:
            writer.writerow(row)
    print(f"Saved {len(run_summaries)} run summaries to {path}")


def print_summary(results, sent: int, lost: int, total_time_s: float) -> None:
    succeeded = [r for r in results if not r["lost"]]

    print("\n=== Summary ===")
    print(f"Packets sent:      {sent}")
    print(f"Packets succeeded: {len(succeeded)}")
    print(f"Packets lost:      {lost}")
    if sent:
        print(f"Packet loss rate:  {lost / sent:.4%}")
    print(f"Total run time:    {total_time_s:.2f} s")

    if succeeded:
        rtts = [r["rtt_ms"] for r in succeeded]
        bers = [r["ber"] for r in succeeded]
        throughputs = [r["throughput_bps"] for r in succeeded]

        print(f"Latency (ms):      avg={sum(rtts)/len(rtts):.2f} min={min(rtts):.2f} max={max(rtts):.2f}")
        print(f"BER:               avg={sum(bers)/len(bers):.6f} max={max(bers):.6f}")
        print(f"Throughput (bps):  avg={sum(throughputs)/len(throughputs):.2f}")


def print_overall_summary(run_summaries) -> None:
    valid = [r for r in run_summaries if r["succeeded"] > 0]

    print("\n=== Overall (across all runs) ===")
    print(f"Runs:              {len(run_summaries)}")
    total_sent = sum(r["sent"] for r in run_summaries)
    total_lost = sum(r["lost"] for r in run_summaries)
    print(f"Total packets sent:   {total_sent}")
    print(f"Total packets lost:   {total_lost}")
    if total_sent:
        print(f"Overall loss rate:    {total_lost / total_sent:.4%}")

    if valid:
        rtts = [r["avg_rtt_ms"] for r in valid]
        bers = [r["avg_ber"] for r in valid]
        throughputs = [r["avg_throughput_bps"] for r in valid]
        times = [r["total_time_s"] for r in run_summaries]

        print(f"Latency (ms):      mean of run-avgs={sum(rtts)/len(rtts):.2f}")
        print(f"BER:               mean of run-avgs={sum(bers)/len(bers):.6f}")
        print(f"Throughput (bps):  mean of run-avgs={sum(throughputs)/len(throughputs):.2f}")
        print(f"Run time (s):      avg={sum(times)/len(times):.2f} min={min(times):.2f} max={max(times):.2f}")


def main():
    parser = argparse.ArgumentParser(description="HackRF token-ring performance measurement")
    parser.add_argument("device_index", type=int, nargs="?", default=0)
    parser.add_argument("--count", type=int, default=10, help="number of test packets to send per run (measurer only)")
    parser.add_argument("--repeats", type=int, default=10, help="number of repeated runs (measurer only)")
    parser.add_argument("--payload-size", type=int, default=100, help="test payload size in bytes (measurer only)")
    parser.add_argument("--output", type=str, default=None, help="base path for CSV output (measurer only); writes <base>_detail.csv and <base>_summary.csv")
    args = parser.parse_args()

    try:
        dev = open_hackrf(args.device_index)
    except Exception as e:
        print(f"Failed to open HackRF: {e}", file=sys.stderr)
        sys.exit(1)

    handshake(dev)

    if args.device_index == 0:
        base = args.output or f"perf_{int(time.time())}"
        detail_csv_path = f"{base}_detail.csv"
        summary_csv_path = f"{base}_summary.csv"
        run_experiment(dev, args.repeats, args.count, args.payload_size, detail_csv_path, summary_csv_path)
    else:
        run_echo(dev)


if __name__ == "__main__":
    main()
