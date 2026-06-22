#!/usr/bin/env python3
# Build: pip install pyusb
# Run (measurer, node 0):  python3 host_ring_time.py 0 --count 50 --repeats 10 --output ring0
# Run (echo node, node 1): python3 host_ring_time.py 1
#
# Ring-time measurement variant of host_perf_measure.py. Instead of measuring
# round-trip latency of a verified payload, this measures how long it takes
# SDR1 to regain access to the medium after handing the token to SDR2 — i.e.
# the time between two consecutive OP_REQ_SLOT events on the SAME device.
#
# This needs no firmware/UART timestamps at all: every time the firmware
# wants to transmit, it asks its host for data via OP_REQ_SLOT. The gap
# between this OP_REQ_SLOT and the next one already covers the rest of this
# node's own transmission, the other node's full receive+reply cycle, and
# this node receiving that reply — i.e. exactly one full ring rotation. The
# host's own wall clock (time.monotonic()) is all that's needed to time it.
#
# Node 0 repeats the full --count-cycle measurement --repeats times in a
# single process invocation, and writes:
#   <output>_detail.csv   one row per ring cycle, tagged with its run number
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
TIMEOUT_MS  = 1500000  # matches host_perf_measure.py / firmware blocking behaviour

OP_READY    = 0x02
OP_REQ_SLOT = 0x08
OP_DATA     = 0x10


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


def run_ring_time_measurer(dev, cycle_count: int, payload_size: int):
    """Measure `cycle_count` ring-rotation times. Returns (results, total_time_s)."""
    results = []

    seq = 0
    last_req_slot_time = None
    run_start = time.monotonic()

    try:
        while len(results) < cycle_count:
            rx = bulk_read(dev, 258)

            if rx[0] == OP_REQ_SLOT:
                now = time.monotonic()

                if last_req_slot_time is not None:
                    ring_time_s = now - last_req_slot_time
                    results.append({
                        "cycle": len(results) + 1,
                        "req_slot_time": now,
                        "ring_time_ms": ring_time_s * 1000.0,
                    })

                last_req_slot_time = now

                # keep the ring alive with a fresh payload every turn
                payload = make_payload(seq, payload_size)
                bulk_write(dev, bytes([OP_DATA, len(payload)]) + payload)
                seq = (seq + 1) & 0xFF

            elif rx[0] == OP_DATA:
                pass  # received payload isn't needed for ring-time measurement

    except KeyboardInterrupt:
        print("Interrupted, saving results so far...")

    total_time_s = time.monotonic() - run_start

    return results, total_time_s


def run_experiment(dev, repeats: int, cycle_count: int, payload_size: int, detail_csv_path: str, summary_csv_path: str) -> None:
    all_rows = []
    run_summaries = []

    for run_idx in range(1, repeats + 1):
        print(f"\n--- Run {run_idx}/{repeats} ---")
        results, total_time_s = run_ring_time_measurer(dev, cycle_count, payload_size)

        for row in results:
            row_with_run = {"run": run_idx, **row}
            all_rows.append(row_with_run)

        ring_times = [r["ring_time_ms"] for r in results]
        summary = {
            "run": run_idx,
            "cycles": len(results),
            "total_time_s": total_time_s,
            "avg_ring_time_ms": sum(ring_times) / len(ring_times) if ring_times else None,
            "min_ring_time_ms": min(ring_times) if ring_times else None,
            "max_ring_time_ms": max(ring_times) if ring_times else None,
        }
        run_summaries.append(summary)
        print_summary(results, total_time_s)

    write_detail_csv(detail_csv_path, all_rows)
    write_summary_csv(summary_csv_path, run_summaries)
    print_overall_summary(run_summaries)


def write_detail_csv(path: str, rows) -> None:
    fieldnames = ["run", "cycle", "req_slot_time", "ring_time_ms"]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)
    print(f"Saved {len(rows)} ring-cycle rows to {path}")


def write_summary_csv(path: str, run_summaries) -> None:
    fieldnames = ["run", "cycles", "total_time_s", "avg_ring_time_ms", "min_ring_time_ms", "max_ring_time_ms"]
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in run_summaries:
            writer.writerow(row)
    print(f"Saved {len(run_summaries)} run summaries to {path}")


def print_summary(results, total_time_s: float) -> None:
    print("\n=== Summary ===")
    print(f"Ring cycles measured: {len(results)}")
    print(f"Total run time:       {total_time_s:.2f} s")

    if results:
        ring_times = [r["ring_time_ms"] for r in results]
        print(f"Ring time (ms):       avg={sum(ring_times)/len(ring_times):.2f} min={min(ring_times):.2f} max={max(ring_times):.2f}")


def print_overall_summary(run_summaries) -> None:
    valid = [r for r in run_summaries if r["cycles"] > 0]

    print("\n=== Overall (across all runs) ===")
    print(f"Runs:                {len(run_summaries)}")
    total_cycles = sum(r["cycles"] for r in run_summaries)
    print(f"Total ring cycles:   {total_cycles}")

    if valid:
        avgs = [r["avg_ring_time_ms"] for r in valid]
        mins = [r["min_ring_time_ms"] for r in valid]
        maxs = [r["max_ring_time_ms"] for r in valid]
        times = [r["total_time_s"] for r in run_summaries]

        print(f"Ring time (ms):      mean of run-avgs={sum(avgs)/len(avgs):.2f} min-of-mins={min(mins):.2f} max-of-maxs={max(maxs):.2f}")
        print(f"Run time (s):        avg={sum(times)/len(times):.2f} min={min(times):.2f} max={max(times):.2f}")


def main():
    parser = argparse.ArgumentParser(description="HackRF token-ring rotation time measurement")
    parser.add_argument("device_index", type=int, nargs="?", default=0)
    parser.add_argument("--count", type=int, default=10, help="number of ring cycles to measure per run (measurer only)")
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
        base = args.output or f"ring_{int(time.time())}"
        detail_csv_path = f"{base}_detail.csv"
        summary_csv_path = f"{base}_summary.csv"
        run_experiment(dev, args.repeats, args.count, args.payload_size, detail_csv_path, summary_csv_path)
    else:
        run_echo(dev)


if __name__ == "__main__":
    main()