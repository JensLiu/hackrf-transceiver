#!/usr/bin/env python3
# Build: pip install pyusb
# Run:   python3 host_ctrl.py [device_index]

import sys
import usb.core
import usb.util

VENDOR_ID   = 0x1d50
PRODUCT_ID  = 0x6089
IFACE       = 0
EP_BULK_OUT = 0x02
EP_BULK_IN  = 0x81
TIMEOUT_MS  = 1500000  # microseconds for pyusb (matches 1500000 in C)
MAX_FRAME   = 128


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


def print_hex(prefix, data):
    print(prefix + " ".join(f"{b:02X}" for b in data))


def main():
    dev_index = int(sys.argv[1]) if len(sys.argv) > 1 else 0

    try:
        dev = open_hackrf(dev_index)
    except Exception as e:
        print(f"Failed to open HackRF: {e}", file=sys.stderr)
        sys.exit(1)

    # Handshake: send OP_POLL (0x01, len=0)
    poll_frame = bytes([0x01, 0x00])
    try:
        bulk_write(dev, poll_frame)
    except Exception as e:
        print(f"Failed to send OP_POLL: {e}", file=sys.stderr)
        sys.exit(1)
    print_hex("TX poll1: ", poll_frame)

    rx = bulk_read(dev, 2)
    print(f"Response ready frame len={len(rx)} {rx[0]:02x} {rx[1]:02x}")

    i = 0
    saved_payload = b""

    while True:
        i += 1
        rx = bulk_read(dev, 258)
        print(f"read {i}, len={len(rx)} {rx[0]:02x} {rx[1]:02x}")

        if rx[0] == 0x10:
            payload_size = rx[1]
            saved_payload = rx[2 : 2 + payload_size]
            print_hex("Payload: ", saved_payload)

        if rx[0] == 0x08:
            if dev_index == 0 and i == 1:
                data_frame = bytes([0x10, 0x06, 0x9B, 0x8D, 0xD2, 0xCE, 0x58, 0xB9])
            elif len(saved_payload) == 0:
                data_frame = bytes([0x10, 0x00, 0, 0, 0, 0, 0, 0])
            else:
                incremented = bytes((b + 1) & 0xFF for b in saved_payload)
                data_frame = bytes([0x10, len(saved_payload)]) + incremented

            print("Received OP_REQ_SLOT, sending OP_DATA with payload", file=sys.stderr)
            try:
                bulk_write(dev, data_frame)
            except Exception as e:
                print(f"Failed to send OP_DATA: {e}", file=sys.stderr)
                sys.exit(1)


if __name__ == "__main__":
    main()
