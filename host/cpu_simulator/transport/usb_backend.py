import usb.core
import usb.util


class USBBackend:
    """
    Low-level USB layer — matches the device-opening logic in host_ctrl.c.
    """

    VENDOR_ID  = 0x1d50
    PRODUCT_ID = 0x6089
    IFACE      = 0
    EP_OUT     = 0x02
    EP_IN      = 0x81
    TIMEOUT_MS = 1500000   # must match firmware timeout

    def __init__(self, device_index: int = 0):
        devices = list(usb.core.find(
            idVendor=self.VENDOR_ID,
            idProduct=self.PRODUCT_ID,
            find_all=True,
        ))
        if not devices or device_index >= len(devices):
            raise RuntimeError(
                f"HackRF device index {device_index} not found "
                f"({len(devices)} device(s) present)"
            )

        self.dev = devices[device_index]
        self.dev.set_configuration()

        try:
            if self.dev.is_kernel_driver_active(self.IFACE):
                self.dev.detach_kernel_driver(self.IFACE)
        except usb.core.USBError:
            pass

        usb.util.claim_interface(self.dev, self.IFACE)

    def write(self, data: bytes) -> int:
        tx = self.dev.write(self.EP_OUT, data, self.TIMEOUT_MS)
        if tx != len(data):
            raise RuntimeError(f"bulk_write: short write ({tx}/{len(data)} bytes)")
        return tx

    def read(self, size: int = 258) -> bytes:
        return bytes(self.dev.read(self.EP_IN, size, self.TIMEOUT_MS))
