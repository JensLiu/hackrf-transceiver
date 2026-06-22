#include <libusb-1.0/libusb.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VENDOR_ID 0x1d50
#define PRODUCT_ID 0x6089
#define IFACE 0
#define EP_BULK_OUT 0x02
#define EP_BULK_IN 0x81
#define TIMEOUT_MS 1500
#define MAX_FRAME 66

static int open_hackrf(libusb_context **ctx_out, libusb_device_handle **dev_out) {
    libusb_context *ctx = NULL;
    libusb_device_handle *dev = NULL;

    if (libusb_init(&ctx) != 0) {
        return -1;
    }

    dev = libusb_open_device_with_vid_pid(ctx, VENDOR_ID, PRODUCT_ID);
    if (!dev) {
        libusb_exit(ctx);
        return -2;
    }

    if (libusb_kernel_driver_active(dev, IFACE) == 1) {
        (void)libusb_detach_kernel_driver(dev, IFACE);
    }

    if (libusb_claim_interface(dev, IFACE) != 0) {
        libusb_close(dev);
        libusb_exit(ctx);
        return -3;
    }

    *ctx_out = ctx;
    *dev_out = dev;
    return 0;
}

static void close_hackrf(libusb_context *ctx, libusb_device_handle *dev) {
    if (dev) {
        (void)libusb_release_interface(dev, IFACE);
        libusb_close(dev);
    }
    if (ctx) {
        libusb_exit(ctx);
    }
}

static int bulk_write(libusb_device_handle *dev, const uint8_t *buf, int len) {
    int tx = 0;
    int rc = libusb_bulk_transfer(dev, EP_BULK_OUT, (unsigned char *)buf, len, &tx, TIMEOUT_MS);
    if (rc != 0 || tx != len) {
        return -1;
    }
    return 0;
}

static int bulk_read(libusb_device_handle *dev, uint8_t *buf, int cap, int *rx) {
    *rx = 0;
    int rc = libusb_bulk_transfer(dev, EP_BULK_IN, buf, cap, rx, TIMEOUT_MS);
    return rc;
}

static void print_hex(const char *prefix, const uint8_t *buf, int len) {
    printf("%s", prefix);
    for (int i = 0; i < len; i++) {
        printf("%02X", buf[i]);
        if (i + 1 != len) {
            printf(" ");
        }
    }
    printf("\n");
}

int main(int argc, char **argv) {
    libusb_context *ctx = NULL;
    libusb_device_handle *dev = NULL;
    uint8_t rx[MAX_FRAME] = {0};
    int rx_len = 0;

    int rc = open_hackrf(&ctx, &dev);
    if (rc != 0) {
        fprintf(stderr, "Failed to open HackRF (rc=%d)\n", rc);
        return 1;
    }

    /* Handshake frame: OP_POLL, len=0 */
    const uint8_t poll_frame[2] = {0x01, 0x00};
    if (bulk_write(dev, poll_frame, (int)sizeof(poll_frame)) != 0) {
        fprintf(stderr, "Failed to send OP_POLL\n");
        close_hackrf(ctx, dev);
        return 1;
    }
    print_hex("TX poll: ", poll_frame, (int)sizeof(poll_frame));

    rc = bulk_read(dev, rx, (int)sizeof(rx), &rx_len);
    if (rc != 0) {
        fprintf(stderr, "No reply after OP_POLL (libusb rc=%d)\n", rc);
        close_hackrf(ctx, dev);
        return 1;
    }
    print_hex("RX after poll: ", rx, rx_len);

    /* Optional payload roundtrip test with echo hook enabled. */
    if (argc > 1) {
        const char *msg = argv[1];
        size_t msg_len = strlen(msg);
        if (msg_len > 64) {
            msg_len = 64;
        }

        uint8_t data_frame[MAX_FRAME] = {0};
        data_frame[0] = 0x10; /* OP_DATA */
        data_frame[1] = (uint8_t)msg_len;
        memcpy(&data_frame[2], msg, msg_len);

        if (bulk_write(dev, data_frame, (int)(2 + msg_len)) != 0) {
            fprintf(stderr, "Failed to send OP_DATA\n");
            close_hackrf(ctx, dev);
            return 1;
        }
        print_hex("TX data: ", data_frame, (int)(2 + msg_len));

        rc = bulk_read(dev, rx, (int)sizeof(rx), &rx_len);
        if (rc == 0) {
            print_hex("RX after data: ", rx, rx_len);
        } else {
            fprintf(stderr, "No data echo received (libusb rc=%d). Enable USB_CTRL_TEST_ECHO for payload loopback.\n", rc);
        }
    }

    close_hackrf(ctx, dev);
    return 0;
}
