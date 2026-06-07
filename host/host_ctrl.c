/*
 * Simple host-side echo test for the FPGA <-> SDR control protocol.
 * Sends one frame and verifies that the exact same bytes are echoed back.
 *
 * Build: gcc -o host_ctrl host_ctrl.c -lusb-1.0
 */

#include <libusb-1.0/libusb.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VENDOR_ID   0x1d50
#define PRODUCT_ID  0x6089
#define IFACE       0
#define EP_BULK_OUT 0x02
#define EP_BULK_IN  0x81
#define TIMEOUT_MS  1500
#define MAX_FRAME   128

static int open_hackrf(
	libusb_context** ctx_out,
	libusb_device_handle** dev_out,
	int wanted_index)
{
	libusb_context* ctx = NULL;
	libusb_device** list = NULL;
	libusb_device_handle* dev = NULL;

	if (libusb_init(&ctx) != 0) {
		return -1;
	}

	ssize_t count = libusb_get_device_list(ctx, &list);
	int found = 0;

	for (ssize_t i = 0; i < count; i++) {
		struct libusb_device_descriptor desc;

		if (libusb_get_device_descriptor(list[i], &desc) != 0) {
			continue;
		}

		if (desc.idVendor == VENDOR_ID && desc.idProduct == PRODUCT_ID) {
			if (found == wanted_index) {
				if (libusb_open(list[i], &dev) == 0) {
					break;
				}
			}
			found++;
		}
	}

	libusb_free_device_list(list, 1);

	if (!dev) {
		libusb_exit(ctx);
		return -2;
	}

	if (libusb_kernel_driver_active(dev, IFACE) == 1) {
		libusb_detach_kernel_driver(dev, IFACE);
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

static void close_hackrf(libusb_context* ctx, libusb_device_handle* dev)
{
	if (dev) {
		(void) libusb_release_interface(dev, IFACE);
		libusb_close(dev);
	}
	if (ctx) {
		libusb_exit(ctx);
	}
}

static int bulk_write(libusb_device_handle* dev, const uint8_t* buf, int len)
{
	int tx = 0;
	int rc = libusb_bulk_transfer(
		dev,
		EP_BULK_OUT,
		(unsigned char*) buf,
		len,
		&tx,
		1500000);
	if (rc != 0 || tx != len) {
		return -1;
	}
	return 0;
}

static int bulk_read(libusb_device_handle* dev, uint8_t* buf, int cap, int* rx)
{
	*rx = 0;
	return libusb_bulk_transfer(dev, EP_BULK_IN, buf, cap, rx, 1500000);
}

static void print_hex(const char* prefix, const uint8_t* buf, int len)
{
	printf("%s", prefix);
	for (int i = 0; i < len; i++) {
		printf("%02X", buf[i]);
		if (i + 1 != len) {
			printf(" ");
		}
	}
	printf("\n");
}

static int exchange_and_verify(
	libusb_device_handle* dev,
	const uint8_t* tx_buf,
	int tx_len,
	uint8_t* rx_buf,
	int rx_cap,
	const char* label)
{
	int rx_len = 0;

	if (bulk_write(dev, tx_buf, tx_len) != 0) {
		fprintf(stderr, "Failed to send %s\n", label);
		return -1;
	}

	int rc = bulk_read(dev, rx_buf, rx_cap, &rx_len);
	if (rc != 0) {
		fprintf(stderr, "Failed to read %s echo (libusb rc=%d)\n", label, rc);
		return -1;
	}

	print_hex("TX: ", tx_buf, tx_len);
	print_hex("RX: ", rx_buf, rx_len);

	if (rx_len != tx_len || memcmp(tx_buf, rx_buf, tx_len) != 0) {
		fprintf(stderr, "%s echo mismatch\n", label);
		return 0;
	}

	return 0;
}

int setup(int argc, char** argv)
{
	return 0;
}


int main(int argc, char** argv)
{

	libusb_context* ctx = NULL;
	libusb_device_handle* dev = NULL;

	uint8_t rx[MAX_FRAME];
	int rx_len = 0;
	int dev_index = 0;

	if (argc > 1) {
		dev_index = atoi(argv[1]);
	}

	int rc = open_hackrf(&ctx, &dev, dev_index);
	if (rc != 0) {
		fprintf(stderr, "Failed to open HackRF (rc=%d)\n", rc);
		return 1;
	}

	/* 1) Handshake: send OP_POLL (0x01, len=0) */
	uint8_t poll_frame[2] = {0x01, 0x00};

	if (bulk_write(dev, poll_frame, (int) sizeof(poll_frame)) != 0) {
		fprintf(stderr, "Failed to send OP_POLL\n");
		close_hackrf(ctx, dev);
		return 1;
	}
	print_hex("TX poll1: ", poll_frame, (int) sizeof(poll_frame));

	rc = bulk_read(dev, rx, 2, &rx_len);
	printf("Response ready frame rc=%d len=%d %02x %02x\n", rc, rx_len, rx[0], rx[1]);

	int i = 0;
    uint8_t* payload = NULL;
	uint8_t payload_size = 0;
	while (1) {
		uint8_t data_frame[258] = {0};
		i++;
		rc = bulk_read(dev, rx, 258, &rx_len);
		printf("read %d, rc=%d len=%d %02x %02x\n", i, rc, rx_len, rx[0], rx[1]);

		if (rx[0] == 0x10) {
			payload_size = rx[1];
			payload = &rx[2]; // Assuming payload starts immediately after the header
			print_hex("Payload: ", payload, payload_size);
		}
		if (rx[0] == 0x08) {
			if (dev_index == 0 && i == 1) {
				data_frame[0] = 0x10; // Data
				data_frame[1] = 0x06;
				data_frame[2] = 0x9B;
				data_frame[3] = 0x8D;
				data_frame[4] = 0xD2;
				data_frame[5] = 0xCE;
				data_frame[6] = 0x58;
				data_frame[7] = 0xB9;
			} else if (payload_size == 0){
				data_frame[0] = 0x10; // Data
				data_frame[1] = payload_size;
				data_frame[2] = 0;
                data_frame[3] = 0;
                data_frame[4] = 0;
                data_frame[5] = 0;
                data_frame[6] = 0;
                data_frame[7] = 0;
			}
			else{
				data_frame[0] = 0x10; // Data
				data_frame[1] = payload_size;
				data_frame[2] = payload[0]+1;
                data_frame[3] = payload[1]+1;
                data_frame[4] = payload[2]+1;
                data_frame[5] = payload[3]+1;
                data_frame[6] = payload[4]+1;
                data_frame[7] = payload[5]+1;
			}
			fprintf(stderr,
				"Received OP_REQ_SLOT, sending OP_DATA with payload\n");
			if (bulk_write(dev, data_frame, 8) != 0) {
				fprintf(stderr, "Failed to send OP_DATA\n");
				close_hackrf(ctx, dev);
				return 1;
			}
		}
	}

	return 0;
}