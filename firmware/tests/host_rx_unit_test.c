#include <stdint.h>
#include <string.h>
#include <stdbool.h>

// Minimal protocol definitions
#define MAX_PAYLOAD_BYTES 64

typedef enum __attribute__((packed)) {
  OP_POLL     = 0x01,
  OP_READY    = 0x02,
  OP_REQ_SLOT = 0x08,
  OP_GRANT    = 0x09,
  OP_DONE     = 0x0A,
  OP_DATA     = 0x10,
  OP_PAUSE    = 0x20,
  OP_RESUME   = 0x21,
} opcode_t;

typedef struct packet_sdr_t {
  opcode_t opcode;
  uint8_t len;
  uint8_t payload[MAX_PAYLOAD_BYTES];
} packet_sdr_t;

// Bridge stub
typedef struct sdr_ctrl_bridge sdr_ctrl_bridge_t;
static bool sdr_ctrl_bridge_handle_fpga_pkt(sdr_ctrl_bridge_t* b, const packet_sdr_t* p) { (void)b; (void)p; return true; }

// USB scheduling stub
void usb_transfer_schedule_block(void* endpoint, void* buf, unsigned int len, void (*cb)(void*, unsigned int), void* user_data) {
    (void)endpoint; (void)buf; (void)len; (void)cb; (void)user_data;
}

void* usb_endpoint_bulk_out = (void*)1;

// The code under test (copied from usb_api_transceiver.c)
#define HOST_RX_BUF_SIZE 256
static uint8_t host_rx_buf[HOST_RX_BUF_SIZE];

static void host_bulk_out_complete(void* user_data, unsigned int bytes_transferred)
{
    sdr_ctrl_bridge_t* bridge = (sdr_ctrl_bridge_t*) user_data;
    uint8_t* buf = host_rx_buf;
    unsigned int pos = 0;

    while ((pos + 2) <= bytes_transferred) {
        uint8_t opcode = buf[pos];
        uint8_t len = buf[pos + 1];

        if (len > MAX_PAYLOAD_BYTES) {
            // Invalid length; resync by skipping one byte
            pos += 1;
            continue;
        }

        if ((pos + 2 + len) > bytes_transferred) {
            // Partial frame at end; stop and wait for next transfer
            break;
        }

        packet_sdr_t pkt;
        pkt.opcode = (opcode_t) opcode;
        pkt.len = len;
        if (len) {
            memcpy(pkt.payload, &buf[pos + 2], len);
        }

        (void) sdr_ctrl_bridge_handle_fpga_pkt(bridge, &pkt);

        pos += 2 + len;
    }

    // Re-prime another OUT read
    usb_transfer_schedule_block(&usb_endpoint_bulk_out, host_rx_buf, sizeof(host_rx_buf), host_bulk_out_complete, bridge);
}

void usb_api_transceiver_start_host_receive(sdr_ctrl_bridge_t* bridge)
{
    usb_transfer_schedule_block(&usb_endpoint_bulk_out, host_rx_buf, sizeof(host_rx_buf), host_bulk_out_complete, bridge);
}

int main(void) {
    // sanity: call start
    usb_api_transceiver_start_host_receive(NULL);
    return 0;
}
