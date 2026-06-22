#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#define MAC_MAX_PAYLOAD 256
#define PREAMBLE_BITS 24

// ================= PREAMBLE =================
static const uint8_t PREAMBLE16[] = {
    1,0,1,0,1,0,1,0,
    1,0,1,0,1,0,1,0,
    1,0,0,1,1,0,0,1
};

// ================= GLOBAL TX BUFFER =================
static bool mac_tx_bits[2048];
static uint32_t mac_tx_bits_len = 0;

static uint8_t mac_device_id = 0x01;

// ================= RX =================
typedef struct {
    uint8_t tx;
    uint8_t rx;
    uint8_t next_tx;
    uint32_t payload_size;
    uint8_t payload[MAC_MAX_PAYLOAD];
} mac_frame_t;

static uint8_t mac_rx_bytes[512];
static uint32_t mac_rx_byte_index = 0;

// ================= HELPERS =================
void mac_reset_rx() {
    mac_rx_byte_index = 0;
}

void byte_to_bits(uint8_t byte, uint8_t* out, uint32_t* idx) {
    for (int i = 7; i >= 0; i--) {
        out[(*idx)++] = (byte >> i) & 1;
    }
}

// Convert bits → bytes (what your PHY effectively does)
uint32_t bits_to_bytes(uint8_t* bits, uint32_t bit_len, uint8_t* out_bytes) {
    uint32_t byte_count = 0;
    uint8_t acc = 0;
    uint8_t bit_count = 0;

    for (uint32_t i = 0; i < bit_len; i++) {
        acc = (acc << 1) | bits[i];
        bit_count++;

        if (bit_count == 8) {
            out_bytes[byte_count++] = acc;
            acc = 0;
            bit_count = 0;
        }
    }

    return byte_count;
}




// ================= YOUR RX FUNCTION =================
bool mac_process_byte(uint8_t byte, mac_frame_t* out_frame)
{
    mac_rx_bytes[mac_rx_byte_index++] = byte;

    if (mac_rx_byte_index >= 6) {
        uint32_t payload_size =
            ((uint32_t)mac_rx_bytes[3] << 16) |
            ((uint32_t)mac_rx_bytes[4] << 8)  |
            ((uint32_t)mac_rx_bytes[5]);

        if (payload_size > MAC_MAX_PAYLOAD) {
            printf("ERROR: invalid payload size\n");
            mac_reset_rx();
            return false;
        }

        if (mac_rx_byte_index >= (6 + payload_size)) {

            out_frame->tx = mac_rx_bytes[0];
            out_frame->rx = mac_rx_bytes[1];
            out_frame->next_tx = mac_rx_bytes[2];
            out_frame->payload_size = payload_size;

            memcpy(out_frame->payload,
                   &mac_rx_bytes[6],
                   payload_size);

            mac_reset_rx();
            return true;
        }
    }

    return false;
}

// ================= YOUR TX FUNCTION =================
void mac_build_frame(uint8_t rx,
                     uint8_t next_tx,
                     uint32_t payload_size,
                     uint8_t* payload)
{
    mac_tx_bits_len = 0;

    // 1. PREAMBLE
    for (uint32_t i = 0; i < PREAMBLE_BITS; i++) {
        mac_tx_bits[mac_tx_bits_len++] = PREAMBLE16[i];
    }

    // 2. HEADER
    byte_to_bits(mac_device_id, mac_tx_bits, &mac_tx_bits_len);
    byte_to_bits(rx,            mac_tx_bits, &mac_tx_bits_len);
    byte_to_bits(next_tx,       mac_tx_bits, &mac_tx_bits_len);
    byte_to_bits((payload_size >> 16) & 0xFF, mac_tx_bits, &mac_tx_bits_len);
    byte_to_bits((payload_size >> 8)  & 0xFF, mac_tx_bits, &mac_tx_bits_len);
    byte_to_bits((payload_size)       & 0xFF, mac_tx_bits, &mac_tx_bits_len);

    // 3. PAYLOAD
    for (uint8_t i = 0; i < payload_size; i++) {
        byte_to_bits(payload[i], mac_tx_bits, &mac_tx_bits_len);
    }
}

typedef struct {
    uint8_t data[265];
    uint32_t len;
} packet_t;

#define CUSTOM_BYTE_PATTERN { \
	0x00,0x00,0x1A,0x3E,0x91, \ 
	0x4B,0x6D,0xF0,0x22,0x9A,0xC7,0x11,0xE5, \
	0x3C,0x08,0xB6,0xD1,0x55,0xAF,0x90,0x12, \
	0x6E,0xF3,0x4A,0x81,0xC0,0x39,0x7D,0x2B \
	}

// ================= MAIN TEST =================
int main() {
    uint8_t payload[] = {0xAA, 0xBB, 0xCC};
    uint8_t rx = 0x02;
    uint8_t next_tx = 0x03;
    uint8_t custom_data[] = CUSTOM_BYTE_PATTERN;

    packet_t pkt_out = {0};
    memcpy(pkt_out.data, custom_data, sizeof(custom_data));
    pkt_out.len = sizeof(custom_data);

    mac_frame_t frame;

    printf("=== BUILD FRAME ===\n");
    mac_build_frame(rx, next_tx, pkt_out.len, pkt_out.data);
    printf("payload size = %zu\n", pkt_out.len);
    printf("Total bits: %u\n", mac_tx_bits_len);

    // Convert TX bits → bytes (simulate PHY)
    uint8_t byte_stream[512];
    uint32_t byte_len = bits_to_bytes(mac_tx_bits, mac_tx_bits_len, byte_stream);

    printf("Total bytes: %u\n\n", byte_len);

    // Feed into RX (skip preamble manually!)
    printf("=== FEED RX ===\n");

    // Skip preamble bits → convert to byte index
    uint32_t preamble_bytes = PREAMBLE_BITS / 8;

    for (uint32_t i = preamble_bytes; i < byte_len; i++) {
        printf("Feeding byte: 0x%02X\n", byte_stream[i]);

        if (mac_process_byte(byte_stream[i], &frame)) {
            printf("\n=== FRAME RECEIVED ===\n");
            printf("TX: %u\n", frame.tx);
            printf("RX: %u\n", frame.rx);
            printf("NEXT_TX: %u\n", frame.next_tx);
            printf("Payload size: %u\n", frame.payload_size);

            printf("Payload: ");
            for (uint32_t j = 0; j < frame.payload_size; j++) {
                printf("%02X ", frame.payload[j]);
            }
            printf("\n");
        }
    }

    return 0;
}