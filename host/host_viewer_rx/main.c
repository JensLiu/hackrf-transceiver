#include <stdio.h>
#include <stdlib.h>
#include <stdint.h> // Required for uint32_t
#include <libusb-1.0/libusb.h>

#define VENDOR_ID   0x1d50
#define PRODUCT_ID  0x6089
#define TIMEOUT_MS  1024

// --- TOGGLE MODE HERE ---
// Set to 0 for uint8_t (original), Set to 1 for uint32_t
#define MODE_UINT32 0 

#if MODE_UINT32
    #define PACKET_COUNT 32              // Number of elements
    #define PACKET_SIZE (PACKET_COUNT * 4) // Total bytes (128)
    typedef uint32_t data_t;
    const char* format_str = "%u";       // Format for unsigned 32-bit
#else
    #define PACKET_COUNT 1
    #define PACKET_SIZE PACKET_COUNT
    typedef uint8_t data_t;
    const char* format_str = "%d";       // Original format
#endif

int main() {
    libusb_context *ctx = NULL;
    libusb_device_handle *dev_handle = NULL;

    if (libusb_init(&ctx) < 0) return 1;
/* 
    dev_handle = libusb_open_device_with_vid_pid(ctx, VENDOR_ID, PRODUCT_ID);
    if (!dev_handle) {
        fprintf(stderr, "HackRF One not found\n");
        libusb_exit(ctx);
        return 1;
    }
 */

    libusb_device **list;
    ssize_t count = libusb_get_device_list(ctx, &list);
    
    int found_index = 0;
    
    for (ssize_t i = 0; i < count; i++) {
        struct libusb_device_descriptor desc;
        libusb_get_device_descriptor(list[i], &desc);
        
        if (desc.idVendor == 0x1d50 && desc.idProduct == 0x6089) {
            fprintf(stderr, "HackRF One found\n");
            if (found_index == 0) {  // <-- FIRST ONE
                libusb_open(list[i], &dev_handle);
                fprintf(stderr, "HackRF One opened\n");
                break;
            }
    
            found_index++;
        }
    }
    if (!dev_handle) {
        fprintf(stderr, "HackRF One not found\n");
        libusb_exit(ctx);
        return 1;
    }

    if (libusb_claim_interface(dev_handle, 0) != 0) {
        fprintf(stderr, "Cannot claim interface 0\n");
        libusb_close(dev_handle);
        libusb_exit(ctx);
        return 1;
    }

/* 
    printf("Draining stale kernel buffers...\n");
    unsigned char discard_buf[512];
    int actual_discarded;
    int total_purged = 0;

    // Read with a very short timeout until the pipe is bone-dry
    while (libusb_bulk_transfer(dev_handle, 0x81, discard_buf, sizeof(discard_buf), &actual_discarded, 5) == 0) {
        if (actual_discarded == 0) break;
        total_purged += actual_discarded;
    }
    printf("Successfully purged %d bytes of stale data from the OS.\n", total_purged);
 */
    FILE *fp = fopen("detected_bits3.txt", "w");
    if (!fp) {
        perror("Failed to open file");
        return 1;
    }

    // Use the generic type defined in the pre-processor block
    data_t buffer[PACKET_COUNT];
    int transferred;

    printf("=== Recording in %s mode ===\n", MODE_UINT32 ? "uint32" : "uint8");

    while (1) {
        // Note: libusb_bulk_transfer always expects length in BYTES
        int r = libusb_bulk_transfer(dev_handle, 0x81, (unsigned char*)buffer, PACKET_SIZE, &transferred, TIMEOUT_MS);
        if (r == 0 && transferred > 0) {
            // Calculate how many actual elements were received
            int elements_received = transferred / sizeof(data_t);

            uint8_t *bytes = (uint8_t*)buffer;


            for (int i = 0; i < transferred; i++) {
                fprintf(fp, "0x%02X ", bytes[i]);
            }
            
/*             
            // Original bit printing
            for (int i = 0; i < transferred; i++) {
                uint8_t byte = bytes[i];
                fputc(byte ? '1' : '0', fp);
            }
 */

/*             // Original bit printing
            for (int i = 0; i < transferred; i++) {
                uint8_t byte = bytes[i];
            
                for (int b = 7; b >= 0; b--) {
                    uint8_t bit = (byte >> b) & 1;
                    fputc(bit ? '1' : '0', fp);
                }
            } */
            
            fflush(fp); 
        } 
        else if (r == LIBUSB_ERROR_TIMEOUT) {
            continue;
        }
        else {
            fprintf(stderr, "\nUSB read error: %d\n", r);
            break; 
        }
    }

    fclose(fp);
    libusb_release_interface(dev_handle, 0);
    libusb_close(dev_handle);
    libusb_exit(ctx);

    return 0;
}