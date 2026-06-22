void rx_mode(uint32_t seq)
{
	#ifdef RX_SAMPLE_RATE
	set_sample_rate(RX_SAMPLE_RATE);
	#endif
	#ifdef RX_BASEBAND_FILTER_BW
	set_baseband_filter_bandwidth(RX_BASEBAND_FILTER_BW);
	#endif
	#ifdef CENTRE_FREQ
	set_centre_frequency(CENTRE_FREQ);
	#endif
	#ifdef RX_RF_GAIN
	rx_set_rf_gain(RX_RF_GAIN);
	#endif
	#ifdef RX_IF_GAIN
	rx_set_if_gain(RX_IF_GAIN);
	#endif
	#ifdef RX_BB_GAIN
	rx_set_bb_gain(RX_BB_GAIN);
	#endif
	#ifdef RX_ANTENNA_ENABLE
	set_antenna_enable(RX_ANTENNA_ENABLE);
	#endif

	uint32_t consume_count = 0;
	transceiver_startup(TRANSCEIVER_MODE_RX);
	baseband_streaming_enable(&sgpio_config);

	// Constants matching the transmitter
	uint32_t sample_count_A = 0;
	uint32_t sample_count_B = TX_BIT_SAMPLES / 2;
	uint32_t sample_count; // Synchronized sample count
	uint64_t mag2_sum_A = 0; // Sum of magnitude squared
	uint64_t mag2_sum_B = 0; // Sum of magnitude squared with quarter of phase different
	uint64_t mag2_sum; // Synchronized sum of magnitude squared
	bool current_bit = false;
	uint8_t bit_buffer[RX_BIT_PACKET_SIZE]; // Buffer to store detected bits
	uint32_t bit_buffer_index = 0;
	uint8_t tx_buffer[RX_BIT_PACKET_SIZE]; // Separate buffer for USB transfers
	uint32_t noise_floor = 0;
	
	uint32_t circular_buffer = 0;
	uint32_t synchronization_counter = 0;

	// State Machine 
	typedef enum {
		STATE_IDLE,        // Looking for 10101010 pattern
		STATE_REFINE_SYNC, // Pattern found, now finding the exact peak
		STATE_LOCKED       // Synchronized, reading data bits
	} rx_state_t;

	rx_state_t state = STATE_IDLE;
	uint8_t pattern_shift = 0;
	uint32_t sample_in_bit_counter = 0;

	// Integration variables
	uint64_t sliding_sum = 0;
	uint64_t max_energy_found = 0;
	uint32_t samples_since_max = 0;
	uint32_t energy_window[RX_BIT_SAMPLES] = {0}; // RX_BIT_SAMPLES samples
	// Variables for the Sample-Level Edge Tracker
	uint8_t preamble_window_detector_A = 0;
	uint8_t preamble_window_detector_B = 0;

	while (1) {
		if ((m0_state.m0_count - consume_count) >= BATCH_SAMPLE_SIZE) {
			uint8_t* buffer = &usb_bulk_buffer[consume_count & USB_BULK_BUFFER_MASK];



			for (uint32_t i = 0; i < BATCH_SAMPLE_SIZE; i += 2) {
				int32_t I = (int8_t) buffer[i];
				int32_t Q = (int8_t) buffer[i + 1];
				uint32_t mag2 = I * I + Q * Q;
				mag2_sum += mag2;
				sample_count++;
				mag2_sum_A += mag2;
				sample_count_A++;
				mag2_sum_B += mag2;
				sample_count_B++;

				switch (state) {
					case STATE_IDLE:
						// Whichever triggers first, has detected the first 1 bit correctly and has the right phase!

						// 1. Track edges at the bit level with no synchronization
						if (sample_count_A >= RX_BIT_SAMPLES) {
							
							const uint32_t mag2_avg = mag2_sum_A / RX_BIT_SAMPLES;
							noise_floor = (noise_floor * 15 + mag2_avg) / 16;
							const uint32_t adaptive_threshold = noise_floor + RX_THRESHOLD_MARGIN;
							bool current_bit;
							current_bit = (mag2_avg > adaptive_threshold);

							preamble_window_detector_A = (preamble_window_detector_A << 1) | current_bit;

							// Once we've seen enough transitions (8 bits of 10101010)
							if (preamble_window_detector_A == 0xAA) {
							state = STATE_REFINE_SYNC;
							max_energy_found = 0;
							samples_since_max = 0;
							sample_count = sample_count_A;
							mag2_sum = mag2_sum_A;
							//bits_detected = 0;
							//bit_buffer[bit_buffer_index++] = current_bit;
							} 
							bit_buffer[bit_buffer_index++] = preamble_window_detector_A & 1;
							sample_count_A = 0;
							mag2_sum_A = 0;
						}
					break;

					case STATE_REFINE_SYNC:

						synchronization_counter += 1; // make sure that 8 bits are passed
						circular_buffer = (circular_buffer + 1) % RX_BIT_SAMPLES;

						sliding_sum -= energy_window[circular_buffer];
						energy_window[circular_buffer] = mag2;
						sliding_sum += energy_window[circular_buffer];

						
						// 2. Find the EXACT peak energy center of the NEXT pulse
						if (sliding_sum > max_energy_found) {
							max_energy_found = sliding_sum;
							samples_since_max = 0;
						} else {
							samples_since_max+=1;
						}
						
						//bit_buffer[bit_buffer_index++] = current_bit;
						//bit_buffer[bit_buffer_index++] = 1; //Debug
						if (sample_count >= RX_BIT_SAMPLES) {
							const uint32_t mag2_avg = mag2_sum / RX_BIT_SAMPLES;
							noise_floor = (noise_floor * 15 + mag2_avg) / 16;
							const uint32_t adaptive_threshold = noise_floor + RX_THRESHOLD_MARGIN;
							bool current_bit;
							current_bit = (mag2_avg > adaptive_threshold);
							//bit_buffer[bit_buffer_index++] = current_bit;
							sample_count = 0;
						}

						// After we pass the peak and it drops slightly (50 sample confirm)
						if (samples_since_max > 700 && synchronization_counter > 8 * RX_BIT_SAMPLES) {
							state = STATE_LOCKED;
							// SYNC OFFSET: We are 'samples_since_max' past the peak.
							// We want our next bit window to start exactly half a bit after the peak.
							// Or simply reset sample_count to align to this peak center.
							sample_count =samples_since_max % 1000; 
							mag2_sum = 0;
							//bit_buffer_index = 0;
						}
					break;

					case STATE_LOCKED:
					
						if (sample_count >= RX_BIT_SAMPLES) {
							
							const uint32_t mag2_avg = mag2_sum / RX_BIT_SAMPLES;
							noise_floor = (noise_floor * 15 + mag2_avg) / 16;
							const uint32_t adaptive_threshold = 3000;
							bool current_bit;
							current_bit = (mag2_avg > adaptive_threshold);
							// High-precision bit decision
							bit_buffer[bit_buffer_index++] = current_bit;
							sample_count = 0;
							mag2_sum = 0;
						}
					break;
				}

				if (bit_buffer_index >= RX_BIT_PACKET_SIZE) {
				memcpy(tx_buffer, bit_buffer, RX_BIT_PACKET_SIZE);
				usb_transfer_schedule_block(
					&usb_endpoint_bulk_in,
					tx_buffer,
					RX_BIT_PACKET_SIZE,
					transceiver_bulk_transfer_complete,
					NULL);
				while (!usb_endpoint_bulk_in.transfer_complete) {
					__asm__("nop");
				}
				bit_buffer_index = 0;
			}

			}
		consume_count += BATCH_SAMPLE_SIZE;
		m0_state.m4_count += BATCH_SAMPLE_SIZE;
		}
	}
	transceiver_shutdown();
}
#endif




void rx_signal_process(uint32_t usb_count)
{
#define N_BITS_PER_UNIT   8
#define N_SAMPLES_PER_BIT 1000
#define GLITCH_TOLERANCE  50
	static uint32_t sample_count = 0;
	static bool clean_bit = 0; // currently accepted
	static uint32_t glitch_count = 0;
	static bool bit_buffer[1024];
	static uint32_t bit_buffer_index = 0;

	for (uint32_t i = 0; i < USB_TRANSFER_SIZE; i += 2) {
		const uint8_t* const buffer =
			&usb_bulk_buffer[usb_count & USB_BULK_BUFFER_MASK];
		const float I = _rx_lut[buffer[i]];
		const float Q = _rx_lut[buffer[i + 1]];
		// uart_printf("I/Q Data: I=%f Q=%f\n", I, Q);

		const float mag = sqrt(I * I + Q * Q);
		const bool raw_bit = ({ // bits received (with noise)
			// threshold logic from GNU radio
			static bool thres_last_bit = 0; // < static variable
			const float thres_low = 0.1;
			const float thres_high = 0.5;
			if (mag < thres_low) {
				thres_last_bit = 0;
			} else if (mag > thres_high) {
				thres_last_bit = 1;
			}
			thres_last_bit;
		});

		// glitch filtering (tolerate some noise but flip bit if it exceeds the threshold)
		if (raw_bit != clean_bit) {
			glitch_count++;
			if (glitch_count >= GLITCH_TOLERANCE) {
				clean_bit = raw_bit; // flip bit
				glitch_count = 0;
				// sample count realignment
				sample_count = GLITCH_TOLERANCE;
			} else {
				// uart_printf(
				// 	"Glitch: raw_bit=%d clean_bit=%d glitch_count=%u\n",
				// 	raw_bit,
				// 	clean_bit,
				// 	glitch_count);
			}
		} else {
			glitch_count = 0;
		}

		// centre sampling
		sample_count++;
		if (sample_count == N_SAMPLES_PER_BIT / 2) {
			bit_buffer[bit_buffer_index++] = clean_bit;
			if (bit_buffer_index >= N_BITS_PER_UNIT) {
				// Process a full unit of bits
				uint8_t byte = 0;
				// uart_printf("got byte: ");
				for (int i = 0; i < N_BITS_PER_UNIT; i++) {
					// uart_printf(
					// 	"bit_buffer[%d] = %d\n",
					// 	i,
					// 	bit_buffer[i]);
					byte |= (bit_buffer[i] << (7 - i));
					uart_printf("%d", bit_buffer[i]);
				}
				// uart_printf("Sending byte: 0x%02x\n", byte);
				uart_printf("\n");
				bit_buffer_index = 0;
			}
		}
		// reset
		if (sample_count >= N_SAMPLES_PER_BIT) {
			sample_count = 0;
		}
	}
}