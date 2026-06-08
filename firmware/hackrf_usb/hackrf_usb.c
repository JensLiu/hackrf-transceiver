/*
 * Copyright 2012-2022 Great Scott Gadgets <info@greatscottgadgets.com>
 * Copyright 2012 Jared Boone
 * Copyright 2013 Benjamin Vernoux
 *
 * This file is part of HackRF.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

#include <stddef.h>
#include <string.h>
#include <stdio.h>

#include <libopencm3/lpc43xx/ipc.h>
#include <libopencm3/lpc43xx/m4/nvic.h>
#include <libopencm3/lpc43xx/rgu.h>
#include <libopencm3/lpc43xx/timer.h>

#include <streaming.h>

#include "tuning.h"

#include "usb.h"
#include "usb_standard_request.h"

#include <rom_iap.h>
#include "usb_descriptor.h"

#include "custom_config.h"
#include "mac_protocol.h"
#include "usb_device.h"
#include "usb_endpoint.h"
#include "usb_api_board_info.h"
#include "usb_api_cpld.h"
#include "usb_api_register.h"
#include "usb_api_spiflash.h"
#include "usb_api_operacake.h"
#include "usb_api_praline.h"
#include "usb_api_selftest.h"
#include "usb_api_adc.h"
#include "operacake.h"
#include "usb_api_sweep.h"
#include "usb_api_transceiver.h"
#include "usb_api_ui.h"
#include "usb_bulk_buffer.h"
#include "usb_api_m0_state.h"
#include "cpld_xc2c.h"
#include "portapack.h"
#include "hackrf_ui.h"
#include "platform_detect.h"
#include "clkin.h"
#include "fpga.h"
#include "selftest.h"
#include "delay.h"

#include "uart.h"

#include "protocol.h"

/* DWT cycle counter — used for USB receive timeout */
#define SAFE_DEMCR        (*((volatile uint32_t*)0xE000EDFC))
#define SAFE_DWT_CONTROL  (*((volatile uint32_t*)0xE0001000))
#define SAFE_DWT_CYCCNT   (*((volatile uint32_t*)0xE0001004))
#define SAFE_TRCENA       (1U << 24)
#define SAFE_CYCCNTENA    (1U << 0)

extern uint32_t __m0_start__;
extern uint32_t __m0_end__;
extern uint32_t __ram_m0_start__;
extern uint32_t _etext_ram, _text_ram, _etext_rom;

static usb_request_handler_fn vendor_request_handler[] = {
	NULL,
	usb_vendor_request_set_transceiver_mode,
	usb_vendor_request_write_max283x,
	usb_vendor_request_read_max283x,
	usb_vendor_request_write_si5351c,
	usb_vendor_request_read_si5351c,
	usb_vendor_request_set_sample_rate_frac,
	usb_vendor_request_set_baseband_filter_bandwidth,
#ifdef RAD1O
	NULL, // write_rffc5071 not used
	NULL, // read_rffc5071 not used
#else
	usb_vendor_request_write_rffc5071,
	usb_vendor_request_read_rffc5071,
#endif
	usb_vendor_request_erase_spiflash,
	usb_vendor_request_write_spiflash,
	usb_vendor_request_read_spiflash,
	NULL, // used to be write_cpld
	usb_vendor_request_read_board_id,
	usb_vendor_request_read_version_string,
	usb_vendor_request_set_freq,
	usb_vendor_request_set_amp_enable,
	usb_vendor_request_read_partid_serialno,
	usb_vendor_request_set_lna_gain,
	usb_vendor_request_set_vga_gain,
	usb_vendor_request_set_txvga_gain,
	NULL, // was set_if_freq
#if (defined HACKRF_ONE || defined PRALINE)
	usb_vendor_request_set_antenna_enable,
#else
	NULL,
#endif
	usb_vendor_request_set_freq_explicit,
	usb_vendor_request_read_wcid, // USB_WCID_VENDOR_REQ
	usb_vendor_request_init_sweep,
	usb_vendor_request_operacake_get_boards,
	usb_vendor_request_operacake_set_ports,
	usb_vendor_request_set_hw_sync_mode,
	usb_vendor_request_reset,
	usb_vendor_request_operacake_set_ranges,
	usb_vendor_request_set_clkout_enable,
	usb_vendor_request_spiflash_status,
	usb_vendor_request_spiflash_clear_status,
	usb_vendor_request_operacake_gpio_test,
#ifdef HACKRF_ONE
	usb_vendor_request_cpld_checksum,
#else
	NULL,
#endif
	usb_vendor_request_set_ui_enable,
	usb_vendor_request_operacake_set_mode,
	usb_vendor_request_operacake_get_mode,
	usb_vendor_request_operacake_set_dwell_times,
	usb_vendor_request_get_m0_state,
	usb_vendor_request_set_tx_underrun_limit,
	usb_vendor_request_set_rx_overrun_limit,
	usb_vendor_request_get_clkin_status,
	usb_vendor_request_read_board_rev,
	usb_vendor_request_read_supported_platform,
	usb_vendor_request_set_leds,
	usb_vendor_request_user_config_set_bias_t_opts,
#ifdef PRALINE
	usb_vendor_request_write_fpga_reg,
	usb_vendor_request_read_fpga_reg,
	usb_vendor_request_p2_ctrl,
	usb_vendor_request_p1_ctrl,
	usb_vendor_request_set_narrowband_filter,
	usb_vendor_request_set_fpga_bitstream,
	usb_vendor_request_clkin_ctrl,
#else
	NULL,
	NULL,
	NULL,
	NULL,
	NULL,
	NULL,
	NULL,
#endif
	usb_vendor_request_read_selftest,
	usb_vendor_request_adc_read,
	usb_vendor_request_test_rtc_osc,
};

static const uint32_t vendor_request_handler_count =
	sizeof(vendor_request_handler) / sizeof(vendor_request_handler[0]);

usb_request_status_t usb_vendor_request(
	usb_endpoint_t* const endpoint,
	const usb_transfer_stage_t stage)
{
	usb_request_status_t status = USB_REQUEST_STATUS_STALL;

	if (endpoint->setup.request < vendor_request_handler_count) {
		usb_request_handler_fn handler =
			vendor_request_handler[endpoint->setup.request];
		if (handler) {
			status = handler(endpoint, stage);
		}
	}

	return status;
}

const usb_request_handlers_t usb_request_handlers = {
	.standard = usb_standard_request,
	.class = 0,
	.vendor = usb_vendor_request,
	.reserved = 0,
};

void usb_configuration_changed(usb_device_t* const device)
{
	/* Reset transceiver to idle state until other commands are received */
	request_transceiver_mode(TRANSCEIVER_MODE_OFF);
	if (device->configuration->number == 1) {
		// transceiver configuration
		led_on(LED1);
	} else {
		/* Configuration number equal 0 means usb bus reset. */
		led_off(LED1);
	}
	usb_endpoint_init(&usb_endpoint_bulk_in, false);
	usb_endpoint_init(&usb_endpoint_bulk_out, false);
}

void usb_set_descriptor_by_serial_number(void)
{
	iap_cmd_res_t iap_cmd_res;

	/* Read IAP Serial Number Identification */
	iap_cmd_res.cmd_param.command_code = IAP_CMD_READ_SERIAL_NO;
	iap_cmd_call(&iap_cmd_res);

	if (iap_cmd_res.status_res.status_ret == CMD_SUCCESS) {
		usb_descriptor_string_serial_number[0] =
			USB_DESCRIPTOR_STRING_SERIAL_BUF_LEN;
		usb_descriptor_string_serial_number[1] = USB_DESCRIPTOR_TYPE_STRING;

		/* 32 characters of serial number, convert to UTF-16LE */
		for (size_t i = 0; i < USB_DESCRIPTOR_STRING_SERIAL_LEN; i++) {
			const uint_fast8_t nibble =
				(iap_cmd_res.status_res.iap_result[i >> 3] >>
				 (28 - (i & 7) * 4)) &
				0xf;
			const char c =
				(nibble > 9) ? ('a' + nibble - 10) : ('0' + nibble);
			usb_descriptor_string_serial_number[2 + i * 2] = c;
			usb_descriptor_string_serial_number[3 + i * 2] = 0x00;
		}
	} else {
		usb_descriptor_string_serial_number[0] = 2;
		usb_descriptor_string_serial_number[1] = USB_DESCRIPTOR_TYPE_STRING;
	}
}

#ifndef PRALINE
static bool cpld_jtag_sram_load(jtag_t* const jtag)
{
	cpld_jtag_take(jtag);
	cpld_xc2c64a_jtag_sram_write(jtag, &cpld_hackrf_program_sram);
	const bool success = cpld_xc2c64a_jtag_sram_verify(
		jtag,
		&cpld_hackrf_program_sram,
		&cpld_hackrf_verify);
	cpld_jtag_release(jtag);
	return success;
}
#endif

static void m0_rom_to_ram(void)
{
	uint32_t* dest = &__ram_m0_start__;

	// Calculate the base address of ROM
	uint32_t base = (uint32_t) (&_etext_rom - (&_etext_ram - &_text_ram));

	// M0 image location, relative to the start of ROM
	uint32_t src = (uint32_t) &__m0_start__;

	uint32_t len = (uint32_t) &__m0_end__ - (uint32_t) src;
	memcpy(dest, (uint32_t*) (base + src), len);
}

int main(void)
{
	// Copy M0 image from ROM before SPIFI is disabled
	m0_rom_to_ram();

	// This will be cleared if any self-test check fails.
	selftest.report.pass = true;

	detect_hardware_platform();
	pin_shutdown();
	uart_pin_setup(); // < UART
#ifndef RAD1O
	clock_gen_shutdown();
#endif
	delay_us_at_mhz(10000, 96);
	pin_setup();
#ifndef PRALINE
	enable_1v8_power();
	#ifndef RAD1O
	clock_gen_init();
	#endif
#else
	enable_3v3aux_power();
	#if !defined(DFU_MODE) && !defined(RAM_MODE)
	enable_1v2_power();
	enable_rf_power();
	clock_gen_init();
	#endif
#endif
#ifdef HACKRF_ONE
	// Set up mixer before enabling RF power, because its
	// GPO is used to control the antenna bias tee.
	mixer_setup(&mixer);
#endif
#if (defined HACKRF_ONE || defined RAD1O)
	enable_rf_power();
#endif
#ifdef RAD1O
	clock_gen_init();
#endif
	cpu_clock_init();
	uart_setup(); // < UART

	/* Wake the M0 */
	ipc_halt_m0();
	ipc_start_m0((uint32_t) &__ram_m0_start__);

#ifndef PRALINE
	if (!cpld_jtag_sram_load(&jtag_cpld)) {
		halt_and_flash(6000000);
	}
#else
	fpga_image_load(0);
	delay_us_at_mhz(100, 204);
	fpga_spi_selftest();
	fpga_sgpio_selftest();
#endif

#if (defined HACKRF_ONE || defined PRALINE)
	portapack_init();
#endif

#ifndef DFU_MODE
	usb_set_descriptor_by_serial_number();
#endif

	usb_set_configuration_changed_cb(usb_configuration_changed);
	usb_peripheral_reset();

	usb_device_init(0, &usb_device);

	usb_queue_init(&usb_endpoint_control_out_queue);
	usb_queue_init(&usb_endpoint_control_in_queue);
	usb_queue_init(&usb_endpoint_bulk_out_queue);
	usb_queue_init(&usb_endpoint_bulk_in_queue);

	usb_endpoint_init(&usb_endpoint_control_out, false);
	usb_endpoint_init(&usb_endpoint_control_in, true);

	nvic_set_priority(NVIC_USB0_IRQ, 255);

	hackrf_ui()->init();

	usb_run(&usb_device);

	rf_path_init(&rf_path);

#ifndef RAD1O
	rffc5071_lock_test(&mixer);
#endif

#ifdef PRALINE
	fpga_if_xcvr_selftest();
#endif

	uart_printf("HackRF Started\n\r");

	bool operacake_allow_gpio;
	if (hackrf_ui()->operacake_gpio_compatible()) {
		operacake_allow_gpio = true;
	} else {
		operacake_allow_gpio = false;
	}
	operacake_init(operacake_allow_gpio);

	// FIXME: clock detection on r9 only works when calling init twice
	if (detected_platform() == BOARD_ID_HACKRF1_R9) {
		clkin_detect_init();
		clkin_detect_init();
	}

	typedef enum { STATE_RX, STATE_TX } radio_state_t;

	static radio_state_t state = STATE_RX;
	bool RX_data = false;
	state = STATE_RX;
	if (mac_device_id == 0) {
		state = STATE_TX; // ring starter
		led_off(LED2);
		led_on(LED3);
	} else {
		state = STATE_RX; // everyone else listens
		led_on(LED2);
		led_off(LED3);
	}
	bool stop = false;

	packet_t pkt_in = {0};
	packet_t pkt_out = {0};
	mac_frame_t frame = {0};
	uint8_t dst = (mac_device_id + 1) % N;
	static uint8_t custom_data[0];

	usb_transfer_state_t tx_state = {0};
	tx_state.transfer_done = false;
	usb_transfer_state_t rx_state = {0};
	rx_state.transfer_done = false;

	memcpy(pkt_out.data, custom_data, sizeof(custom_data));
	pkt_out.len = 0;
	bool resend = false;
	bool last_sender = false;
	uint32_t passive_idle_count = 0; /* consecutive RX misses while last_sender=false */

	extern volatile bool usb_receive_ready;
	extern volatile bool usb_send_ready;

	extern volatile bool usb_receive_queued;
	extern volatile bool usb_send_queued;

	uint8_t rx_header_buffer[USB_HEADER_SIZE];
	uint8_t tx_header_buffer[USB_HEADER_SIZE];

	/* Establish the FPGA link before entering the main loop.
	 * The receive path must deliver OP_POLL to the bridge, which will
	 * stage OP_READY in response. Wait until that response is available.
	 */

	bool handshake_complete = false;
	while (!handshake_complete) {
		usb_receive_ready = false;
		usb_receive_queued = false;
		uart_printf("QUEUE RECEIVE OP_READY\n\r");
		while (!usb_receive_ready) {
			usb_transfer_schedule_out_block(
				&usb_endpoint_bulk_out,
				rx_header_buffer,
				USB_HEADER_SIZE,
				transceiver_bulk_transfer_out_complete,
				NULL);
		}

		uart_printf("header0 = 0x%02x\n\r", rx_header_buffer[0]);
		uart_printf("header1 = 0x%02x\n\r", rx_header_buffer[1]);
		uart_printf("header2 = 0x%02x\n\r", rx_header_buffer[2]);
		if (rx_header_buffer[0] == OP_POLL) {
			tx_header_buffer[0] = OP_READY;
			tx_header_buffer[1] = 0;
			tx_header_buffer[2] = 0;

			usb_send_ready = false;
			usb_send_queued = false;
			uart_printf("QUEUE SEND OP_READY\n\r");
			usb_transfer_schedule_in_block(
				&usb_endpoint_bulk_in,
				tx_header_buffer,
				USB_HEADER_SIZE,
				transceiver_bulk_transfer_in_complete,
				NULL);
			while (!usb_send_ready) {
				__asm__("nop");
			}
			handshake_complete = true;
		}
	}
	uint32_t i = 0;
	while (1) {
		transceiver_request_t request;

		// Briefly disable USB interrupt so that we can
		// atomically retrieve both the transceiver mode
		// and the mode change sequence number. They are
		// changed together by request_transceiver_mode()
		// called from the USB ISR.

		/* 		nvic_disable_irq(NVIC_USB0_IRQ);
		request = transceiver_request;
		nvic_enable_irq(NVIC_USB0_IRQ); */

		switch (state) {
		case STATE_RX:
			uart_printf("\n\r\n\r\n\r\n\rReceiving data loop: %i\n\r", i++);
			RX_data = phy_rx_step(
				&pkt_in,
				&frame); // return values: false = nothing receive, timout ; true = data received
			if (RX_data == 0 && last_sender == true) {
				phy_tx_step(&pkt_out, dst);
				last_sender = true;
				passive_idle_count = 0;
				uart_printf("Retransmitting...\n\r");
				break;
			}
			/* Passive deadlock: both sides set last_sender=false after
			 * receiving simultaneously, so neither retransmits.
			 * Device 0 reclaims the token after 5 idle misses; device 1
			 * uses a longer window (20) to avoid a simultaneous re-start. */
			if (RX_data == 0 && last_sender == false) {
				passive_idle_count++;
				uint32_t threshold = (mac_device_id == 0) ? 5u : 20u;
				if (passive_idle_count >= threshold) {
					passive_idle_count = 0;
					last_sender = true; /* re-claim token; retransmit next miss */
					uart_printf("Passive-idle restart (dev=%d)\n\r", mac_device_id);
				}
				break;
			}
			passive_idle_count = 0;
			if (RX_data == 1 ||
			    RX_data ==
				    2) { // If you receive something, it means that you were not the last sender anymore
				uart_printf(
					"Received 0x%02x bytes of data from other SDR (only first 6 printed): 0x%02x, 0x%02x, 0x%02x, 0x%02x, 0x%02x, 0x%02x\n\r",
					frame.payload_size,
					frame.payload[0],
					frame.payload[1],
					frame.payload[2],
					frame.payload[3],
					frame.payload[4],
					frame.payload[5]);

				// Deliver the received frame to the host FIRST so the
				// dispatch thread can generate a response before we ask
				// for new TX data via OP_REQ_SLOT below.
				if (frame.rx ==
				    mac_device_id) { // If the received frame is for you, send the data to the FPGA

					// Send data to the FPGA, because data received is for us
					uint8_t size = frame.payload_size;
					uart_printf(
						"Data received for %x, preparing to send to FPGA, payload size = %d\n\r",
						frame.rx,
						size);
					if (size > MAX_PAYLOAD_BYTES) {
						size = MAX_PAYLOAD_BYTES;
					}
					uint8_t size_with_header = size + USB_HEADER_SIZE;
					uint8_t tx_buffer
						[MAX_PAYLOAD_BYTES + USB_HEADER_SIZE];

					// Header
					tx_buffer[0] = OP_DATA;
					tx_buffer[1] = size;
					tx_buffer[2] = frame.rx;
					// Payload
					memcpy(&tx_buffer[USB_HEADER_SIZE],
					       frame.payload,
					       size);

					// USB send data from SDR to FPGA
					uart_printf(
						"Sending first 6 bytes of new data to FPGA payload: [0x%02x, 0x%02x, 0x%02x], 0x%02x, 0x%02x, 0x%02x, 0x%02x, 0x%02x, 0x%02x\n\r",
						tx_buffer[0],
						tx_buffer[1],
						tx_buffer[2],
						tx_buffer[3],
						tx_buffer[4],
						tx_buffer[5],
						tx_buffer[6],
						tx_buffer[7],
						tx_buffer[8]
					);

					usb_send_ready = false;
					usb_transfer_schedule_in_block(
						&usb_endpoint_bulk_in,
						tx_buffer,
						size_with_header,
						transceiver_bulk_transfer_in_complete,
						NULL);
					while (!usb_send_ready) {
						__asm__("nop");
					}
				}

				// Now that the host has the received frame and can
				// generate a response, ask for the next TX payload.
				if (last_sender ==
				    true) { // You were the last sender, and data got received, now you can fill the TX buffer again
					last_sender = false;

					uint8_t payload_size = 0;

					tx_header_buffer[0] = OP_REQ_SLOT;
					tx_header_buffer[1] = payload_size;
					tx_header_buffer[2] = mac_device_id;
					uart_printf(
						"Requesting new data from FPGA payload = 0x%02x, 0x%02x\n\r",
						tx_header_buffer[0],
						tx_header_buffer[1]);

					usb_transfer_schedule_in_block(
						&usb_endpoint_bulk_in,
						tx_header_buffer,
						USB_HEADER_SIZE,
						transceiver_bulk_transfer_in_complete,
						NULL);
					while (!usb_send_ready) {
						__asm__("nop");
					}

					uint8_t rx_buffer[258] = {0};
					// After requesting the data, receive the data from the FPGA, which will be sent by the FPGA in response to the OP_REQ_SLOT request
					// First receive the header to learn the payload size, then receive the payload
					usb_receive_ready = false;
					SAFE_DEMCR |= SAFE_TRCENA;
					SAFE_DWT_CONTROL |= SAFE_CYCCNTENA;
					uint32_t usb_recv_t0 = SAFE_DWT_CYCCNT;
					bool usb_recv_timed_out = false;
					while (!usb_receive_ready) {
						usb_transfer_schedule_out_block(
							&usb_endpoint_bulk_out,
							rx_buffer,
							258,
							transceiver_bulk_transfer_out_complete,
							NULL);
						/* ~200 ms at 204 MHz — host needs time to process
						 * the just-delivered frame and queue a response. */
						if ((SAFE_DWT_CYCCNT - usb_recv_t0) > 40800000U) {
							usb_recv_timed_out = true;
							break;
						}
					}
					if (usb_recv_timed_out) {
						last_sender = true;
						usb_endpoint_flush(&usb_endpoint_bulk_out);
						usb_receive_ready = false;
						/* Treat as empty OP_DATA so the rest of the code
						 * continues normally with payload length = 0. */
						rx_buffer[0] = 0x10;
						rx_buffer[1] = 0x00;
						rx_buffer[2] = mac_device_id; // So it is not for anybody
						uart_printf("USB recv timeout: treating as empty payload\n\r");
					}

					memcpy(rx_header_buffer, rx_buffer, USB_HEADER_SIZE);

					if (rx_header_buffer[0] == 0x10) {
						uint8_t *payload = rx_buffer + USB_HEADER_SIZE;
						uint8_t ctrl_payload_size =
							rx_header_buffer[1];
						dst = rx_header_buffer[2];

						usb_receive_ready = false;
						uart_printf(
							"Received 0x%02x bytes of data from FPGA (only first 6 printed): [0x%02x, 0x%02x, 0x%02x], 0x%02x, 0x%02x, 0x%02x, 0x%02x, 0x%02x, 0x%02x\n\r",
							ctrl_payload_size,
							rx_header_buffer[0],
							rx_header_buffer[1],
							rx_header_buffer[2],
							payload[0],
							payload[1],
							payload[2],
							payload[3],
							payload[4],
							payload[5]);

						// Store the received data into pkt_out for transmission
						memcpy(pkt_out.data,
						       payload,
						       ctrl_payload_size);
						pkt_out.len = ctrl_payload_size;
						dst = rx_header_buffer[2];
					}
				}
			}
			break;

		case STATE_TX:
			uart_printf("Transmitting data loop: 0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x\n\r",pkt_out.data[0], pkt_out.data[1], pkt_out.data[2], pkt_out.data[3], pkt_out.data[4], pkt_out.data[5]);
			phy_tx_step(&pkt_out, dst);
			last_sender = true;
			break;

#ifndef PRALINE
		case TRANSCEIVER_MODE_CPLD_UPDATE:
			cpld_update();
			break;
#endif
		default:
			break;
		}

		if (RX_data == 1) {
			state = STATE_TX;
		} else {
			state = STATE_RX;
		}
		RX_data = 0;
	}

	return 0;
}
