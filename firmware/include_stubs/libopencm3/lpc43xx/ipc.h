#pragma once
// Minimal stub for libopencm3/lpc43xx/ipc.h

#ifndef LIBOPENCM3_LPC43XX_IPC_H
#define LIBOPENCM3_LPC43XX_IPC_H

#include <stdint.h>

// minimal ipc types
static inline void ipc_halt_m0(void) {}
static inline void ipc_start_m0(uint32_t val) { (void)val; }

#endif // LIBOPENCM3_LPC43XX_IPC_H
