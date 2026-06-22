#pragma once
// Minimal stub for libopencm3/lpc43xx/m4/nvic.h

#ifndef LIBOPENCM3_LPC43XX_M4_NVIC_H
#define LIBOPENCM3_LPC43XX_M4_NVIC_H

static inline void nvic_set_priority(int irq, int priority) { (void)irq; (void)priority; }

#define NVIC_USB0_IRQ 0

#endif // LIBOPENCM3_LPC43XX_M4_NVIC_H
