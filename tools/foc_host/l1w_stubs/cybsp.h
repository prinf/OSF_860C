// SPDX-License-Identifier: GPL-3.0-only
// Host-simulation stub for the XMC BSP header (copied from tools/lead_sim/stubs for l1w, with the two reads routed).
// Provides just enough for systick.c to compile on a PC: integer types and
// no-op interrupt-mask intrinsics (the sim is single-threaded).
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __set_PRIMASK(uint32_t m) { (void)m; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}

// Peripheral accessors used by SysTick_Handler (l1w: the handler IS called): group 1 = the battery voltage (the only
// group-1 read in systick.c), group 0 = the torque ADC (idle); the brake from the world.
#define vadc_0_group_0_HW 0
#define vadc_0_group_1_HW 1
static uint16_t l1w_adc_voltage, l1w_brake;
static inline uint32_t XMC_VADC_GROUP_GetResult(int grp, int reg) { (void)reg; return grp == 1 ? ((uint32_t) l1w_adc_voltage << 2) : 0; }
static inline uint32_t XMC_GPIO_GetInput(int port, int pin) { (void)port; (void)pin; return l1w_brake ? 0 : 1; } // low = brake on
#define IN_BRAKE_PORT 0
#define IN_BRAKE_PIN  0
