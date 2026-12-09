// SPDX-License-Identifier: GPL-3.0-only
// Host stub for the XMC BSP header: tools/lead_sim/stubs/cybsp.h plus what diag.c needs (l2_glue_test).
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

// Peripheral accessors used by SysTick_Handler (which the sim compiles but
// never calls — the harness drives update_lead_angle()/update_duty_cycle()
// directly). Reads return idle values.
#define vadc_0_group_0_HW 0
#define vadc_0_group_1_HW 0
static inline uint32_t XMC_VADC_GROUP_GetResult(int grp, int reg) { (void)grp; (void)reg; return 0; }
static inline uint32_t XMC_GPIO_GetInput(int port, int pin) { (void)port; (void)pin; return 1; } // brake input high = released
#define IN_BRAKE_PORT 0
#define IN_BRAKE_PIN  0

// l2_glue_test: what diag.h / diag.c need beyond the sim's set (implemented by the test)
void NVIC_SetPriority(int irq, uint32_t prio);
uint32_t __get_MSP(void);
uint32_t XMC_WDT_GetCounter(void);
void XMC_WDT_Service(void);
