// SPDX-License-Identifier: GPL-3.0-only
// Host-simulation stub for the XMC BSP header (tools/feel_sim).
// Like ../lead_sim/stubs/cybsp.h, but the ADC and GPIO reads are routed to the
// harness so the REAL SysTick_Handler() can be driven with simulated sensors.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __set_PRIMASK(uint32_t m) { (void)m; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}

uint32_t sim_adc_result(int grp, int reg);   // harness.c
uint32_t sim_gpio_input(int port, int pin);  // harness.c
#define vadc_0_group_0_HW 0
#define vadc_0_group_1_HW 1
static inline uint32_t XMC_VADC_GROUP_GetResult(int grp, int reg) { return sim_adc_result(grp, reg); }
static inline uint32_t XMC_GPIO_GetInput(int port, int pin) { return sim_gpio_input(port, pin); }
static inline void XMC_GPIO_SetOutputHigh(int port, int pin) { (void)port; (void)pin; }
static inline void XMC_GPIO_SetOutputLow(int port, int pin) { (void)port; (void)pin; }
#define IN_BRAKE_PORT 0
#define IN_BRAKE_PIN  0
#define OUT_LIGHT_PORT 0
#define OUT_LIGHT_PIN  1
