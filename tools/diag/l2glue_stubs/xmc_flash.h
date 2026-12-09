// SPDX-License-Identifier: GPL-3.0-only
// host stub: the XMC1300 pieces diag.c uses (tools/diag l2_glue_test); implemented by the test
#pragma once
#include <stdint.h>
typedef struct { volatile uint32_t RSTSTAT, RSTSET, RSTCLR; } host_scu_reset_t;
extern host_scu_reset_t host_scu_reset;
#define SCU_RESET                       (&host_scu_reset)
#define SCU_RESET_RSTCLR_RSCLR_Msk      0x1u
#define PendSV_IRQn                     (-2)
#define NVM_PASS                        0
#define NVM_NVMSTATUS_ECC2READ_Msk      0x20u
void XMC_FLASH_ClearStatus(void);
uint32_t XMC_FLASH_GetStatus(void);
int32_t XMC_FLASH_ErasePage(uint32_t *addr);
int32_t XMC_FLASH_ProgramVerifyPage(uint32_t *addr, const uint32_t *src);
