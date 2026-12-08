// SPDX-License-Identifier: GPL-3.0-only
// M35 review r1: math_test's own variant header (passed with -include), so that diag_analysis.c exports diag_isqrt32
// as in a reg-rel image whatever the last firmware build wrote into the repo's diag_variant.h (a clean copy has a
// "ride" one, written by this Makefile)
#ifndef DIAG_VARIANT_H_
#define DIAG_VARIANT_H_
#define DIAG_DERIVED_WHEEL_SPEED 0
#define DIAG_TRIM_MODE_DEFAULT 2
#define DIAG_REG_VARIANT 1
#define DIAG_REG_EDGE 0
#define DIAG_REG_REL 1
#define DIAG_TQ_BOOT 0
#define DIAG_VARIANT_NAME "math_test"
#endif
