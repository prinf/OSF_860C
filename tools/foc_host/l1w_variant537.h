// Build 537's drive (409's law with M47's excess and the latch to 373's), for l1w_today.c: force-included (-include) before
// systick.c, so the repository's generated diag_variant.h (whatever the last firmware build wrote) is skipped by its
// guard. The values are the Makefile's for reg-rel-limit-ped.
#ifndef DIAG_VARIANT_H_
#define DIAG_VARIANT_H_
#define DIAG_DERIVED_WHEEL_SPEED 0
#define DIAG_TRIM_MODE_DEFAULT 2
#define DIAG_REG_VARIANT 1
#define DIAG_REG_EDGE 0
#define DIAG_REG_REL 1
#define DIAG_TQ_BOOT 4
#define DIAG_MATH_VARIANT 0
#define DIAG_KSUM_VARIANT 0
#define DIAG_VARIANT_NAME "reg-rel-limit-ped"
// diag.h's derived switches (diag.h:332-385), which systick.c includes only on the target (systick.c:12): the same
// values diag.h gives for the variant above, as glue_rel_test sets them. TQ_PED_REC (405's pedal record) and TQ_KSUM
// are records, observe only: left out (0) as in glue_rel_test.
#define DIAG_STAND_LEAN         0
#define DIAG_FOC_ACT            1
#define DIAG_FOC_REC            0
#define FOC_ACT_RIDE            1
#define FOC_ACT_RIDE_EDGE       0
#define FOC_REL_ON              1
#define DIAG_MATH_CHECK         0
#define TQ_LIM_ON               1
#define TQ_LIM_EXCESS           1
#define TQ_LIM_EXCESS_373       1
#define DIAG_LATCH373           1
#define TQ_PED_REC              0
#define TQ_KSUM                 0
#endif
