// fv_race: what the harness needs from a sequencer. Since M46 (build 457) the type, the constants and the interface
// are the firmware's own, ../../../foc_fv.h - one definition of fv_t for the harness, the stand-in (fv_standin.c, the
// page's sequencer before the build) and the firmware's sequencer (foc_fv.c, through fv_fw.c: the host adapter).
#ifndef FV_SEQ_H
#define FV_SEQ_H
#include <stdint.h>
#include "../../../foc_fv.h"
typedef fv_t fv_pub_t;                        // the name the harness used before M46
#endif
