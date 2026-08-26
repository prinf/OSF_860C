// Host-simulation stub (tools/lead_sim): RTT printf becomes a no-op.
#pragma once
static inline int SEGGER_RTT_printf(unsigned idx, const char *fmt, ...) {
    (void)idx; (void)fmt; return 0;
}
