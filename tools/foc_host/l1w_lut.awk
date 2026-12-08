# motor.c's live i16_LUT_SINUS (the first definition; a second one is commented out further down), to its "};"
/^static const int16_t i16_LUT_SINUS\[256\] = \{/ { if (!seen) { on = 1; seen = 1 } }
on { print }
on && /^\};/ { on = 0 }
