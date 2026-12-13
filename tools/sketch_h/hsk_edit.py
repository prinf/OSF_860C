"""THROWAWAY sketch (never flashed, never committed): ISR1 becomes the merged handler H in the scratch tree hsk.
Order: entry, ISR1's head (readings, bias, battery, phase trip, RMS, Idc stop) -> label hsk_trip_done -> ISR0's body
(hall sample, PLL tick, angle, modulator, three compares) -> GCSS -> label hsk_cmp_done -> wheel / cadence -> the rest of
ISR1 -> every 4th period the flash pass (act_isr0_pass, as staged) -> label hsk_pass_done. CCU80_0 is left empty."""
P = '/home/myself/.cache/osf-mutate/hsk/motor.c'
s = open(P).read()


def ed(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a[:70])
    s = s.replace(a, b)


ed('__RAM_FUNC void CCU80_0_IRQHandler(void)\n{\n',
   '__RAM_FUNC void CCU80_0_IRQHandler(void) { }\n'
   'static __RAM_FUNC __attribute__((always_inline)) inline void hsk_isr0_body(void)\n{\n')
ed('    act_isr0(hall_event_pending_local);\n', '')
ed('    act_isr0_end();     // L2 (573), H-3: the end of a pass cycle, and the overrun check\n', '')
ed('    collect_wheel_cadence_data();\n\n// for debugging', '\n// for debugging')
ed('''    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 |
                                                (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                                                (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2 );   ''', '')
ed('''        ui8_motor_enabled = 0;
    }
    #endif
    #if DIAG_LOOP
''', '''        ui8_motor_enabled = 0;
    }
    #endif
    __asm volatile (".global hsk_trip_done\\nhsk_trip_done:\\n\\tnop");
    hsk_isr0_body();
    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 | (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                       (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2);
    __asm volatile (".global hsk_cmp_done\\nhsk_cmp_done:\\n\\tnop");
    collect_wheel_cadence_data();
    #if DIAG_LOOP
''')
ed('''    debug_isr1_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    #endif
}  // end of CCU8_1_IRQ''', '''    debug_isr1_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    #endif
    {
        static uint8_t hsk_div;
        if (ui8_motor_enabled && (++hsk_div >= 4u)) {
            hsk_div = 0u;
            uint8_t c = act_isr0_pass();
            if (c) act_isr0_stop(c);
        }
    }
    __asm volatile (".global hsk_pass_done\\nhsk_pass_done:\\n\\tnop");
}  // end of CCU8_1_IRQ''')
open(P, 'w').write(s)
print('ok')
