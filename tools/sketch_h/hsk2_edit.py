"""THROWAWAY sketch 2 (never flashed, never committed), in ~/.cache/osf-mutate/hsk2 (a copy of sketch 1): H in its
real order (16g):
  ui32_pwm_ticks++ first -> readings -> bias, mean -> Idc instant -> squares -> phase trip -> Idc stop -> hsk_trip_done
  -> start handling, PLL tick, angle, modulator, three compares -> GCSS -> hsk_cmp_done
  -> the hall edge's work (if pending), then the pattern published -> hsk_edge_done
  -> the slow work (diag store / rail_n / latch, battery average and bytes, RMS) -> wheel / cadence -> the rest of ISR1
  -> every 4th period the flash pass at the tail (stands for P in PendSV) -> hsk_pass_done."""
P = '/home/myself/.cache/osf-mutate/hsk2/motor.c'
s = open(P).read()


def ed(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a[:70])
    s = s.replace(a, b)


def cut(a, b_excl):
    """remove and return s[a ... up to b_excl) (each anchor unique)."""
    global s
    assert s.count(a) == 1 and s.count(b_excl) == 1, (s.count(a), s.count(b_excl), a[:50], b_excl[:50])
    i = s.index(a)
    j = s.index(b_excl)
    assert i < j
    t = s[i:j]
    s = s[:i] + s[j:]
    return t


# 1. the trip's clock first (out of the wheel function)
ed('    static uint16_t ui16_wheel_blanking = 0;\n\n    ui32_pwm_ticks++;\n',
   '    static uint16_t ui16_wheel_blanking = 0;\n\n')
ed('    uint16_t I1 = VADC_I1_GROUP->RES[VADC_I1_RESULT_REG]&0X0FFF; // first conversion = G1 ch 0\n',
   '    ui32_pwm_ticks++;   // hsk2: the phase trip\'s clock, every period, before the trip\n'
   '    uint16_t I1 = VADC_I1_GROUP->RES[VADC_I1_RESULT_REG]&0X0FFF; // first conversion = G1 ch 0\n')

# 2. the edge work after the compares and the transfer request; the pattern published after it
edge = cut('    // an event reporting the pattern already processed is a glitch on a hall line',
           '    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;\n')
ed('    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;\n', '')
ed('''    PHASE_W_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_C * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256  \n''',
   '''    PHASE_W_TIMER_HW->CR1S = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_C * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256
    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 | (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                       (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2);
    __asm volatile (".global hsk_cmp_done\\nhsk_cmp_done:\\n\\tnop");
''' + edge + '''    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    __asm volatile (".global hsk_edge_done\\nhsk_edge_done:\\n\\tnop");
''')

# 3. the slow work out of the head
slow = cut('    #if DIAG_BUILD\n    diag_isr_store(I1, I2, I3);', '    int32_t i32_raw_Iu; int32_t i32_raw_Iv; int32_t i32_raw_Iw;')
batt = cut('    uint32_t ui32_adc_battery_current_15b_moving_average = update_moving_average(',
           '    uint32_t i32_Iu2 = (i32_Iu >> 3) * (i32_Iu >> 3);')
rms = cut('    uint32_t ui32_rms_u = ui32_Iu_rms_2_filt, ui32_rms_v = ui32_Iv_rms_2_filt, ui32_rms_w = ui32_Iw_rms_2_filt;',
          '    #ifndef DISABLE_IDC_FAST_PROTECTION\n    // Idc fast protection\n')
ed('''    hsk_isr0_body();
    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 | (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                       (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2);
    __asm volatile (".global hsk_cmp_done\\nhsk_cmp_done:\\n\\tnop");
    collect_wheel_cadence_data();
''', '''    hsk_isr0_body();
''' + slow + batt + rms + '''    collect_wheel_cadence_data();
''')
open(P, 'w').write(s)
print('ok: edge %d, slow %d, batt %d, rms %d chars' % (len(edge), len(slow), len(batt), len(rms)))
