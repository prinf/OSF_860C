"""THROWAWAY: labels inside sketch 2's tail (hsk2/motor.c), one nop each."""
P = '/home/myself/.cache/osf-mutate/hsk2/motor.c'
s = open(P).read()


def lab(n):
    return '    __asm volatile (".global %s\\n%s:\\n\\tnop");\n' % (n, n)


def before(a, n):
    global s
    assert s.count(a) == 1, (s.count(a), a[:60])
    s = s.replace(a, lab(n) + a)


before('    uint32_t ui32_adc_battery_current_15b_moving_average = update_moving_average(', 'hsk_t_batt')
before('    uint32_t ui32_rms_u = ui32_Iu_rms_2_filt,', 'hsk_t_rms')
before('    collect_wheel_cadence_data();\n', 'hsk_t_wheel')
before('// calculate clack transform', 'hsk_t_clarke')
before('    {\n        static uint8_t hsk_div;', 'hsk_t_passblk')
open(P, 'w').write(s)
print('ok')
