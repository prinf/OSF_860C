"""Sketch 4 (throwaway, NEVER FLASH): sketch 2 with the trims before the transfer request moved behind it.
T1 the CCU4 timestamp and act_isr0_entry; T2 the hall flag / sample read (t_cut moves behind the transfer);
T3 the start path (motor_just_starting) behind the transfer; T4 the diag_isr0_duty store behind it."""
P = '/home/myself/.cache/osf-mutate/hsk4/motor.c'
s = open(P).read()


def ed(old, new):
    global s
    assert s.count(old) == 1, old[:60]
    s = s.replace(old, new)


# T2 + T1: cut the flag/sample read and the timestamp from the head
a0 = s.index('    hall_sample_t hall_isr_sample_local;')
b0 = s.index('    act_isr0_entry();')
b0 = s.index('    #endif\n', b0) + len('    #endif\n')
HEAD_OLD = s[a0:b0]
assert HEAD_OLD.count('\n') < 14, HEAD_OLD
s = s[:a0] + s[b0:]
# T3: cut the start block
a = s.index('    if (motor_just_starting) {  // is true at first run')
b = s.index('    #if DIAG_BUILD && DIAG_L2H\n    {   // M42 H')
START = s[a:b]
s = s[:a] + s[b:]
# T4: the diag store
ed('''    #if DIAG_BUILD
    diag_isr0_duty = (uint8_t) temp_duty_cycle; // diagnostics capture v2: a store, read only by the capture hook
    #endif
    uint8_t ui8_lut_index_A''', '''    uint8_t ui8_lut_index_A''')
# put them back behind the transfer request
ed('''    __asm volatile (".global hsk_cmp_done\\nhsk_cmp_done:\\n\\tnop");
''', '''    __asm volatile (".global hsk_cmp_done\\nhsk_cmp_done:\\n\\tnop");
    #if DIAG_BUILD
    diag_isr0_duty = (uint8_t) temp_duty_cycle; // hsk4 T4: behind the transfer
    #endif
''' + HEAD_OLD.replace('    hall_sample_t', '    // hsk4 T1/T2: t_cut is here, behind the transfer\n    hall_sample_t') + START)
open(P, 'w').write(s)
print('ok')
