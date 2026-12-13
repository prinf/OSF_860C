"""Sketch 4, second edit: the diagnostic hall blocks (L2H shadow, HALL_COUNT) read the hall flag, so they move
behind the transfer with it (t_cut)."""
P = '/home/myself/.cache/osf-mutate/hsk4/motor.c'
s = open(P).read()
a = s.index('    #if DIAG_BUILD && DIAG_L2H\n    {   // M42 H')
b = s.index('    // ---- incrémentation phase par step')
blk = s[a:b]
assert blk.count('#if') == 2 and 'hall_count_put' in blk, blk[:80]
s = s[:a] + s[b:]
anchor = '    // an event reporting the pattern already processed'
assert s.count(anchor) == 1
s = s.replace(anchor, blk + anchor)
open(P, 'w').write(s)
print('ok')
