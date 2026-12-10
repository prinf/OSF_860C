# tqrec473/ - FROZEN: the bike's recorder (build 473), for the host tools that model the bike

**What:** `tq_rec.c` and `tq_rec.h` exactly as commit `007f3de` (m37, build 473: the image on the bike since
2026-12-10) has them - byte for byte, nothing edited. `make tqrec473_check` compares both with `git show 007f3de:` where
the history exists and with their sha256 (below) everywhere; it also fails if anything of the firmware build names this
folder.

**Why it exists:** on `guided-rec` the firmware's own recorder is STROKES-only (G1-0: RAW, EDGES, REC_KIND and page 5
retired), but the bike still runs 473's recorder until G1 is flashed. The host tools that MODEL THE BIKE link this copy:
the bench's block generator (`tqbench_gen`, EDGES), the reply generator's 473 build (`tqrec_reply_gen473`, which also
writes the decoder test's three-kind image), and the outing calculator (`tqrec_outing`). The tests of the firmware's
recorder (`tqrec_test`, `tqrec_reply_gen`) link the repo's `tq_rec.c`; `make tqrec_continue` proves both write
byte-identical STROKES blocks (steps 6 and 7: the exact fill differs in the wrapped flag, the crc and the dropped
period 0 alone).

**Never in the firmware.** Nothing of the image build includes or compiles these files.

**Its end:** deleted in the commit that follows G1's flash and the emptying of the bike's area (next-base.md's row;
the hub's ruling of 2026-12-10). 473 itself is built from m37 only; the hub's builds/ holds its hex, elf and map.

| file | sha256 |
|---|---|
| tq_rec.c | de34879673a9b944fbd99ec416e9b9327d42ec2ae84b032f6ede6f570fdc79e5 |
| tq_rec.h | 6a5b1ddc5f78ae4c9bf0cbe97b17af56c6a9f5ce7bfc62fc3869a85968be2121 |
