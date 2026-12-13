# recmodel: a copy

The display's stand-in for a motor with recording cards: `tools/recmodel/recmodel.c` and `.h` of Color_LCD_860C at commit
`94a42cc5` (2026-12-13 01:25, branch loop-v4: catalogue version 4, recipe 8 LOOP at level 3, signals 1-37, and `only`: an
image that carries one recipe of its level alone, contract 10.6; before it e8070061, version 3; RM_AREA settable by the
build, 57 if not set: `make rec_card_test` sets it to this tree's area, rec_store.h, 52 for 549), unchanged (`sha256`, checked by `make rec_card_test`). `rec_card_test.c` runs the real engine in
lockstep with it. A newer one is copied whole with its commit and checksums; it is never edited here.
