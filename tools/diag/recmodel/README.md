# recmodel: a copy

The display's stand-in for a motor with recording cards: `tools/recmodel/recmodel.c` and `.h` of Color_LCD_860C at commit
`e8070061` (2026-12-12, branch rec-redraw: catalogue version 3, recipes 5-7, the level check; RM_AREA settable by the
build, 57 if not set: `make rec_card_test` sets it to this tree's area, rec_store.h, 52 for 549), unchanged (`sha256`, checked by `make rec_card_test`). `rec_card_test.c` runs the real engine in
lockstep with it. A newer one is copied whole with its commit and checksums; it is never edited here.
