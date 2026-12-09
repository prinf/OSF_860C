// SPDX-License-Identifier: GPL-3.0-only
// M42 (builds 417 / 421): the L2 image's store, included by store_test.c when it is compiled with -DDIAG_L2_REC=1 (on
// the reg-rel store, as the image has it). captures() above already ran on it with the L2 slot write (16 page operations:
// the header page erased, 14 data pages, the header page written; a page failing, power lost or the bike moving at each).
// Here:
//   1. the Save's length and its longest stretch without a main-loop pass, with the same store and the same
//      configuration as diag_boot (extension, regulator and trip pages), a display Save with and without the record's
//      slot write: one main-loop pass a millisecond, a page operation 10 ms with the interrupts masked (diag.c: 7-10 ms)
//   2. one capture phase per Save: one slot write, never two
//   3. the slot check: an L2 slot (form 0x4C32) over its 14 pages, a slot of another image over its 32 - both valid in
//      the L2 image; a byte changed in the histogram's last page makes an L2 slot invalid
static long l2_save_timed(diag_save_t *sv, uint8_t sum, uint8_t cap, uint32_t *ms_total, uint32_t *gap_max, long *pages)
{
    uint32_t t0 = now_ms, last_pass = now_ms, gap = 0;
    arm(-1, -1);
    long ops0 = ops;
    diag_save_start(sv, sum, cap, 0, 1, now_ms);
    for (int guard = 0; guard < 200000; guard++) {
        long before = ops;
        uint8_t r = diag_save_run(sv, now_ms, 1, &ride, &hdr, CAP_BUF);
        now_ms += 1u;                               // the rest of the main-loop pass
        if (ops != before) now_ms += 10u;           // a page operation, the interrupts masked
        if (now_ms - last_pass > gap) gap = now_ms - last_pass;
        last_pass = now_ms;
        if (r & DIAG_SAVE_DONE) {
            *ms_total = now_ms - t0; *gap_max = gap; *pages = ops - ops0;
            return r;
        }
    }
    CHECK(0, "the timed save never ended");
    return 0;
}

static void test_l2(void)
{
    static diag_save_t sv;
    // 1. the Save's length: today's (the summary, the extension, regulator and trip pages) and with the record's slot
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    memset(diag_host_low, 0xFF, sizeof(diag_host_low));
    boot(&sv);
    sv.trip = trip_page_ram.w;
    uint32_t t_sum = 0, g_sum = 0, t_l2 = 0, g_l2 = 0, t_cap = 0, g_cap = 0;
    long p_sum = 0, p_l2 = 0, p_cap = 0;
    new_capture();
    regp_save(&sv, 1000, -1, -1, -1);               // a first save of the power-on (the once-only checks behind it)
    long r1 = l2_save_timed(&sv, 1, 0, &t_sum, &g_sum, &p_sum);
    new_capture();
    long r2 = l2_save_timed(&sv, 1, 1, &t_l2, &g_l2, &p_l2);
    new_capture();
    long r3 = l2_save_timed(&sv, 0, 1, &t_cap, &g_cap, &p_cap);
    CHECK((r1 & DIAG_SAVE_R_SUM_OK) && (r2 & DIAG_SAVE_R_SUM_OK) && (r2 & DIAG_SAVE_R_CAP_OK) && (r3 & DIAG_SAVE_R_CAP_OK),
          "the timed saves: %02lX %02lX %02lX", r1, r2, r3);
    CHECK(p_l2 - p_sum == CAP_OPS && p_cap == CAP_OPS, "the slot write is %ld page operations (%ld with the summary, %ld without)",
          p_l2 - p_sum, p_l2, p_cap);
    CHECK(g_sum <= 11u && g_l2 <= 11u && g_cap <= 11u, "a stretch of %u / %u / %u ms without a main-loop pass", g_sum, g_l2, g_cap);
    // the gap between page operations is the store's (52 ms): the slot write cannot be a burst
    CHECK(t_cap >= (uint32_t) (CAP_OPS - 1) * DIAG_SAVE_PAGE_GAP_MS, "the slot write took %u ms: pages without their gaps", t_cap);
    printf("L2 Save timing (store model: a pass a ms, a page 10 ms masked): today's display Save %ld pages %u ms; with the\n"
           "  record's slot %ld pages %u ms (+%u ms); the slot write alone %ld pages %u ms. Longest stretch without a\n"
           "  main-loop pass: %u / %u / %u ms (the DIAG frame is answered in the main loop: never 3 s without an answer)\n",
           p_sum, t_sum, p_l2, t_l2, t_l2 - t_sum, p_cap, t_cap, g_sum, g_l2, g_cap);

    // 2. one capture phase per Save: the start takes one slot; the phase ends the save
    new_capture();
    diag_save_start(&sv, 1, 1, 1, 1, now_ms);
    long ops_before = ops;
    arm(-1, -1);
    uint8_t r = run_save(&sv, -1);
    CHECK((r & DIAG_SAVE_R_CAP_OK) && (sv.phase == 0u), "one capture phase: result %02X phase %u", r, sv.phase);
    long cap_pages = 0;
    (void) ops_before;
    cap_pages = ops;                                // arm() zeroed ops: this save's operations
    CHECK(cap_pages <= CAP_OPS + 2 * (long) DIAG_SUM_PAGES + 4, "one Save wrote %ld page operations: more than one slot", cap_pages);

    // 3. the slot check in the L2 image
    diag_save_t sc;
    diag_save_scan(&sc);
    CHECK(sc.slot_valid[1], "an L2 slot just written is not valid");
    size_t own = (size_t) 1 * DIAG_SLOT_PAGES * DIAG_PAGE_BYTES;
    diag_host_flash[own + (L2_DATA_PAGES) * DIAG_PAGE_BYTES + 255u] ^= 0x01u;     // the histogram's last byte
    diag_save_scan(&sc);
    CHECK(!sc.slot_valid[1], "an L2 slot with its histogram changed reads as valid");
    diag_host_flash[own + (L2_DATA_PAGES) * DIAG_PAGE_BYTES + 255u] ^= 0x01u;
    // a byte past the 14 pages is not in an L2 slot's checksum
    diag_host_flash[own + (L2_DATA_PAGES + 1u) * DIAG_PAGE_BYTES + 3u] ^= 0x5Au;
    diag_save_scan(&sc);
    CHECK(sc.slot_valid[1], "an L2 slot depends on a page past its 14");
    // a capture of another image (32 data pages, no L2 form): valid in the L2 image, and over its 32 pages
    {
        static uint8_t big[DIAG_DATA_PAGES * DIAG_PAGE_BYTES];
        diag_header_t h;
        memset(&h, 0, sizeof(h));
        h.f.magic = DIAG_HEADER_MAGIC; h.f.version = DIAG_HEADER_VERSION; h.f.slot = 0; h.f.samples = DIAG_SAMPLES;
        for (unsigned i = 0; i < sizeof(big); i++) big[i] = (uint8_t) rnd();
        uint16_t c = 0xFFFF;
        for (unsigned i = 0; i < DIAG_HEADER_CRC_OFFSET; i++) crc16_real(h.b[i], &c);
        for (unsigned i = 0; i < sizeof(big); i++) crc16_real(big[i], &c);
        h.b[DIAG_HEADER_CRC_OFFSET] = (uint8_t) (c & 0xFFu); h.b[DIAG_HEADER_CRC_OFFSET + 1u] = (uint8_t) (c >> 8);
        memcpy(diag_host_flash, h.b, DIAG_PAGE_BYTES);
        memcpy(diag_host_flash + DIAG_PAGE_BYTES, big, sizeof(big));
        diag_save_scan(&sc);
        CHECK(sc.slot_valid[0], "a capture of another image is not valid in the L2 image");
        diag_host_flash[DIAG_DATA_PAGES * DIAG_PAGE_BYTES + 100u] ^= 0x10u;      // its 32nd page
        diag_save_scan(&sc);
        CHECK(!sc.slot_valid[0], "a capture of another image is checked over fewer than its 32 pages");
    }
    printf("L2 slots: one capture phase per Save; an L2 slot checked over its 14 pages (a histogram byte changed: invalid;\n"
           "  a byte past them: still valid), a capture of another image over its 32 (valid; its last page changed: invalid)\n");
}
