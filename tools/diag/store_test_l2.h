#include <math.h>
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

#include "l2_pair_fw.h"

// 4. a slot for decode.py: record k of the ring in time order (k = 0 ... 383 from frz_idx 100; record -1 = k 193)
//    carries currents made from Id -320 and an Iq rising 8 a record (1600 at the trigger) at its own angle (k x 516: 150
//    erps), cordic_offset 128, hall 1 + k % 6 and duty k & 0xFF. The header's id_mean / iq_mean are made BY THE
//    FIRMWARE'S OWN LINES (l2_pair_fw.h): every record's readings through ISR1 in time order, the window opened by the
//    previous pass 95 records before the trigger (records -95 ... -32), then the pass's mean and the trim's turn at a
//    velocity that is not erps x 67. With angle_shift -1 ISR1 is given the angle of the record before (a pairing one
//    cycle off): decode.py must name -1.
static void l2_write_decode_slot(const char *path, int angle_shift)
{
    memset(diag_host_flash, 0xFF, sizeof(diag_host_flash));
    memset(&l2_ram, 0, sizeof(l2_ram));
    const unsigned fz = 100u;
    const uint16_t bu = 2048u, bv = 2050u, bw = 2046u;
    const uint8_t co = 128u;
    uint16_t raw[L2_RING_N][3], ang[L2_RING_N];
    for (unsigned k = 0; k < L2_RING_N; k++) {
        ang[k] = (uint16_t) (k * 516u);
        double th = (double) ((uint16_t) (ang[k] + ((uint16_t) co << 8))) * 2.0 * 3.14159265358979 / 65536.0;
        double d = -320.0, q = 1600.0 + 8.0 * ((double) k - (double) L2_PRE);
        double al = d * cos(th) - q * sin(th), be = d * sin(th) + q * cos(th);
        double iu = al, iv = -0.5 * al + 0.8660254 * be, iw = -0.5 * al - 0.8660254 * be;
        raw[k][0] = (uint16_t) ((uint32_t) lround(bu + iu / 8.0) & 0xFFFu);
        raw[k][1] = (uint16_t) ((uint32_t) lround(bv + iv / 8.0) & 0xFFFu);
        raw[k][2] = (uint16_t) ((uint32_t) lround(bw + iw / 8.0) & 0xFFFu);
        uint32_t duty = k & 0xFFu, hall = 1u + (k % 6u), en = 1u;
        l2_rec_t *r = &l2_ram.ring[0][(fz + k) % L2_RING_N];
        r->i1_hall = (uint16_t) (raw[k][0] | (hall << 12) | ((duty & 0x80u) << 8));
        r->i2_en = (uint16_t) (raw[k][1] | (en << 12) | ((duty & 0x70u) << 9));
        r->i3 = (uint16_t) (raw[k][2] | ((duty & 0x0Fu) << 12));
        r->angle = ang[k];
    }
    // the firmware's means: ISR1 on every record up to the trigger pass, the window opened at record -95
    ui8_id_iq_counter = 0;
    for (unsigned k = 0; k < L2_PRE; k++) {
        if (k == L2_PRE - 95u) fw_window_open();
        int ka = (int) k + angle_shift;
        fw_isr1(raw[k][0], raw[k][1], raw[k][2], ang[ka < 0 ? 0 : ka], bu, bv, bw, co);
    }
    CHECK(ui8_id_iq_counter == 0, "the firmware's window did not close before the trigger pass");
    fw_obs_t o;
    fw_pass(150 * 67 + 40, &o);
    for (unsigned i = 0; i < 192u; i++) (&l2_ram.hist[0][0][0])[i] = (uint16_t) (i * 3u);
    // the header page as diag.c diag_l2_header makes it (re-typed)
    memset(&hdr, 0, sizeof(hdr));
    hdr.f.magic = DIAG_HEADER_MAGIC; hdr.f.version = DIAG_HEADER_VERSION; hdr.f.build_id = 417; hdr.f.trigger = L2_TRIG;
    hdr.f.decimation = 1; hdr.f.slot = 0xFF; hdr.f.samples = L2_RING_N; hdr.f.pwm_hz = 19048;
    hdr.f.bias_u = bu; hdr.f.bias_v = bv; hdr.f.bias_w = bw; hdr.f.cordic_offset = co; hdr.f.trig_aux = L2_PRE;
    hdr.f.battery_voltage_x1000 = 50123; hdr.f.erps_start = 150; hdr.f.start_ms = 98765;
    l2_slot_tail_t *t = (l2_slot_tail_t *) (void *) &hdr.b[200];
    t->evt.score = 211; t->evt.erps = 150; t->evt.pass = 4321; t->evt.ms = 98765; t->evt.id_mean = o.id_corr;
    t->evt.iq_mean = o.iq_corr;
    t->evt.iq_prev = -88; t->evt.level = 900; t->evt.frz_idx = (uint16_t) fz; t->evt.over_floor = 7; t->evt.duty = 99;
    t->evt.target = 20; t->evt.floor_lo = 150; t->evt.ring = 0; t->evt.poweron = 3;
    t->cnt_duty = 11; t->cnt_target = 12; t->missed = 13;
    t->kept_rej = 2;
    for (unsigned k = 0; k < 6u; k++) t->reserved[k] = 0u;
    t->form = L2_SLOT_FORM;
    printf("decode slot %s: the firmware's means Id %d Iq %d (eps %d)\n", path, o.id_corr, o.iq_corr, o.eps_q15);
    diag_save_t sv;
    diag_save_scan(&sv);
    arm(-1, -1);
    diag_save_start(&sv, 0, 1, 0, 1, now_ms);
    uint8_t rr = run_save(&sv, -1);
    CHECK(rr & DIAG_SAVE_R_CAP_OK, "the slot for decode.py (%s) was not saved (%02X)", path, rr);
    FILE *f = fopen(path, "wb");
    if (f) { fwrite(diag_host_flash, 1, sizeof(diag_host_flash), f); fclose(f); }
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
    // 4. two slots for decode.py (store_test_l2_run decodes them; l2_decode_check.py checks what it prints)
    l2_write_decode_slot("region_l2.bin", 0);
    l2_write_decode_slot("region_l2_shift.bin", -1);
    printf("L2 slots: one capture phase per Save; an L2 slot checked over its 14 pages (a histogram byte changed: invalid;\n"
           "  a byte past them: still valid), a capture of another image over its 32 (valid; its last page changed: invalid)\n");
}
