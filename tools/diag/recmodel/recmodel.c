/*
 * recmodel: the card motor's stand-in (border and rules: recmodel.h). Section numbers: specs/recording-cards-contract.md.
 */
#include <string.h>
#include "recmodel.h"

// the catalogue's recipes, version 2 (tools/cards/recording-catalogue.json; run.sh compares): 3 is reserved (G2)
const rm_recipe_t rm_recipes[] = {
  { 1, 2, 280, 0, 0 },   // STROKES, a formatter: 280 B/s, period 0
  { 2, 0, 13, 1, 255 },  // DRIVE, the 200 Hz pass: 13 B a frame
  { 4, 0, 13, 1, 255 },  // DRIVE-START: 13 B a frame
};
const uint8_t rm_nrecipes = sizeof(rm_recipes) / sizeof(rm_recipes[0]);

#define RM_RING      7936
#define RM_HEADER    64
#define RM_PAGE      256
#define RM_SIGNALS   19    // the catalogue's ids 1 .. 19, none retired
#define RM_PAGE_MS   20    // a page written and read back (the model's figure)
#define RM_PENDING_MS 500  // 4 -> 5: the standstill without a break, no Save running
#define RM_SAVED_MS  5000  // 6 -> 0 (10 s if no stop was needed)
#define RM_FAILED_MS 10000 // 7 -> 0
#define RM_SAVE_MS   600   // the ride record's Save (the model's figure; the motor's 0.7 - 0.9 s)
#define RM_BLOCKS    255   // the block index's end: an ARM then answered 5

void rm_init(rm_t *m, int16_t level, int16_t free_pages) {
  memset(m, 0, sizeof(*m));
  m->level = level;
  m->free = free_pages;
  m->stop_needed = true;
  m->session = 0x1234;
}

static const rm_recipe_t *rmRecipe(uint8_t id) {
  for (uint8_t i = 0; i < rm_nrecipes; i++)
    if (rm_recipes[i].id == id)
      return &rm_recipes[i];
  return NULL;
}

static bool rmSaveRuns(const rm_t *m) {
  return (m->save_ms > 0) || (m->state == 5);
}

// section 3: the parameters P4-P15 valid; the window's pages into *pages
static bool rmParamsOk(const uint8_t *p, uint16_t *pages) {
  const rm_recipe_t *r = rmRecipe(p[4]);
  uint8_t period = p[5], pre = p[6], len = p[7], sig = p[8], cmp = p[9] & 7, arming = (p[9] >> 3) & 3, end = p[9] >> 5;
  if (!r || (period < r->pmin) || (period > r->pmax) || (len < 1) || (end != 0) || (arming > 2) || (cmp > 4) || (p[15] != 0))
    return false;
  if ((sig == 0) ? (cmp != 0 || arming != 0) : (cmp == 0 || sig > RM_SIGNALS))
    return false;
  if ((pre > 0) && (sig == 0))
    return false;
  // section 5, "sizing": whole frames of F bytes, one each T ms, the pre and the length each by itself
  uint32_t t_ms = (r->source == 2) ? 100 : 5u * period, f = (r->source == 2) ? r->frame_or_bps / 10 : r->frame_or_bps;
  uint32_t frames = pre * 100u / t_ms + len * 100u / t_ms;
  if (!frames || (frames > RM_RING / f))
    return false;
  *pages = (uint16_t) ((RM_HEADER + frames * f + RM_PAGE - 1) / RM_PAGE);
  return true;
}

static void rmEnter(rm_t *m, uint8_t s) {
  m->state = s;
  m->t_ms = 0;
  m->false_ms = m->still_ms = m->hold_n = 0;
  m->armed = false;
}

static void rmArm(rm_t *m, const uint8_t *p, bool still) {
  uint16_t pages = 0;
  if ((m->state >= 1) && (m->state <= 5)) m->ans = 8;
  else if (rmSaveRuns(m)) m->ans = 2;
  else if (!still) m->ans = 1;
  else if (m->free < 0) m->ans = 5;
  else if (!rmParamsOk(p, &pages)) m->ans = 7;
  else if ((pages > m->free) || (m->block >= RM_BLOCKS)) m->ans = 5;
  else {
    m->ans = 0;
    m->card = p[0]; m->delay = p[1]; m->recipe = p[4]; m->period = p[5]; m->pre = p[6]; m->length = p[7];
    m->sig = p[8]; m->mode = p[9]; m->level_cmp = (uint16_t) (p[10] | (p[11] << 8)); m->hold = p[12];
    m->arm_t = p[13]; m->giveup = p[14]; m->p1 = p[15];
    m->pages = pages;
    m->result = 0;    // cleared by the next accepted ARM
    m->fails = 0;
    m->cut = false;
    m->prev_still = false; // (not the standstill of the card before)
    rmEnter(m, m->delay ? 1 : m->sig ? 2 : 3);
  }
}

static void rmDrop(rm_t *m, uint8_t arg) {
  if (arg > 1) m->ans = 4;
  else if (m->state == 5) m->ans = 2;
  else if ((m->state == 4) && (arg == 0)) m->ans = 8; // recorded: needs arg 1
  else {
    m->ans = 0;
    if ((m->state >= 1) && (m->state <= 4)) {
      m->result = -1;   // dropped (no cross)
      rmEnter(m, 0);
    }
  }
}

static void rmRun(rm_t *m, const uint8_t *rq, uint8_t n, bool still) {
  uint8_t cmd = rq[0], arg = rq[1];
  bool cards = m->level > 0;
  switch (cmd) {
    case RM_CMD_SAVE:
      if (cards && (arg == 2)) { m->ans = 4; return; } // a card image: the block Save retired
      if (rmSaveRuns(m)) m->ans = 2;
      else if (!still) m->ans = 1;
      else { m->ans = 0; m->save_state = 5; m->save_ms = RM_SAVE_MS; }
      return;
    case RM_CMD_ARM:
      if (!cards || (n != 4 + 16) || (arg != 0)) m->ans = 4;
      else rmArm(m, &rq[4], still);
      return;
    case RM_CMD_DROP:
      if (!cards || (n != 4)) m->ans = 4;
      else rmDrop(m, arg);
      return;
    default: // REC_KIND (retired in a card image), REC_DELETE (G2), anything else
      m->ans = 4;
      return;
  }
}

uint8_t rm_request(rm_t *m, const uint8_t *rq, uint8_t n, const rm_in_t *in, uint8_t *reply) {
  uint8_t cmd = (n >= 1) ? rq[0] : 0, seq = (n >= 3) ? rq[2] : 0, page = (n >= 4) ? rq[3] : 0;
  if (!m->ref) { // the reference: its seq stored, a command in it answered busy, never run
    m->ref = true;
    if (cmd) m->ans = 2;
    m->seen = seq;
  } else if (cmd && (seq != m->seen)) {
    m->seen = seq;
    rmRun(m, rq, n, in->still);
  }
  memset(reply, 0, 24);
  reply[0] = seq;
  reply[1] = (uint8_t) ((m->ans << 4) | m->save_state);
  reply[2] = page;
  reply[3] = 36;
  int16_t v[10] = { 0 };
  if ((page == 6) && (m->level > 0))
    rm_page6(m, v);
  for (int i = 0; i < 10; i++) {
    reply[4 + 2 * i] = (uint8_t) (v[i] & 0xff);
    reply[5 + 2 * i] = (uint8_t) ((uint16_t) v[i] >> 8);
  }
  return 24;
}

// WAITING (section 3, "Arming"; the hold): true when the trigger fires in this pass
static bool rmTrigger(rm_t *m, const rm_in_t *in) {
  uint8_t arming = (m->mode >> 3) & 3;
  uint32_t t = (uint32_t) m->arm_t * 100;
  switch (arming) {
    case 0: m->armed = true; break;
    case 1: // armed once the condition was false for T without a break; a broken hold keeps the arming
      if (!m->armed) {
        m->false_ms = in->cond ? 0 : m->false_ms + 5;
        if (m->false_ms >= t) m->armed = true;
        if (!m->armed) return false;
        if (!in->cond) return false;
      }
      break;
    default: // 2: armed while the standstill has lasted T and still held at the previous pass; lapses when it ends
      m->armed = m->prev_still && (m->still_ms >= t);
      m->still_ms = in->still ? m->still_ms + 5 : 0;
      m->prev_still = in->still;
      if (!m->armed && !m->hold_n) return false; // (a hold under way runs on the condition alone: contract, Arming)
      break;
  }
  if (!in->cond) { m->hold_n = 0; return false; }
  return ++m->hold_n > m->hold; // the hold: hold passes held after the first; the instant is the first pass
}

void rm_pass(rm_t *m, const rm_in_t *in) {
  m->t_ms += 5;
  if (m->save_ms && ((m->save_ms -= 5) == 0))
    m->save_state = 6;
  switch (m->state) {
    case 1: // DELAY: samples nothing
      if (m->t_ms >= (uint32_t) m->delay * 1000) {
        rmEnter(m, m->sig ? 2 : 3);
        m->prev_still = in->still; // the standstill seen in the delay's last pass counts as the previous pass
      }
      return;
    case 2: { // WAITING
      uint32_t give = (uint32_t) (m->giveup ? m->giveup : 30) * 10000;
      if (rmTrigger(m, in)) {
        uint32_t waited = m->t_ms - 5 * m->hold; // the trigger instant: the hold's first pass
        m->cut = waited < (uint32_t) m->pre * 100;
        rmEnter(m, 3);
        m->t_ms = 5 * m->hold; // the length counts from the instant, not from the hold's end
      } else if (m->t_ms >= give) {
        m->result = -2; // no trigger
        rmEnter(m, 7);
      }
      return;
    }
    case 3: // RECORDING
      if (m->t_ms >= (uint32_t) m->length * 100)
        rmEnter(m, 4);
      return;
    case 4: // PENDING: stop to save
      m->still_ms = (in->still && !rmSaveRuns(m)) ? m->still_ms + 5 : 0;
      if (m->still_ms >= RM_PENDING_MS) {
        rmEnter(m, 5);
        m->page_i = 0;
      }
      return;
    case 5: // SAVING, page by page
      if (m->t_ms < RM_PAGE_MS)
        return;
      m->t_ms = 0;
      if (!in->still) { m->moved_saves++; rmEnter(m, 4); return; } // moved: the window kept, retried at the next stop
      if (m->fail_next) {
        m->fail_next--;
        if (++m->fails >= 3) { m->result = -3; rmEnter(m, 7); }
        else rmEnter(m, 4);
        return;
      }
      if (++m->page_i >= m->pages) {
        m->free = (int16_t) (m->free - m->pages);
        m->result = ++m->block;
        rmEnter(m, 6);
      }
      return;
    case 6:
      if (m->t_ms >= (m->stop_needed ? RM_SAVED_MS : 2 * RM_SAVED_MS)) rmEnter(m, 0);
      return;
    case 7:
      if (m->t_ms >= RM_FAILED_MS) rmEnter(m, 0);
      return;
    default:
      return;
  }
}

void rm_page6(const rm_t *m, int16_t v[10]) {
  memset(v, 0, 10 * sizeof(int16_t));
  if (m->level <= 0)
    return;
  v[0] = m->level;
  v[1] = m->state;
  v[2] = (int16_t) ((m->stop_needed ? 1 : 0) | ((m->free >= 0) ? 2 : 0) | (rmSaveRuns(m) ? 4 : 0));
  v[3] = m->card;
  switch (m->state) {
    case 1: v[4] = (int16_t) (((uint32_t) m->delay * 1000 - m->t_ms + 999) / 1000); break;
    case 2: v[4] = (int16_t) (m->t_ms / 1000);
            v[5] = (int16_t) (((uint32_t) (m->giveup ? m->giveup : 30) * 10000 - m->t_ms + 999) / 1000); break;
    case 3: v[4] = (int16_t) (((uint32_t) m->length * 100 - m->t_ms + 999) / 1000); break;
    default: break;
  }
  v[6] = m->result;
  v[7] = m->free;
  v[8] = m->session;
  v[9] = m->wd_gap;
}
