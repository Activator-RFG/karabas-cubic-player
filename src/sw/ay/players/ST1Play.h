// Sound Tracker v1.x Uncompiled (.st1) player — exact port of ZXTune soundtracker.cpp.
// Populates ZXT_ST3::State directly and reuses ST3_Play / ST3_Cleanup / ST3_GetInfo!
#pragma once
#include "ST3Play.h"

static bool ST1_Detect(unsigned char *d, unsigned long sz) {
  if (!d || sz < 3009ul + 576ul) return false;
  // Length at 2462 (0..127), Tempo at 3007 (1..15), PatternsSize at 3008 (1..64)
  if (d[2462] > 127) return false;
  if (d[3007] < 1 || d[3007] > 15) return false;
  if (d[3008] < 1 || d[3008] > 64) return false;
  // Check first position pattern index in 1..32
  if (d[1950] < 1 || d[1950] > 32) return false;
  return true;
}

static uint8_t st1_conv_note(uint8_t note) {
  static const int8_t ht[16] = { -1, -1, 9, 10, 11, -1, 0, 1, 2, 3, 4, -1, 5, 6, 7, 8 };
  int8_t h = ht[(note & 0x78u) >> 3];
  if (h < 0) return 0;
  uint8_t n = (uint8_t)((int)h + 12 * (int)(note & 7u));
  return (n < 96u) ? n : 95u;
}

static void ST1_Init(AYSongInfo &info) {
  info.data = 0;
  if (!ST1_Detect(info.module, info.module_len)) return;
  const uint8_t *raw = info.module;
  uint32_t sz = (uint32_t)info.module_len;

  ZXT_ST3::State *st = (ZXT_ST3::State *)calloc(1, sizeof(ZXT_ST3::State));
  if (!st) return;
  st->arena.init(&info == &ayi2);

  st->tempo = raw[3007];
  if (st->tempo < 1) st->tempo = 3;
  uint8_t pat_size = raw[3008];
  if (pat_size < 1 || pat_size > 64) pat_size = 64;

  // Positions: 256 * 2 bytes at offset 1950, length = raw[2462] + 1
  uint16_t pos_cnt = (uint16_t)raw[2462] + 1u;
  if (pos_cnt > 256u) pos_cnt = 256u;
  st->order_len = pos_cnt;
  uint32_t max_pats_in_file = (sz - 3009u) / 576u;
  uint32_t pat_used_mask = 0;
  for (uint16_t i = 0; i < pos_cnt; i++) {
    uint8_t pi = raw[1950 + i * 2];
    pi = (pi > 0 && pi <= 32) ? (uint8_t)(pi - 1) : 0;
    st->order[i].pat_idx = pi;
    st->order[i].trans = (int8_t)raw[1950 + i * 2 + 1];
    if (pi < 32) pat_used_mask |= (1u << pi);
  }

  // Samples: 15 * 130 bytes at offset 0 (indices 1..15)
  for (int si = 1; si < 16; si++) {
    const uint8_t *rs = raw + (uint32_t)(si - 1) * 130u;
    ZXT_ST3::Sample *smp = (ZXT_ST3::Sample *)st->arena.zalloc(sizeof(ZXT_ST3::Sample));
    if (!smp) { st->arena.release(); free(st); return; }
    for (int k = 0; k < 32; k++) {
      smp->lines[k].level = rs[k] & 15u;
      uint8_t nb = rs[32 + k];
      smp->lines[k].noise = nb & 31u;
      smp->lines[k].noise_mask = (nb & 128u) != 0;
      smp->lines[k].env_mask = (nb & 64u) != 0;
      uint16_t eff = zxt_le16(rs + 64 + k * 2);
      int16_t ev = (int16_t)(eff & 0x0FFFu);
      smp->lines[k].effect = (eff & 0x1000u) ? ev : (int16_t)(-ev);
    }
    uint8_t lp = rs[128], lsz = rs[129];
    if (lp > 32) lp = 32;
    uint16_t lim = (uint16_t)lp + (uint16_t)lsz;
    if (lim > 32) lim = 32;
    smp->loop = lp;
    smp->loop_limit = (uint8_t)lim;
    st->samples[si] = smp;
  }

  // Ornaments: 16 * 32 bytes at offset 2463 (indices 0..15)
  for (int oi = 0; oi < 16; oi++) {
    const uint8_t *ro = raw + 2463u + (uint32_t)oi * 32u;
    ZXT_ST3::Ornament *orn = (ZXT_ST3::Ornament *)st->arena.zalloc(sizeof(ZXT_ST3::Ornament));
    if (!orn) { st->arena.release(); free(st); return; }
    for (int k = 0; k < 32; k++) orn->lines[k] = (int8_t)ro[k];
    st->ornaments[oi] = orn;
  }

  // Patterns: starting at offset 3009, 576 bytes each (64 rows * 3 ch * 3 bytes)
  for (uint32_t pi = 0; pi < 32; pi++) {
    if (!(pat_used_mask & (1u << pi))) continue;
    ZXT_ST3::Pattern *pat = (ZXT_ST3::Pattern *)st->arena.zalloc(sizeof(ZXT_ST3::Pattern));
    if (!pat) { st->arena.release(); free(st); return; }
    pat->length = pat_size;
    if (pi < max_pats_in_file) {
      const uint8_t *rp = raw + 3009u + pi * 576u;
      uint8_t cur_s[3] = {0,0,0}, cur_et[3] = {0,0,0}, cur_ev[3] = {0,0,0};
      for (int r = 0; r < pat_size; r++) {
        for (int c = 0; c < 3; c++) {
          const uint8_t *rc = rp + r * 9 + c * 3;
          uint8_t nb = rc[0], es = rc[1], eo = rc[2];
          ZXT_ST3::Cell &dst = pat->cells[r][c];
          if (nb & 128u) {
            dst.flags |= 1u; // rest (has_enabled=1, enabled=0)
            continue;
          }
          if (!(nb & 0x78u)) continue; // no note
          dst.flags |= (1u | 2u | 4u); // enabled + has_note
          dst.note = st1_conv_note(nb);
          uint8_t smp = es >> 4;
          if (smp && smp != cur_s[c]) { dst.flags |= 8u; dst.sample = smp; }
          cur_s[c] = smp;
          uint8_t fx = es & 15u;
          if (fx == 15) {
            dst.flags |= (16u | 64u);
            dst.ornament = eo & 15u;
            cur_et[c] = 0;
          } else if (fx == 8 || fx == 10 || fx == 12 || fx == 13 || fx == 14) {
            if (fx != cur_et[c] || eo != cur_ev[c]) {
              cur_et[c] = fx; cur_ev[c] = eo;
              dst.flags |= (16u | 32u);
              dst.ornament = 0;
              dst.env_type = fx;
              dst.env_tone = eo;
            }
          } else if (fx == 1) {
            dst.flags |= (16u | 64u);
            dst.ornament = 0;
            cur_et[c] = 0;
          }
        }
      }
    }
    st->patterns[pi] = pat;
  }

  st->total_frames = (uint32_t)pos_cnt * (uint32_t)pat_size * (uint32_t)st->tempo;
  strcpy(st->title, "Sound Tracker v1.x");
  st->cur_pos = 0; st->cur_line = 0; st->cur_quirk = 0;
  st->env_type = 0; st->env_tone = 0;
  for (int c = 0; c < 3; c++) st->ch[c].countdown = -1;
  info.data = st;
  info.Length = st->total_frames;
  info.Name = st->title;
  info.int_freq = 50;
}
