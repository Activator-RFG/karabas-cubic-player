// Fast Tracker v1.x (.ftc) player — exact port of ZXTune fmt_ftc.cpp + pl_ftc.cpp.
// Produces YM2149 register writes for the FPGA hardware AY pair.
#pragma once
#include "ZXTuneTables.h"

namespace ZXT_FTC {

static const uint32_t HDR_SIZE = 212; // 8+42+1+18 + 1+1+4+2+5 + 64 + 66 = 212
static const uint32_t SAMPLES_COUNT = 32;
static const uint32_t ORNAMENTS_COUNT = 33;
static const uint32_t MAX_PATTERNS = 32;
static const uint32_t MAX_PAT_LINES = 64;

struct SampleLine {
  uint8_t level;
  int8_t  vol_slide;
  uint8_t noise;
  uint8_t flags; // bit0=accNoise, bit1=noiseMask, bit2=accTone, bit3=toneMask, bit4=accEnv, bit5=enEnv
  uint16_t tone;
  int8_t  env_addon;
};

struct Sample {
  uint8_t size;
  uint8_t loop;
  SampleLine lines[64];
};

struct OrnamentLine {
  int8_t  note_addon;
  uint8_t noise_addon;
  uint8_t flags; // bit0=keepNote, bit1=keepNoise
};

struct Ornament {
  uint8_t size;
  uint8_t loop;
  OrnamentLine lines[64];
};

enum CmdMask {
  CF_HAS_EN    = 0x01,
  CF_EN        = 0x02,
  CF_HAS_NOTE  = 0x04,
  CF_HAS_SAM   = 0x08,
  CF_HAS_ORN   = 0x10,
  CF_HAS_VOL   = 0x20,
  CF_HAS_ENV   = 0x40,
  CF_HAS_NOENV = 0x80,
};

enum ExtCmd {
  EC_NONE = 0,
  EC_SLIDE = 1,
  EC_SLIDE_NOTE = 2,
};

struct Cell {
  uint8_t flags;
  uint8_t note;
  uint8_t sample;
  uint8_t ornament;
  uint8_t volume;
  uint8_t env_type;
  uint16_t env_tone;
  uint8_t has_noise;
  uint8_t noise;
  uint8_t ext_cmd;
  uint8_t slide_note_target;
  uint16_t slide_step;
};

struct PatternLine {
  uint8_t tempo; // 0 = unchanged
  Cell ch[3];
};

struct Pattern {
  uint8_t length;
  PatternLine lines[MAX_PAT_LINES];
};

struct PosEntry {
  uint8_t pat_idx;
  int8_t  trans;
};

struct Accum {
  int32_t val;
  void reset() { val = 0; }
  int32_t update(int32_t delta, bool acc) {
    int32_t r = val + delta;
    if (acc) val = r;
    return r;
  }
};

struct ToneSlider {
  int32_t sliding;
  int32_t glissade;
  int32_t dir;
  void reset() { sliding = glissade = dir = 0; }
  int32_t update() {
    sliding += glissade;
    if ((dir > 0 && sliding >= 0) || (dir < 0 && sliding < 0)) {
      sliding = 0;
      glissade = 0;
    }
    return sliding;
  }
};

struct ChanState {
  int32_t note;
  uint16_t envelope;
  bool env_enabled;
  uint8_t volume;
  int32_t vol_slide;
  int32_t noise;
  const Sample *sam;
  uint8_t sam_pos;
  const Ornament *orn;
  uint8_t orn_pos;
  Accum note_acc, tone_acc, noise_acc, sam_noise_acc, env_acc;
  int32_t tone_addon;
  ToneSlider slider;
};

struct State {
  ZXTArena arena;
  const uint16_t *ftab;
  uint8_t init_tempo;
  uint8_t order_len;
  uint8_t order_loop;
  PosEntry order[256];
  Sample *samples[SAMPLES_COUNT];
  Ornament *ornaments[ORNAMENTS_COUNT];
  Sample stub_sample;
  Ornament stub_ornament;
  Pattern *patterns[MAX_PATTERNS];
  uint32_t total_frames;
  uint32_t loop_frame;
  char title[48];

  // Runtime
  uint8_t cur_tempo;
  int8_t  cur_trans;
  uint32_t cur_pos;
  uint32_t cur_line;
  uint32_t cur_quirk;
  ChanState ch[3];
};

static bool find_base_addr(const uint8_t *d, uint32_t sz, uint32_t &out_base) {
  if (!d || sz < HDR_SIZE + 32) return false;
  uint8_t tempo = d[69];
  uint8_t loop = d[70];
  if (tempo < 3 || loop == 0xFF) return false;
  uint16_t pat_off = zxt_le16(d + 75);
  if (pat_off < HDR_SIZE + 3 || (uint32_t)pat_off + 8u > sz) return false;
  uint16_t sam0 = zxt_le16(d + 82);
  uint16_t orn0 = zxt_le16(d + 82 + 64);
  if (sam0 >= orn0) return false;

  uint32_t pat_data_addr = 0;
  for (uint32_t pos = pat_off; pos + 6u <= sz; pos += 6u) {
    uint16_t o0 = zxt_le16(d + pos);
    if (o0 == 0xFFFF) {
      uint32_t pat_data_off = pos + 2u;
      if (pat_data_addr >= pat_data_off) {
        out_base = pat_data_addr - pat_data_off;
        if (sam0 > out_base && orn0 > out_base &&
            (uint32_t)(sam0 - out_base) + 5u <= sz &&
            (uint32_t)(orn0 - out_base) + 5u <= sz) {
          return true;
        }
      }
      return false;
    } else if (pat_data_addr == 0 && o0 != 0) {
      pat_data_addr = o0;
    }
  }
  return false;
}

static bool check_header(const uint8_t *d, uint32_t sz) {
  if (!d || sz < HDR_SIZE + 32) return false;
  // Optional fast sanity: first position index < 32
  if (d[HDR_SIZE] >= MAX_PATTERNS) return false;
  uint32_t base = 0;
  return find_base_addr(d, sz, base);
}

static void parse_pattern(const uint8_t *d, uint32_t sz, uint32_t pat_tbl_off,
                          uint32_t base_addr, uint32_t pat_idx, Pattern *dst) {
  memset(dst, 0, sizeof(*dst));
  uint32_t p_entry = pat_tbl_off + pat_idx * 6u;
  if (p_entry + 6u > sz) { dst->length = 4; return; }
  uint32_t off[3], period[3] = {0, 0, 0}, cnt[3] = {0, 0, 0};
  for (int c = 0; c < 3; c++) {
    uint16_t addr = zxt_le16(d + p_entry + (uint32_t)c * 2u);
    if (addr < base_addr || (uint32_t)(addr - base_addr) >= sz) {
      dst->length = 4;
      return;
    }
    off[c] = (uint32_t)(addr - base_addr);
  }

  uint32_t line = 0;
  for (; line < MAX_PAT_LINES; line++) {
    uint32_t min_c = cnt[0];
    if (cnt[1] < min_c) min_c = cnt[1];
    if (cnt[2] < min_c) min_c = cnt[2];
    if (min_c > 0) {
      for (int c = 0; c < 3; c++) cnt[c] -= min_c;
      line += min_c;
      if (line >= MAX_PAT_LINES) { line = MAX_PAT_LINES; break; }
    }
    bool ok = true;
    for (int c = 0; c < 3; c++) {
      if (cnt[c]) continue;
      if (off[c] >= sz || (c == 0 && d[off[c]] == 0xFF)) { ok = false; break; }
    }
    if (!ok) break;

    for (int c = 0; c < 3; c++) {
      if (cnt[c]) { cnt[c]--; continue; }
      Cell &cell = dst->lines[line].ch[c];
      while (off[c] < sz) {
        uint8_t cmd = d[off[c]++];
        if (cmd <= 0x1F) {
          cell.flags |= CF_HAS_SAM;
          cell.sample = cmd;
        } else if (cmd <= 0x2F) {
          cell.flags |= CF_HAS_VOL;
          cell.volume = (uint8_t)(cmd - 0x20);
        } else if (cmd == 0x30) {
          cell.flags |= CF_HAS_EN;
          cell.flags &= (uint8_t)~CF_EN;
          period[c] = 0;
          break;
        } else if (cmd <= 0x3E) {
          if (off[c] + 2u <= sz) {
            cell.flags &= (uint8_t)~CF_HAS_NOENV;
            cell.flags |= CF_HAS_ENV;
            cell.env_type = (uint8_t)(cmd - 0x30);
            cell.env_tone = zxt_le16(d + off[c]);
            off[c] += 2u;
          }
        } else if (cmd == 0x3F) {
          cell.flags &= (uint8_t)~CF_HAS_ENV;
          cell.flags |= CF_HAS_NOENV;
        } else if (cmd <= 0x5F) {
          period[c] = (uint32_t)(cmd - 0x40);
          break;
        } else if (cmd <= 0xCB) {
          uint8_t n = (uint8_t)(cmd - 0x60);
          cell.flags |= CF_HAS_EN | CF_EN;
          if (cell.ext_cmd == EC_SLIDE_NOTE) {
            cell.slide_note_target = n;
          } else {
            cell.flags |= CF_HAS_NOTE;
            cell.note = n;
          }
          period[c] = 0;
          break;
        } else if (cmd <= 0xEC) {
          cell.flags |= CF_HAS_ORN;
          cell.ornament = (uint8_t)(cmd - 0xCC);
        } else if (cmd == 0xED) {
          if (off[c] + 2u <= sz) {
            cell.ext_cmd = EC_SLIDE;
            cell.slide_step = zxt_le16(d + off[c]);
            off[c] += 2u;
          }
        } else if (cmd == 0xEE) {
          if (off[c] < sz) {
            cell.ext_cmd = EC_SLIDE_NOTE;
            cell.slide_step = d[off[c]++];
          }
        } else if (cmd == 0xEF) {
          if (off[c] < sz) {
            cell.has_noise = 1;
            cell.noise = d[off[c]++];
          }
        } else {
          if (off[c] < sz) {
            uint8_t t = d[off[c]++];
            if (t >= 3) dst->lines[line].tempo = t;
          }
        }
      }
      cnt[c] = period[c];
    }
  }
  dst->length = (uint8_t)(line < 4 ? 4 : line);
}

static bool init_state(State *st, const uint8_t *d, uint32_t sz, bool is_slot1) {
  uint32_t base_addr = 0;
  if (!find_base_addr(d, sz, base_addr)) return false;
  st->arena.init(is_slot1);
  if (!st->arena.base) return false;

  // Note table sign at offset 50 (after "Module: "[8] + Title[42])
  uint8_t nt_sign = d[50];
  if (nt_sign == 1) st->ftab = ZXT_FTAB_ST;
  else if (nt_sign == 2) st->ftab = ZXT_FTAB_FT;
  else st->ftab = ZXT_FTAB_PT2;

  // Title (42 bytes at offset 8 if "Module: " present), trimmed both ends
  st->title[0] = 0;
  if (memcmp(d, "Module: ", 8) == 0) {
    int o = 0, i = 0;
    while (i < 42 && d[8 + i] == ' ') i++;
    for (; i < 42 && o < 46; i++) {
      uint8_t c = d[8 + i];
      if (c == 0) break;
      st->title[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
    }
    while (o > 0 && st->title[o - 1] == ' ') o--;
    st->title[o] = 0;
  }

  st->init_tempo = d[69];
  st->order_loop = d[70];
  uint16_t pat_tbl_off = zxt_le16(d + 75);

  // Positions starting at HDR_SIZE (212), terminated by 0xFF
  bool pat_used[MAX_PATTERNS];
  memset(pat_used, 0, sizeof(pat_used));
  st->order_len = 0;
  for (uint32_t p = HDR_SIZE; p + 2u <= pat_tbl_off && p + 2u <= sz && st->order_len < 255; p += 2u) {
    uint8_t pidx = d[p];
    if (pidx == 0xFF) break;
    if (pidx >= MAX_PATTERNS) pidx = 0;
    st->order[st->order_len].pat_idx = pidx;
    st->order[st->order_len].trans = (int8_t)d[p + 1u];
    st->order_len++;
    pat_used[pidx] = true;
  }
  if (st->order_len == 0) return false;
  if (st->order_loop >= st->order_len) st->order_loop = 0;

  // Parse used patterns
  for (uint32_t p = 0; p < MAX_PATTERNS; p++) {
    if (!pat_used[p]) continue;
    Pattern *pat = (Pattern *)st->arena.zalloc(sizeof(Pattern));
    if (!pat) return false;
    parse_pattern(d, sz, pat_tbl_off, base_addr, p, pat);
    st->patterns[p] = pat;
  }

  // Stub sample & ornament
  memset(&st->stub_sample, 0, sizeof(st->stub_sample));
  st->stub_sample.size = 1;
  st->stub_sample.loop = 0;
  st->stub_sample.lines[0].flags = 2 | 8; // noiseMask + toneMask
  memset(&st->stub_ornament, 0, sizeof(st->stub_ornament));
  st->stub_ornament.size = 1;
  st->stub_ornament.loop = 0;

  // Parse samples (32 offsets at byte 82)
  for (uint32_t s = 0; s < SAMPLES_COUNT; s++) {
    uint16_t raw = zxt_le16(d + 82 + s * 2u);
    if (raw < base_addr) continue;
    uint32_t off = (uint32_t)(raw - base_addr);
    if (off + 3u > sz) continue;
    uint32_t raw_sz = (uint32_t)d[off + 0] + 1u;
    uint32_t loop = d[off + 1];
    uint32_t llim = (uint32_t)d[off + 2] + 1u;
    if (llim > raw_sz) llim = raw_sz;
    if (llim > 64) llim = 64;
    if (off + 3u + llim * 5u > sz) {
      llim = (sz - (off + 3u)) / 5u;
    }
    if (llim == 0) continue;
    Sample *sam = (Sample *)st->arena.zalloc(sizeof(Sample));
    if (!sam) return false;
    sam->size = (uint8_t)llim;
    sam->loop = (uint8_t)(loop < llim ? loop : 0);
    for (uint32_t l = 0; l < llim; l++) {
      const uint8_t *lp = d + off + 3u + l * 5u;
      uint8_t nb = lp[0], tl = lp[1], th = lp[2], lv = lp[3];
      int8_t ea = (int8_t)lp[4];
      SampleLine &sl = sam->lines[l];
      sl.level = lv & 15;
      sl.vol_slide = (lv & 32) ? ((lv & 16) ? -1 : 1) : 0;
      sl.noise = nb & 31;
      sl.tone = (uint16_t)(((uint16_t)(th & 15) << 8) | tl);
      sl.env_addon = ea;
      sl.flags = (uint8_t)(
          ((nb & 128) ? 1 : 0) |
          ((nb & 64)  ? 2 : 0) |
          ((th & 128) ? 4 : 0) |
          ((th & 64)  ? 8 : 0) |
          ((lv & 128) ? 16 : 0) |
          ((lv & 64)  ? 32 : 0));
    }
    st->samples[s] = sam;
  }

  // Parse ornaments (33 offsets at byte 146)
  for (uint32_t k = 0; k < ORNAMENTS_COUNT; k++) {
    uint16_t raw = zxt_le16(d + 146 + k * 2u);
    if (raw < base_addr) continue;
    uint32_t off = (uint32_t)(raw - base_addr);
    if (off + 3u > sz) continue;
    uint32_t raw_sz = (uint32_t)d[off + 0] + 1u;
    uint32_t loop = d[off + 1];
    uint32_t llim = (uint32_t)d[off + 2] + 1u;
    if (llim > raw_sz) llim = raw_sz;
    if (llim > 64) llim = 64;
    if (off + 3u + llim * 2u > sz) {
      llim = (sz - (off + 3u)) / 2u;
    }
    if (llim == 0) continue;
    Ornament *orn = (Ornament *)st->arena.zalloc(sizeof(Ornament));
    if (!orn) return false;
    orn->size = (uint8_t)llim;
    orn->loop = (uint8_t)(loop < llim ? loop : 0);
    for (uint32_t l = 0; l < llim; l++) {
      const uint8_t *lp = d + off + 3u + l * 2u;
      orn->lines[l].noise_addon = lp[0] & 31;
      orn->lines[l].flags = (uint8_t)(((lp[0] & 64) ? 1 : 0) | ((lp[0] & 128) ? 2 : 0));
      orn->lines[l].note_addon = (int8_t)lp[1];
    }
    st->ornaments[k] = orn;
  }

  // Calculate total frames accounting for tempo changes
  uint8_t t = st->init_tempo;
  st->total_frames = 0;
  st->loop_frame = 0;
  for (uint32_t i = 0; i < st->order_len; i++) {
    if (i == st->order_loop) st->loop_frame = st->total_frames;
    Pattern *pat = st->patterns[st->order[i].pat_idx];
    uint32_t plen = pat ? pat->length : 4u;
    for (uint32_t l = 0; l < plen; l++) {
      if (pat && pat->lines[l].tempo >= 3) t = pat->lines[l].tempo;
      st->total_frames += t;
    }
  }
  if (st->total_frames == 0) return false;

  // Reset runtime state (exact pl_ftc.cpp Reset())
  st->cur_tempo = st->init_tempo;
  st->cur_trans = 0;
  st->cur_pos = 0;
  st->cur_line = 0;
  st->cur_quirk = 0;
  const Sample *s0 = st->samples[0] ? st->samples[0] : &st->stub_sample;
  const Ornament *o0 = st->ornaments[0] ? st->ornaments[0] : &st->stub_ornament;
  for (int c = 0; c < 3; c++) {
    memset(&st->ch[c], 0, sizeof(st->ch[c]));
    st->ch[c].volume = 15;
    st->ch[c].sam = s0;
    st->ch[c].sam_pos = s0->size; // disabled!
    st->ch[c].orn = o0;
    st->ch[c].orn_pos = 0;
  }
  return true;
}

static void tick(State *st, AYSongInfo *info) {
  if (!st || st->order_len == 0) return;
  ZXTTrackFrame tf;
  tf.begin(st->ftab);

  if (st->cur_quirk == 0) {
    if (st->cur_line == 0) {
      st->cur_trans = st->order[st->cur_pos].trans;
    }
    Pattern *pat = st->patterns[st->order[st->cur_pos].pat_idx];
    if (pat && st->cur_line < pat->length) {
      const PatternLine &pl = pat->lines[st->cur_line];
      if (pl.tempo >= 3) st->cur_tempo = pl.tempo;
      for (int c = 0; c < 3; c++) {
        const Cell &src = pl.ch[c];
        ChanState &dst = st->ch[c];
        if (src.flags & CF_HAS_EN) {
          if (src.flags & CF_EN) {
            dst.sam_pos = 0;
          } else {
            dst.sam_pos = dst.sam ? dst.sam->size : 1;
          }
          dst.sam_noise_acc.reset();
          dst.vol_slide = 0;
          dst.noise_acc.reset();
          dst.note_acc.reset();
          dst.orn_pos = 0;
          dst.tone_acc.reset();
          dst.env_acc.reset();
          dst.slider.reset();
        }
        if (src.flags & CF_HAS_NOTE) {
          dst.note = (int32_t)src.note + (int32_t)st->cur_trans;
        }
        if (src.flags & CF_HAS_SAM) {
          dst.sam = (src.sample < SAMPLES_COUNT && st->samples[src.sample]) ? st->samples[src.sample] : &st->stub_sample;
        }
        if (src.flags & CF_HAS_ORN) {
          dst.orn = (src.ornament < ORNAMENTS_COUNT && st->ornaments[src.ornament]) ? st->ornaments[src.ornament] : &st->stub_ornament;
          dst.orn_pos = 0;
          dst.noise_acc.reset();
          dst.note_acc.reset();
        }
        if (src.flags & CF_HAS_VOL) {
          dst.volume = src.volume;
        }
        if (src.flags & CF_HAS_ENV) {
          tf.set_env_type(src.env_type);
          dst.envelope = src.env_tone;
          dst.env_enabled = true;
        }
        if (src.flags & CF_HAS_NOENV) {
          dst.env_enabled = false;
        }
        if (src.has_noise) {
          dst.noise = src.noise;
        }
        if (src.ext_cmd == EC_SLIDE) {
          dst.slider.glissade = (int16_t)src.slide_step;
        } else if (src.ext_cmd == EC_SLIDE_NOTE) {
          int32_t slide = tf.sliding_diff(src.slide_note_target, dst.note);
          int32_t step = (int32_t)src.slide_step;
          dst.slider.sliding = slide;
          dst.slider.glissade = (slide >= 0) ? -step : step;
          dst.slider.dir = (slide >= 0) ? -1 : +1;
          dst.note = (int32_t)src.slide_note_target + (int32_t)st->cur_trans;
        }
      }
    }
  }

  // SynthesizeChannelsData (exact pl_ftc.cpp)
  for (int c = 0; c < 3; c++) {
    ChanState &dst = st->ch[c];
    const Ornament *orn = dst.orn ? dst.orn : &st->stub_ornament;
    const OrnamentLine &ol = orn->lines[dst.orn_pos < orn->size ? dst.orn_pos : 0];
    int32_t note_addon = dst.note_acc.update(ol.note_addon, (ol.flags & 1) != 0);
    int32_t noise_addon = dst.noise_acc.update(ol.noise_addon, (ol.flags & 2) != 0);
    if (++dst.orn_pos >= orn->size) dst.orn_pos = orn->loop;

    if (dst.sam && dst.sam_pos < dst.sam->size) {
      const SampleLine &sl = dst.sam->lines[dst.sam_pos];
      int32_t sam_noise = dst.sam_noise_acc.update(sl.noise, (sl.flags & 1) != 0);
      if (sl.flags & 2) {
        tf.disable_noise(c);
      } else {
        tf.set_noise(dst.noise + noise_addon + sam_noise);
      }
      dst.tone_addon = dst.tone_acc.update(sl.tone, (sl.flags & 4) != 0);
      if (sl.flags & 8) tf.disable_tone(c);

      dst.vol_slide += sl.vol_slide;
      int32_t volume = zxt_clamp((int32_t)sl.level + dst.vol_slide, 0, 15);
      uint32_t level = (((uint32_t)dst.volume * 17u + (dst.volume > 7 ? 1u : 0u)) * (uint32_t)volume + 128u) / 256u;
      tf.set_level(c, (int)level);

      int32_t env = dst.env_acc.update(sl.env_addon, (sl.flags & 16) != 0);
      if ((sl.flags & 32) && dst.env_enabled) {
        tf.enable_envelope(c);
        tf.set_env_tone((int32_t)dst.envelope - env);
      }

      if (++dst.sam_pos >= dst.sam->size) dst.sam_pos = dst.sam->loop;
    } else {
      tf.set_level(c, 0);
      tf.disable_tone(c);
      tf.disable_noise(c);
    }
    tf.set_tone_note(c, dst.note + note_addon, dst.tone_addon + dst.slider.update());
  }

  tf.emit(info, 0);

  // Advance track cursor
  if (++st->cur_quirk >= st->cur_tempo) {
    st->cur_quirk = 0;
    Pattern *pat = st->patterns[st->order[st->cur_pos].pat_idx];
    uint32_t plen = pat ? (uint32_t)pat->length : 4u;
    if (++st->cur_line >= plen) {
      st->cur_line = 0;
      if (++st->cur_pos >= st->order_len) {
        st->cur_pos = st->order_loop;
      }
    }
  }
}

} // namespace ZXT_FTC

static bool FTC_Detect(unsigned char *d, unsigned long sz) {
  return ZXT_FTC::check_header(d, (uint32_t)sz);
}

static void FTC_Init(AYSongInfo &info) {
  info.data = 0;
  ZXT_FTC::State *st = (ZXT_FTC::State *)calloc(1, sizeof(ZXT_FTC::State));
  if (!st) return;
  if (!ZXT_FTC::init_state(st, info.module, (uint32_t)info.module_len, &info == &ayi2)) {
    st->arena.release();
    free(st);
    return;
  }
  info.data = st;
  info.Length = st->total_frames;
  info.Loop = st->loop_frame;
  info.Name = st->title;
  ay_resetay(&info, 0);
}

static void FTC_GetInfo(AYSongInfo &info) { (void)info; }

static void FTC_Play(AYSongInfo &info) {
  ZXT_FTC::tick((ZXT_FTC::State *)info.data, &info);
}

static void FTC_Cleanup(AYSongInfo &info) {
  ZXT_FTC::State *st = (ZXT_FTC::State *)info.data;
  if (st) {
    st->arena.release();
    free(st);
    info.data = 0;
  }
}
