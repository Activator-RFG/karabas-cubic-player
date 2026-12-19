// Global Tracker v1.x (.gtr) player — exact port of ZXTune fmt_gtr.cpp + pl_gtr.cpp.
// Produces YM2149 register writes for the FPGA hardware AY pair.
#pragma once
#include "ZXTuneTables.h"

namespace ZXT_GTR {

static const uint32_t HDR_BASE_SIZE = 295; // 1+3+1+2+32+30+32+192+1+1 = 295, followed by Positions[Length]
static const uint32_t MAX_SAMPLES = 15;
static const uint32_t MAX_ORNAMENTS = 16;
static const uint32_t MAX_PATTERNS = 32;
static const uint32_t MAX_PAT_LINES = 64;

struct SampleLine {
  uint8_t level;
  uint8_t noise;
  uint8_t flags; // bit0=ToneMask, bit1=NoiseMask, bit2=EnvMask
  uint16_t vibrato;
};

struct Sample {
  uint8_t size;
  uint8_t loop;
  SampleLine lines[64];
};

struct Ornament {
  uint16_t size;
  uint16_t loop;
  int8_t lines[256];
};

struct Cell {
  uint8_t flags;     // bit0=has_enabled, bit1=enabled, bit2=has_note, bit3=has_sample, bit4=has_orn, bit5=has_vol, bit6=has_env, bit7=has_noenv
  uint8_t note;
  uint8_t sample;
  uint8_t ornament;
  uint8_t volume;
  uint8_t env_type;
  uint8_t env_tone;
};

struct Pattern {
  uint8_t length;
  Cell cells[MAX_PAT_LINES][3];
};

struct ChanState {
  bool enabled;
  bool envelope;
  uint8_t note;
  uint8_t sample;
  uint8_t pos_sam;
  uint8_t ornament;
  uint16_t pos_orn;
  uint8_t volume;
};

struct State {
  ZXTArena arena;
  uint8_t tempo;
  uint8_t order_len;
  uint8_t order_loop;
  uint8_t order[256];
  Sample *samples[MAX_SAMPLES];
  Ornament *ornaments[MAX_ORNAMENTS];
  Pattern *patterns[MAX_PATTERNS];
  uint32_t total_frames;
  uint32_t loop_frame;
  char title[40];

  // Runtime state
  uint32_t cur_pos;
  uint32_t cur_line;
  uint32_t cur_quirk;
  ChanState ch[3];
};

static bool check_header(const uint8_t *d, uint32_t sz) {
  if (!d || sz < 300) return false;
  uint8_t tempo = d[0];
  uint8_t ver = d[4];
  if (tempo < 3 || tempo > 15) return false;
  if (ver < 0x10 || ver > 0x12) return false;
  uint8_t len = d[293];
  uint8_t loop = d[294];
  if (len == 0 || loop >= len) return false;
  if (HDR_BASE_SIZE + (uint32_t)len >= sz) return false;
  uint8_t p0 = d[295];
  if ((p0 % 6) != 0 || p0 > 0xBA) return false;
  // Validate pattern/sample/ornament offsets against Address (UnfixDelta)
  uint16_t addr = zxt_le16(d + 5);
  uint32_t hdr_sz = HDR_BASE_SIZE + len;
  bool has_pat = false;
  for (uint32_t i = 0; i < len; i++) {
    uint8_t pe = d[295 + i];
    if ((pe % 6) != 0 || pe / 6 >= MAX_PATTERNS) return false;
    uint32_t pidx = pe / 6;
    for (int c = 0; c < 3; c++) {
      uint16_t o = zxt_le16(d + 101 + pidx * 6 + c * 2);
      if (o < addr + hdr_sz || (uint32_t)(o - addr) >= sz) return false;
    }
    has_pat = true;
  }
  return has_pat;
}

static void parse_pattern(const uint8_t *d, uint32_t sz, uint32_t addr, uint32_t hdr_sz,
                          bool new_ver, uint32_t pat_idx, Pattern *dst) {
  memset(dst, 0, sizeof(*dst));
  uint32_t off[3], period[3] = {0, 0, 0}, cnt[3] = {0, 0, 0};
  for (int c = 0; c < 3; c++) {
    uint16_t raw = zxt_le16(d + 101 + pat_idx * 6 + c * 2);
    if (raw < addr + hdr_sz || (uint32_t)(raw - addr) >= sz) {
      dst->length = 4;
      return;
    }
    off[c] = (uint32_t)(raw - addr);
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
    // HasLine check
    bool ok = true;
    for (int c = 0; c < 3; c++) {
      if (cnt[c]) continue;
      if (off[c] >= sz || (c == 0 && d[off[c]] == 0xFF)) { ok = false; break; }
    }
    if (!ok) break;

    for (int c = 0; c < 3; c++) {
      if (cnt[c]) { cnt[c]--; continue; }
      Cell &cell = dst->cells[line][c];
      period[c] = 0;
      while (off[c] < sz) {
        uint8_t cmd = d[off[c]++];
        if (cmd <= 0x5F) {
          cell.flags |= 0x07; // has_enabled + enabled + has_note
          cell.note = cmd;
          break;
        } else if (cmd <= 0x6F) {
          cell.flags |= 0x08;
          cell.sample = (uint8_t)(cmd - 0x60);
        } else if (cmd <= 0x7F) {
          cell.flags |= 0x10;
          cell.ornament = (uint8_t)(cmd - 0x70);
          if (new_ver) {
            cell.flags &= (uint8_t)~0x40;
            cell.flags |= 0x80;
          }
        } else if (cmd <= 0xBF) {
          period[c] = cmd - 0x80;
        } else if (cmd <= 0xCF) {
          if (off[c] < sz) {
            cell.flags &= (uint8_t)~0x80;
            cell.flags |= 0x40;
            cell.env_type = (uint8_t)(cmd - 0xC0);
            cell.env_tone = d[off[c]++];
          }
        } else if (cmd <= 0xDF) {
          break;
        } else if (cmd == 0xE0) {
          cell.flags |= 0x01; // has_enabled
          cell.flags &= (uint8_t)~0x02; // enabled = false
          if (new_ver) break;
        } else if (cmd <= 0xEF) {
          cell.flags |= 0x20;
          cell.volume = (uint8_t)(15 - (cmd - 0xE0));
        }
      }
      cnt[c] = period[c];
    }
  }
  dst->length = (uint8_t)(line < 4 ? 4 : line);
}

static bool init_state(State *st, const uint8_t *d, uint32_t sz, bool is_slot1) {
  if (!check_header(d, sz)) return false;
  st->arena.init(is_slot1);
  if (!st->arena.base) return false;

  st->tempo = d[0];
  bool new_ver = (d[4] != 0x10);
  uint16_t addr = zxt_le16(d + 5);
  st->order_len = d[293];
  st->order_loop = d[294];
  uint32_t hdr_sz = HDR_BASE_SIZE + st->order_len;

  // Title (32 bytes at offset 7)
  int o = 0;
  for (int i = 0; i < 32 && o < 38; i++) {
    uint8_t c = d[7 + i];
    if (c == 0) break;
    st->title[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  while (o > 0 && st->title[o - 1] == ' ') o--;
  st->title[o] = 0;

  // Positions
  bool pat_used[MAX_PATTERNS];
  memset(pat_used, 0, sizeof(pat_used));
  for (uint32_t i = 0; i < st->order_len; i++) {
    uint8_t pidx = d[295 + i] / 6;
    if (pidx >= MAX_PATTERNS) pidx = 0;
    st->order[i] = pidx;
    pat_used[pidx] = true;
  }

  // Parse used patterns
  for (uint32_t p = 0; p < MAX_PATTERNS; p++) {
    if (!pat_used[p]) continue;
    Pattern *pat = (Pattern *)st->arena.zalloc(sizeof(Pattern));
    if (!pat) return false;
    parse_pattern(d, sz, addr, hdr_sz, new_ver, p, pat);
    st->patterns[p] = pat;
  }

  // Parse samples (15 offsets at offset 39)
  for (uint32_t s = 0; s < MAX_SAMPLES; s++) {
    uint16_t raw = zxt_le16(d + 39 + s * 2);
    if (raw < addr + hdr_sz) continue;
    uint32_t off = (uint32_t)(raw - addr);
    if (off + 2 > sz) continue;
    uint8_t loop_b = d[off + 0];
    uint8_t size_b = d[off + 1];
    if ((loop_b & 3) || (size_b & 3)) continue;
    uint32_t nlines = (size_b ? size_b : 256u) / 4u;
    uint32_t avail = (sz - (off + 2)) / 4u;
    if (nlines > avail) nlines = avail;
    if (nlines == 0) continue;
    if (nlines > 64) nlines = 64;
    Sample *sam = (Sample *)st->arena.zalloc(sizeof(Sample));
    if (!sam) return false;
    sam->size = (uint8_t)nlines;
    sam->loop = (uint8_t)(loop_b / 4u);
    if (sam->loop >= sam->size) sam->loop = 0;
    for (uint32_t l = 0; l < nlines; l++) {
      const uint8_t *lp = d + off + 2 + l * 4;
      sam->lines[l].level = lp[0];
      uint8_t nf = lp[1];
      sam->lines[l].noise = nf & 31;
      sam->lines[l].flags = (uint8_t)(((nf & 32) ? 1 : 0) | ((nf & 64) ? 2 : 0) | ((nf & 128) ? 4 : 0));
      sam->lines[l].vibrato = zxt_le16(lp + 2);
    }
    st->samples[s] = sam;
  }

  // Parse ornaments (16 offsets at offset 69)
  for (uint32_t k = 0; k < MAX_ORNAMENTS; k++) {
    uint16_t raw = zxt_le16(d + 69 + k * 2);
    Ornament *orn = (Ornament *)st->arena.zalloc(sizeof(Ornament));
    if (!orn) return false;
    if (raw >= addr + hdr_sz) {
      uint32_t off = (uint32_t)(raw - addr);
      if (off + 2 <= sz) {
        uint32_t nlines = d[off + 1];
        uint32_t avail = sz - (off + 2);
        if (nlines > avail) nlines = avail;
        if (nlines > 256) nlines = 256;
        if (nlines > 0) {
          orn->size = (uint16_t)nlines;
          orn->loop = d[off + 0];
          if (orn->loop >= orn->size) orn->loop = 0;
          for (uint32_t l = 0; l < nlines; l++) {
            orn->lines[l] = (int8_t)d[off + 2 + l];
          }
        }
      }
    }
    if (orn->size == 0) {
      orn->size = 1;
      orn->loop = 0;
      orn->lines[0] = 0;
    }
    st->ornaments[k] = orn;
  }

  // Total duration
  st->total_frames = 0;
  st->loop_frame = 0;
  for (uint32_t i = 0; i < st->order_len; i++) {
    if (i == st->order_loop) st->loop_frame = st->total_frames;
    Pattern *pat = st->patterns[st->order[i]];
    st->total_frames += (pat ? (uint32_t)pat->length : 4u) * (uint32_t)st->tempo;
  }
  if (st->total_frames == 0) return false;

  st->cur_pos = 0;
  st->cur_line = 0;
  st->cur_quirk = 0;
  memset(st->ch, 0, sizeof(st->ch));
  return true;
}

static void tick(State *st, AYSongInfo *info) {
  if (!st || st->order_len == 0) return;
  ZXTTrackFrame tf;
  tf.begin(ZXT_FTAB_PT2); // TABLE_PROTRACKER3_ST == ZXT_FTAB_PT2 (identical 96 entries!)

  if (st->cur_quirk == 0) {
    Pattern *pat = st->patterns[st->order[st->cur_pos]];
    if (pat && st->cur_line < pat->length) {
      for (int c = 0; c < 3; c++) {
        const Cell &src = pat->cells[st->cur_line][c];
        ChanState &dst = st->ch[c];
        if (src.flags & 0x01) dst.enabled = (src.flags & 0x02) != 0;
        if (src.flags & 0x04) {
          dst.note = src.note;
          dst.pos_sam = 0;
          dst.pos_orn = 0;
        }
        if (src.flags & 0x08) dst.sample = src.sample;
        if (src.flags & 0x10) {
          dst.ornament = src.ornament;
          dst.pos_orn = 0;
        }
        if (src.flags & 0x20) dst.volume = src.volume;
        if (src.flags & 0x40) {
          tf.set_env_type(src.env_type);
          tf.set_env_tone(src.env_tone);
          dst.envelope = true;
        }
        if (src.flags & 0x80) {
          dst.envelope = false;
        }
      }
    }
  }

  uint8_t noise = 0;
  for (int c = 0; c < 3; c++) {
    ChanState &dst = st->ch[c];
    if (!dst.enabled) {
      tf.set_level(c, 0);
      tf.disable_tone(c);
      tf.disable_noise(c);
      continue;
    }
    const Sample *sam = (dst.sample < MAX_SAMPLES) ? st->samples[dst.sample] : 0;
    const Ornament *orn = (dst.ornament < MAX_ORNAMENTS) ? st->ornaments[dst.ornament] : 0;
    SampleLine sl = {0, 0, 3, 0};
    if (sam && sam->size > 0) {
      sl = sam->lines[dst.pos_sam < sam->size ? dst.pos_sam : 0];
    }
    int8_t orn_val = (orn && orn->size > 0) ? orn->lines[dst.pos_orn < orn->size ? dst.pos_orn : 0] : 0;

    int ht = zxt_clamp((int)dst.note + (int)orn_val, 0, 95);
    int freq = ((int)ZXT_FTAB_PT2[ht] + (int)sl.vibrato) & 0x0FFF;
    tf.set_tone_raw(c, freq);
    if (sl.flags & 1) tf.disable_tone(c);

    int lvl = zxt_clamp((int)sl.level - (int)dst.volume, 0, 255);
    tf.set_level(c, lvl & 0x0F);
    if (dst.envelope && (sl.flags & 4)) tf.enable_envelope(c);

    noise |= sl.noise;
    if (sl.flags & 2) tf.disable_noise(c);

    if (sam && sam->size > 0) {
      if (++dst.pos_sam >= sam->size) dst.pos_sam = sam->loop;
    }
    if (orn && orn->size > 0) {
      if (++dst.pos_orn >= orn->size) dst.pos_orn = orn->loop;
    }
  }
  tf.set_noise(noise);
  tf.emit(info, 0);

  // Advance track cursor
  if (++st->cur_quirk >= st->tempo) {
    st->cur_quirk = 0;
    Pattern *pat = st->patterns[st->order[st->cur_pos]];
    uint32_t plen = pat ? (uint32_t)pat->length : 4u;
    if (++st->cur_line >= plen) {
      st->cur_line = 0;
      if (++st->cur_pos >= st->order_len) {
        st->cur_pos = st->order_loop;
      }
    }
  }
}

} // namespace ZXT_GTR

static bool GTR_Detect(unsigned char *d, unsigned long sz) {
  return ZXT_GTR::check_header(d, (uint32_t)sz);
}

static void GTR_Init(AYSongInfo &info) {
  info.data = 0;
  ZXT_GTR::State *st = (ZXT_GTR::State *)calloc(1, sizeof(ZXT_GTR::State));
  if (!st) return;
  if (!ZXT_GTR::init_state(st, info.module, (uint32_t)info.module_len, &info == &ayi2)) {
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

static void GTR_GetInfo(AYSongInfo &info) { (void)info; }

static void GTR_Play(AYSongInfo &info) {
  ZXT_GTR::tick((ZXT_GTR::State *)info.data, &info);
}

static void GTR_Cleanup(AYSongInfo &info) {
  ZXT_GTR::State *st = (ZXT_GTR::State *)info.data;
  if (st) {
    st->arena.release();
    free(st);
    info.data = 0;
  }
}
