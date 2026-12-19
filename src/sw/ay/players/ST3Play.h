// Sound Tracker v3.x Compiled (.st3) player — exact port of ZXTune fmt_st3.cpp + pl_st.cpp.
// Produces YM2149 register writes for the FPGA hardware AY pair.
#pragma once
#include "ZXTuneTables.h"

namespace ZXT_ST3 {

static const uint32_t SAMPLE_SIZE = 32;
static const uint32_t ORNAMENT_SIZE = 32;
static const uint32_t MAX_SAMPLES = 16;
static const uint32_t MAX_ORNAMENTS = 16;
static const uint32_t MAX_PATTERNS = 32;
static const uint32_t MAX_PAT_LINES = 64;

struct SampleLine {
  uint8_t level;
  uint8_t noise;
  bool noise_mask;
  bool env_mask; // Note: ZXTune ST3 names RawSample::Line::GetToneMask() -> EnvelopeMask!
  int16_t effect;
};

struct Sample {
  uint8_t loop;
  uint8_t loop_limit;
  SampleLine lines[SAMPLE_SIZE];
};

struct Ornament {
  int8_t lines[ORNAMENT_SIZE];
};

struct Cell {
  uint8_t flags; // bit0=has_enabled, bit1=enabled, bit2=has_note, bit3=has_sample, bit4=has_orn, bit5=has_env, bit6=has_noenv
  uint8_t note;
  uint8_t sample;
  uint8_t ornament;
  uint8_t env_type;
  uint8_t env_tone;
};

struct Pattern {
  uint8_t length;
  Cell cells[MAX_PAT_LINES][3];
};

struct PosEntry {
  uint8_t pat_idx;
  int8_t trans;
};

struct ChanState {
  int16_t countdown; // -1 = silent, 0..32
  uint8_t position;  // 0..31
  uint8_t env_en;    // 0=off, 1=just triggered, 2=active (exact ZXTune EnvelopeState)
  uint8_t note;
  uint8_t sample;
  uint8_t ornament;
  bool has_sample;
  bool has_ornament;

  void cursor_next(const Sample *sam) {
    if (countdown < 0) return;
    countdown--;
    position = (uint8_t)((position + 1) & 0x1F);
    if (countdown == 0) {
      if (sam && sam->loop > 0) {
        position = sam->loop & 0x1F;
        int16_t len = (int16_t)sam->loop_limit - (int16_t)sam->loop + 1;
        countdown = len > 0 ? len : 1;
      } else {
        countdown = -1;
      }
    }
  }
};

struct State {
  ZXTArena arena;
  uint8_t tempo;
  uint16_t order_len;
  PosEntry order[256];
  Sample *samples[MAX_SAMPLES];
  Ornament *ornaments[MAX_ORNAMENTS];
  Pattern *patterns[MAX_PATTERNS];
  uint32_t total_frames;
  char title[40];

  // Runtime state
  uint32_t cur_pos;
  uint32_t cur_line;
  uint32_t cur_quirk;
  uint8_t env_type;
  uint8_t env_tone;
  ChanState ch[3];
};

static bool check_header(const uint8_t *d, uint32_t sz) {
  if (!d || sz < 128) return false;
  uint8_t tempo = d[0];
  if (tempo < 1 || tempo > 31) return false;
  uint16_t pos_off = zxt_le16(d + 1);
  uint16_t sam_off = zxt_le16(d + 3);
  uint16_t orn_off = zxt_le16(d + 5);
  uint16_t pat_off = zxt_le16(d + 7);
  if (pos_off < 9 || (uint32_t)pos_off + 3u > sz) return false;
  if (sam_off < 9 || (uint32_t)sam_off + 3u > sz) return false;
  if (orn_off < 9 || (uint32_t)orn_off + 3u > sz) return false;
  if (pat_off < 9 || (uint32_t)pat_off + 6u > sz) return false;
  uint8_t plen = d[pos_off];
  if (plen == 0 || (uint32_t)pos_off + 1u + (uint32_t)plen * 2u > sz) return false;
  uint8_t scnt = d[sam_off];
  if (scnt == 0 || scnt > MAX_SAMPLES || (uint32_t)sam_off + 1u + (uint32_t)scnt * 2u > sz) return false;
  uint8_t ocnt = d[orn_off];
  if (ocnt == 0 || ocnt > MAX_ORNAMENTS || (uint32_t)orn_off + 1u + (uint32_t)ocnt * 2u > sz) return false;
  // Validate position entries
  for (uint32_t i = 0; i < plen; i++) {
    uint8_t po = d[pos_off + 1u + i * 2u + 1u];
    if ((po % 6) != 0) return false;
    uint32_t pidx = po / 6u;
    if (pidx >= MAX_PATTERNS) return false;
    if ((uint32_t)pat_off + (pidx + 1u) * 6u > sz) return false;
  }
  return true;
}

static void parse_pattern(const uint8_t *d, uint32_t sz, uint32_t pat_off, uint32_t pat_idx, Pattern *dst) {
  memset(dst, 0, sizeof(*dst));
  uint32_t off[3], period[3] = {0, 0, 0}, cnt[3] = {0, 0, 0};
  for (int c = 0; c < 3; c++) {
    uint16_t o = zxt_le16(d + pat_off + pat_idx * 6u + (uint32_t)c * 2u);
    if (o >= sz) { dst->length = 4; return; }
    off[c] = o;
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
      Cell &cell = dst->cells[line][c];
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
          cell.flags |= 0x10 | 0x40; // has_orn + has_noenv
          cell.flags &= (uint8_t)~0x20;
          cell.ornament = (uint8_t)(cmd - 0x70);
        } else if (cmd == 0x80) {
          cell.flags |= 0x01; // has_enabled
          cell.flags &= (uint8_t)~0x02; // enabled = false
          break;
        } else if (cmd == 0x81) {
          break;
        } else if (cmd == 0x82) {
          cell.flags |= 0x10 | 0x40;
          cell.flags &= (uint8_t)~0x20;
          cell.ornament = 0;
        } else if (cmd <= 0x8E) {
          cell.flags |= 0x10 | 0x20;
          cell.flags &= (uint8_t)~0x40;
          cell.ornament = 0;
          cell.env_type = (uint8_t)(cmd - 0x80);
          cell.env_tone = (off[c] < sz) ? d[off[c]++] : 0;
        } else {
          period[c] = (uint32_t)((cmd - 0xA1) & 0xFF);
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
  uint16_t pos_off = zxt_le16(d + 1);
  uint16_t sam_off = zxt_le16(d + 3);
  uint16_t orn_off = zxt_le16(d + 5);
  uint16_t pat_off = zxt_le16(d + 7);

  // Optional KSA ID at offset 9 (28 bytes ID + 27 bytes Title)
  st->title[0] = 0;
  if (sz >= 64 && memcmp(d + 9, "KSA SOFTWARE COMPILATION OF ", 28) == 0) {
    int o = 0;
    for (int i = 0; i < 27 && o < 38; i++) {
      uint8_t c = d[9 + 28 + i];
      if (c == 0) break;
      st->title[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
    }
    while (o > 0 && st->title[o - 1] == ' ') o--;
    st->title[o] = 0;
  }

  // Positions
  st->order_len = d[pos_off];
  bool pat_used[MAX_PATTERNS];
  memset(pat_used, 0, sizeof(pat_used));
  for (uint32_t i = 0; i < st->order_len; i++) {
    st->order[i].trans = (int8_t)d[pos_off + 1u + i * 2u];
    uint8_t pidx = d[pos_off + 1u + i * 2u + 1u] / 6u;
    if (pidx >= MAX_PATTERNS) pidx = 0;
    st->order[i].pat_idx = pidx;
    pat_used[pidx] = true;
  }

  // Patterns
  for (uint32_t p = 0; p < MAX_PATTERNS; p++) {
    if (!pat_used[p]) continue;
    Pattern *pat = (Pattern *)st->arena.zalloc(sizeof(Pattern));
    if (!pat) return false;
    parse_pattern(d, sz, pat_off, p, pat);
    st->patterns[p] = pat;
  }

  // Samples (count + offsets to 130-byte RawSample)
  uint8_t scnt = d[sam_off];
  for (uint32_t s = 0; s < scnt && s < MAX_SAMPLES; s++) {
    uint16_t off = zxt_le16(d + sam_off + 1u + s * 2u);
    if ((uint32_t)off + 130u > sz) continue;
    Sample *sam = (Sample *)st->arena.zalloc(sizeof(Sample));
    if (!sam) return false;
    uint8_t loop = d[off + 0];
    uint8_t llim = d[off + 1];
    sam->loop = loop < SAMPLE_SIZE ? loop : (uint8_t)SAMPLE_SIZE;
    uint32_t sum = (uint32_t)loop + (uint32_t)llim;
    sam->loop_limit = sum < SAMPLE_SIZE ? (uint8_t)sum : (uint8_t)SAMPLE_SIZE;
    for (uint32_t l = 0; l < SAMPLE_SIZE; l++) {
      const uint8_t *lp = d + off + 2u + l * 4u;
      sam->lines[l].effect = zxt_sle16(lp + 0);
      uint8_t lm = lp[2];
      sam->lines[l].level = lm & 0x0F;
      sam->lines[l].noise_mask = (lm & 0x80) != 0;
      sam->lines[l].env_mask = (lm & 0x10) != 0;
      sam->lines[l].noise = lp[3];
    }
    st->samples[s] = sam;
  }

  // Ornaments (count + offsets to 32-byte RawOrnament)
  uint8_t ocnt = d[orn_off];
  for (uint32_t k = 0; k < ocnt && k < MAX_ORNAMENTS; k++) {
    uint16_t off = zxt_le16(d + orn_off + 1u + k * 2u);
    if ((uint32_t)off + ORNAMENT_SIZE > sz) continue;
    Ornament *orn = (Ornament *)st->arena.zalloc(sizeof(Ornament));
    if (!orn) return false;
    for (uint32_t l = 0; l < ORNAMENT_SIZE; l++) {
      orn->lines[l] = (int8_t)d[off + l];
    }
    st->ornaments[k] = orn;
  }

  // Total duration
  st->total_frames = 0;
  for (uint32_t i = 0; i < st->order_len; i++) {
    Pattern *pat = st->patterns[st->order[i].pat_idx];
    st->total_frames += (pat ? (uint32_t)pat->length : 4u) * (uint32_t)st->tempo;
  }
  if (st->total_frames == 0) return false;

  st->cur_pos = 0;
  st->cur_line = 0;
  st->cur_quirk = 0;
  st->env_type = 0;
  st->env_tone = 0;
  for (int c = 0; c < 3; c++) {
    st->ch[c].countdown = -1;
    st->ch[c].position = 0;
    st->ch[c].env_en = 0;
    st->ch[c].note = 0;
    st->ch[c].sample = 0;
    st->ch[c].ornament = 0;
    st->ch[c].has_sample = false;
    st->ch[c].has_ornament = false;
  }
  return true;
}

static void tick(State *st, AYSongInfo *info) {
  if (!st || st->order_len == 0) return;
  ZXTTrackFrame tf;
  tf.begin(ZXT_FTAB_ST);

  if (st->cur_quirk == 0) {
    Pattern *pat = st->patterns[st->order[st->cur_pos].pat_idx];
    if (pat && st->cur_line < pat->length) {
      for (int c = 0; c < 3; c++) {
        const Cell &src = pat->cells[st->cur_line][c];
        ChanState &dst = st->ch[c];
        if (src.flags & 0x01) {
          bool en = (src.flags & 0x02) != 0;
          dst.countdown = en ? 32 : -1;
        }
        if (src.flags & 0x04) {
          dst.note = src.note;
          dst.position = 0;
        }
        if (src.flags & 0x08) {
          dst.sample = src.sample;
          dst.has_sample = true;
        }
        if (src.flags & 0x10) {
          dst.ornament = src.ornament;
          dst.has_ornament = true;
        }
        if (src.flags & 0x20) {
          dst.env_en = 1;
          st->env_type = src.env_type;
          st->env_tone = src.env_tone;
        }
        if (src.flags & 0x40) {
          dst.env_en = 0;
        }
      }
    }
  }

  // SynthesizeChannelsData — exact ZXTune pl_st.cpp StateCursor + EnvelopeState
  int8_t trans = st->order[st->cur_pos].trans;
  for (int c = 0; c < 3; c++) {
    ChanState &dst = st->ch[c];
    const Sample *sam = (dst.has_sample && dst.sample < MAX_SAMPLES) ? st->samples[dst.sample] : 0;
    const Ornament *orn = (dst.has_ornament && dst.ornament < MAX_ORNAMENTS) ? st->ornaments[dst.ornament] : 0;

    ChanState next_st = dst;
    next_st.cursor_next(sam);
    if (next_st.countdown < 0) {
      tf.set_level(c, 0);
      tf.disable_tone(c);
      tf.disable_noise(c);
      continue;
    }

    uint8_t next_pos = (uint8_t)((next_st.position - 1) & 0x1F);
    SampleLine sl = {0, 0, true, true, 0}; // stub sample line
    if (sam) sl = sam->lines[next_pos];
    int8_t orn_val = orn ? orn->lines[next_pos] : 0;

    tf.set_level(c, sl.level);
    int ht = (int)dst.note + (int)orn_val + (int)trans;
    tf.set_tone_note(c, ht, sl.effect);

    if (sl.env_mask) tf.disable_tone(c);
    if (sl.noise_mask) {
      tf.disable_noise(c);
    } else {
      tf.set_noise(sl.noise);
    }
    if (dst.env_en) {
      tf.enable_envelope(c);
    }
  }

  if (st->env_type != 0) {
    tf.set_env_type(st->env_type);
    tf.set_env_tone(st->env_tone);
  }

  // IterateState (exact pl_st.cpp)
  for (int c = 0; c < 3; c++) {
    ChanState &dst = st->ch[c];
    const Sample *sam = (dst.has_sample && dst.sample < MAX_SAMPLES) ? st->samples[dst.sample] : 0;
    dst.cursor_next(sam);
    if (dst.countdown >= 0) {
      if (dst.env_en == 2) {
        st->env_type = 0;
      } else if (dst.env_en == 1) {
        dst.env_en = 2;
        st->env_type = 0;
      }
    }
  }

  tf.emit(info, 0);

  // Advance track cursor
  if (++st->cur_quirk >= st->tempo) {
    st->cur_quirk = 0;
    Pattern *pat = st->patterns[st->order[st->cur_pos].pat_idx];
    uint32_t plen = pat ? (uint32_t)pat->length : 4u;
    if (++st->cur_line >= plen) {
      st->cur_line = 0;
      if (++st->cur_pos >= st->order_len) {
        st->cur_pos = 0;
      }
    }
  }
}

} // namespace ZXT_ST3

static bool ST3_Detect(unsigned char *d, unsigned long sz) {
  return ZXT_ST3::check_header(d, (uint32_t)sz);
}

static void ST3_Init(AYSongInfo &info) {
  info.data = 0;
  ZXT_ST3::State *st = (ZXT_ST3::State *)calloc(1, sizeof(ZXT_ST3::State));
  if (!st) return;
  if (!ZXT_ST3::init_state(st, info.module, (uint32_t)info.module_len, &info == &ayi2)) {
    st->arena.release();
    free(st);
    return;
  }
  info.data = st;
  info.Length = st->total_frames;
  info.Loop = 0;
  info.Name = st->title;
  ay_resetay(&info, 0);
}

static void ST3_GetInfo(AYSongInfo &info) { (void)info; }

static void ST3_Play(AYSongInfo &info) {
  ZXT_ST3::tick((ZXT_ST3::State *)info.data, &info);
}

static void ST3_Cleanup(AYSongInfo &info) {
  ZXT_ST3::State *st = (ZXT_ST3::State *)info.data;
  if (st) {
    st->arena.release();
    free(st);
    info.data = 0;
  }
}
