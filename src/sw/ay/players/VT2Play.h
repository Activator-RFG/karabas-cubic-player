// Vortex Tracker II text (.vt2 / .txt) player — exact port of ZXTune fmt_vt2.cpp + vortex.cpp + pl_pt3.cpp.
// Supports both single-chip and dual-[Module] TurboSound .vt2 files on the FPGA dual YM2149.
#pragma once
#include "ZXTuneTables.h"

namespace ZXT_VT2 {

static const uint32_t MAX_SAMPLES = 32;
static const uint32_t MAX_ORNAMENTS = 16;
static const uint32_t MAX_PATTERNS = 256;
static const uint32_t MAX_PAT_LINES = 256;
static const uint32_t MAX_SAM_LINES = 64;
static const uint32_t MAX_ORN_LINES = 64;
static const uint32_t LIMITER = 0xFFFFFFFFu;

// Exact PT3 3.3-3.4 volume table (vortex.cpp)
static const uint8_t VOL_33_34[256] = {
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,
  0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x02,0x02,0x02,0x02,0x02,
  0x00,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x02,0x02,0x02,0x02,0x03,0x03,0x03,0x03,
  0x00,0x00,0x00,0x00,0x01,0x01,0x01,0x02,0x02,0x02,0x03,0x03,0x03,0x04,0x04,0x04,
  0x00,0x00,0x00,0x01,0x01,0x01,0x02,0x02,0x03,0x03,0x03,0x04,0x04,0x04,0x05,0x05,
  0x00,0x00,0x00,0x01,0x01,0x02,0x02,0x03,0x03,0x03,0x04,0x04,0x05,0x05,0x06,0x06,
  0x00,0x00,0x01,0x01,0x02,0x02,0x03,0x03,0x04,0x04,0x05,0x05,0x06,0x06,0x07,0x07,
  0x00,0x00,0x01,0x01,0x02,0x02,0x03,0x03,0x04,0x05,0x05,0x06,0x06,0x07,0x07,0x08,
  0x00,0x00,0x01,0x01,0x02,0x03,0x03,0x04,0x05,0x05,0x06,0x06,0x07,0x08,0x08,0x09,
  0x00,0x00,0x01,0x02,0x02,0x03,0x04,0x04,0x05,0x06,0x06,0x07,0x08,0x08,0x09,0x0a,
  0x00,0x00,0x01,0x02,0x03,0x03,0x04,0x05,0x06,0x06,0x07,0x08,0x09,0x09,0x0a,0x0b,
  0x00,0x00,0x01,0x02,0x03,0x04,0x04,0x05,0x06,0x07,0x08,0x08,0x09,0x0a,0x0b,0x0c,
  0x00,0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,
  0x00,0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,
  0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f
};

// Exact PT3 3.5+ volume table (vortex.cpp)
static const uint8_t VOL_35[256] = {
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,
  0x00,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x02,0x02,0x02,0x02,
  0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x02,0x02,0x02,0x02,0x02,0x03,0x03,0x03,
  0x00,0x00,0x01,0x01,0x01,0x01,0x02,0x02,0x02,0x02,0x03,0x03,0x03,0x03,0x04,0x04,
  0x00,0x00,0x01,0x01,0x01,0x02,0x02,0x02,0x03,0x03,0x03,0x04,0x04,0x04,0x05,0x05,
  0x00,0x00,0x01,0x01,0x02,0x02,0x02,0x03,0x03,0x04,0x04,0x04,0x05,0x05,0x06,0x06,
  0x00,0x00,0x01,0x01,0x02,0x02,0x03,0x03,0x04,0x04,0x05,0x05,0x06,0x06,0x07,0x07,
  0x00,0x01,0x01,0x02,0x02,0x03,0x03,0x04,0x04,0x05,0x05,0x06,0x06,0x07,0x07,0x08,
  0x00,0x01,0x01,0x02,0x02,0x03,0x04,0x04,0x05,0x05,0x06,0x07,0x07,0x08,0x08,0x09,
  0x00,0x01,0x01,0x02,0x03,0x03,0x04,0x05,0x05,0x06,0x07,0x07,0x08,0x09,0x09,0x0a,
  0x00,0x01,0x01,0x02,0x03,0x04,0x04,0x05,0x06,0x07,0x07,0x08,0x09,0x0a,0x0a,0x0b,
  0x00,0x01,0x02,0x02,0x03,0x04,0x05,0x06,0x06,0x07,0x08,0x09,0x0a,0x0a,0x0b,0x0c,
  0x00,0x01,0x02,0x03,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0a,0x0b,0x0c,0x0d,
  0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,
  0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f
};

struct SampleLine {
  int16_t tone_off;
  int16_t noise_env_off;
  uint8_t level;
  int8_t  vol_slide;
  uint8_t flags; // bit0=toneMask, bit1=noiseMask, bit2=envMask, bit3=keepTone, bit4=keepNoiseEnv
};

struct Sample {
  uint8_t size;
  uint8_t loop;
  SampleLine lines[MAX_SAM_LINES];
};

struct Ornament {
  uint8_t size;
  uint8_t loop;
  int8_t lines[MAX_ORN_LINES];
};

enum CellFlags {
  VF_HAS_EN    = 0x01,
  VF_EN        = 0x02,
  VF_HAS_NOTE  = 0x04,
  VF_HAS_SAM   = 0x08,
  VF_HAS_ORN   = 0x10,
  VF_HAS_VOL   = 0x20,
  VF_HAS_ENV   = 0x40,
  VF_HAS_NOENV = 0x80,
};

enum CmdType {
  VC_NONE = 0,
  VC_GLISS_UP = 1,
  VC_GLISS_DN = 2,
  VC_GLISS_NOTE = 3,
  VC_SAM_OFF = 4,
  VC_ORN_OFF = 5,
  VC_VIBRATE = 6,
  VC_ENV_UP = 9,
  VC_ENV_DN = 10,
};

struct Cell {
  uint8_t flags;
  uint8_t note;     // or target note if cmd == VC_GLISS_NOTE
  uint8_t sample;
  uint8_t orn_vol;  // hi4 = ornament, lo4 = volume
  uint8_t env_type;
  uint8_t cmd;
  uint8_t cmd_p1;
  uint8_t cmd_p2;
};

struct PatternLine {
  uint16_t env_base;
  uint8_t  noise_base;
  uint8_t  tempo; // 0 = unchanged
  Cell ch[3];
};

struct Pattern {
  uint16_t length;
  PatternLine *lines;
};

struct Slider {
  uint32_t period;
  int32_t  value;
  uint32_t counter;
  int32_t  delta;
  void reset() { counter = 0; value = 0; }
  bool update() {
    if (counter && !--counter) {
      value += delta;
      counter = period;
      return true;
    }
    return false;
  }
};

struct ChanState {
  bool enabled;
  bool envelope;
  uint32_t note;
  uint32_t sample;
  uint32_t pos_sam;
  uint32_t ornament;
  uint32_t pos_orn;
  uint32_t volume;
  int32_t  vol_slide;
  Slider   tone_slider;
  uint32_t slide_target;
  int32_t  slide_delta;
  int32_t  tone_acc;
  int32_t  env_sliding;
  int32_t  noise_sliding;
  uint32_t vib_cnt;
  uint32_t vib_on;
  uint32_t vib_off;
};

struct State {
  ZXTArena arena;
  uint8_t version;
  uint8_t note_table;
  const uint16_t *ftab;
  const uint8_t  *vtab;
  uint8_t init_tempo;
  uint16_t int_freq;
  uint16_t order_len;
  uint16_t order_loop;
  uint8_t order[256];
  Sample *samples[MAX_SAMPLES];
  Ornament *ornaments[MAX_ORNAMENTS];
  Sample stub_sample;
  Ornament stub_ornament;
  Pattern patterns[MAX_PATTERNS];
  uint32_t total_frames;
  uint32_t loop_frame;
  char title[64];

  // Runtime
  uint8_t cur_tempo;
  uint32_t cur_pos;
  uint32_t cur_line;
  uint32_t cur_quirk;
  uint32_t env_base;
  Slider   env_slider;
  uint32_t noise_base;
  uint32_t noise_addon;
  ChanState ch[3];
};

static inline int hex_val(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return -1;
}

static inline int sample_char_val(char c) {
  if (c == '.') return 0;
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'Z') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'z') return 10 + (c - 'a');
  return 0;
}

static inline int dot_hex(char c) {
  if (c == '.') return 0;
  int v = hex_val(c);
  return v >= 0 ? v : 0;
}

static inline int parse_hex_u(const char *s, int n) {
  int v = 0;
  for (int i = 0; i < n; i++) v = (v << 4) | dot_hex(s[i]);
  return v;
}

static inline int parse_hex_s(const char *s, int n) {
  bool neg = (s[0] == '-');
  int v = 0;
  for (int i = 1; i <= n; i++) {
    int h = hex_val(s[i]);
    if (h < 0) h = 0;
    v = (v << 4) | h;
  }
  return neg ? -v : v;
}

static inline int parse_dec_s(const char *&p, const char *end) {
  bool neg = false;
  if (p < end && *p == '-') { neg = true; p++; }
  else if (p < end && *p == '+') { p++; }
  int v = 0;
  while (p < end && *p >= '0' && *p <= '9') {
    v = v * 10 + (*p - '0');
    p++;
  }
  return neg ? -v : v;
}

static bool read_line(const char *&cur, const char *end, const char *&ls, const char *&le) {
  if (cur >= end) return false;
  ls = cur;
  while (cur < end && *cur != '\n' && *cur != '\r') cur++;
  le = cur;
  if (cur < end && *cur == '\r') cur++;
  if (cur < end && *cur == '\n') cur++;
  while (le > ls && (le[-1] == ' ' || le[-1] == '\t')) le--;
  return true;
}

static bool starts_with(const char *s, const char *e, const char *pfx) {
  while (*pfx) {
    if (s >= e || *s != *pfx) return false;
    s++; pfx++;
  }
  return true;
}

static int parse_section_idx(const char *ls, const char *le, const char *pfx) {
  size_t plen = strlen(pfx);
  if ((size_t)(le - ls) <= plen + 1) return -1;
  if (!starts_with(ls, le, pfx)) return -1;
  if (le[-1] != ']') return -1;
  const char *p = ls + plen;
  const char *q = le - 1;
  if (p >= q) return -1;
  int v = 0;
  while (p < q) {
    if (*p < '0' || *p > '9') return -1;
    v = v * 10 + (*p - '0');
    p++;
  }
  return v;
}

static int parse_note(const char *s) {
  static const char *const NAMES[12] = {
    "C-","C#","D-","D#","E-","F-","F#","G-","G#","A-","A#","B-"
  };
  if (s[0] == '-' && s[1] == '-' && s[2] == '-') return -1; // empty
  if (s[0] == 'R' && s[1] == '-' && s[2] == '-') return -2; // rest
  char c0 = (s[0] >= 'a' && s[0] <= 'z') ? (char)(s[0] - 32) : s[0];
  char c1 = s[1];
  int ht = -1;
  for (int i = 0; i < 12; i++) {
    if (NAMES[i][0] == c0 && NAMES[i][1] == c1) { ht = i; break; }
  }
  if (ht < 0 || s[2] < '1' || s[2] > '8') return -1;
  return (s[2] - '1') * 12 + ht;
}

static const uint16_t *select_ftab(uint8_t table, uint8_t ver) {
  switch (table) {
    case 0: return ver <= 3 ? ZXT_FTAB_PT3_3 : ZXT_FTAB_PT3_4;
    case 1: return ZXT_FTAB_PT2; // TABLE_PROTRACKER3_ST
    case 2: return ver <= 3 ? ZXT_FTAB_PT3_3_ASM : ZXT_FTAB_PT3_4_ASM;
    case 3: return ver <= 3 ? ZXT_FTAB_PT3_3_REAL : ZXT_FTAB_PT3_4_REAL;
    case 4: return ZXT_FTAB_NATURAL;
    default: return ZXT_FTAB_PT3_4;
  }
}

static bool detect_vt2(const uint8_t *d, uint32_t sz) {
  if (!d || sz < 64) return false;
  const char *p = (const char *)d;
  const char *end = p + (sz > 1024 ? 1024 : sz);
  // Skip UTF-8 BOM or leading whitespace/newlines
  if (sz >= 3 && d[0] == 0xEF && d[1] == 0xBB && d[2] == 0xBF) p += 3;
  while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
  return (end - p >= 8) && memcmp(p, "[Module]", 8) == 0;
}

static bool parse_one_module(State *st, const char *&cur, const char *end, bool is_slot1) {
  st->arena.init(is_slot1);
  if (!st->arena.base) return false;

  // Skip leading BOM / blank lines
  if (end - cur >= 3 && (uint8_t)cur[0] == 0xEF && (uint8_t)cur[1] == 0xBB && (uint8_t)cur[2] == 0xBF) cur += 3;
  const char *ls = 0, *le = 0;
  bool found_hdr = false;
  while (read_line(cur, end, ls, le)) {
    if (ls == le) continue;
    if ((le - ls) == 8 && memcmp(ls, "[Module]", 8) == 0) { found_hdr = true; break; }
    return false;
  }
  if (!found_hdr) return false;

  st->version = 6;
  st->note_table = 0;
  st->init_tempo = 3;
  st->int_freq = 50;
  st->order_len = 0;
  st->order_loop = 0;
  char raw_title[48] = {0}, raw_author[48] = {0};

  // Parse [Module] key=value lines until blank line or next '[' section
  while (cur < end) {
    const char *save = cur;
    if (!read_line(cur, end, ls, le)) break;
    if (ls == le) break;
    if (*ls == '[') { cur = save; break; }
    const char *eq = ls;
    while (eq < le && *eq != '=') eq++;
    if (eq == le) continue;
    const char *ke = eq;
    while (ke > ls && (ke[-1] == ' ' || ke[-1] == '\t')) ke--;
    const char *vs = eq + 1;
    while (vs < le && (*vs == ' ' || *vs == '\t')) vs++;

    if ((ke - ls) == 7 && memcmp(ls, "Version", 7) == 0) {
      const char *p = vs;
      if (le - p >= 3 && p[0] == '3' && p[1] == '.') p += 2;
      int v = parse_dec_s(p, le);
      if (v >= 0 && v <= 9) st->version = (uint8_t)v;
    } else if ((ke - ls) == 5 && memcmp(ls, "Title", 5) == 0) {
      int o = 0;
      for (const char *p = vs; p < le && o < 46; p++) {
        uint8_t c = (uint8_t)*p;
        raw_title[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
      }
      while (o > 0 && raw_title[o - 1] == ' ') o--;
      raw_title[o] = 0;
    } else if ((ke - ls) == 6 && memcmp(ls, "Author", 6) == 0) {
      int o = 0;
      for (const char *p = vs; p < le && o < 46; p++) {
        uint8_t c = (uint8_t)*p;
        raw_author[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
      }
      while (o > 0 && raw_author[o - 1] == ' ') o--;
      raw_author[o] = 0;
    } else if ((ke - ls) == 9 && memcmp(ls, "NoteTable", 9) == 0) {
      const char *p = vs;
      int v = parse_dec_s(p, le);
      if (v >= 0 && v <= 4) st->note_table = (uint8_t)v;
    } else if ((ke - ls) == 5 && memcmp(ls, "Speed", 5) == 0) {
      const char *p = vs;
      int v = parse_dec_s(p, le);
      if (v >= 1 && v <= 255) st->init_tempo = (uint8_t)v;
    } else if ((ke - ls) == 7 && memcmp(ls, "IntFreq", 7) == 0) {
      const char *p = vs;
      int v = parse_dec_s(p, le);
      if (v >= 10000 && v <= 400000) st->int_freq = (uint16_t)((v + 500) / 1000);
      else if (v >= 10 && v <= 400) st->int_freq = (uint16_t)v;
    } else if ((ke - ls) == 9 && memcmp(ls, "PlayOrder", 9) == 0) {
      const char *p = vs;
      while (p < le && st->order_len < 256) {
        while (p < le && (*p == ' ' || *p == ',')) p++;
        if (p >= le) break;
        if (*p == 'L' || *p == 'l') {
          st->order_loop = st->order_len;
          p++;
        }
        int pat = parse_dec_s(p, le);
        if (pat >= 0 && pat < (int)MAX_PATTERNS) {
          st->order[st->order_len++] = (uint8_t)pat;
        }
        while (p < le && *p != ',') p++;
      }
    }
  }
  if (st->order_len == 0) return false;
  if (st->order_loop >= st->order_len) st->order_loop = 0;

  st->ftab = select_ftab(st->note_table, st->version);
  st->vtab = (st->version <= 4) ? VOL_33_34 : VOL_35;

  // Format title "Author - Title"
  {
    int o = 0;
    if (raw_author[0]) {
      for (int i = 0; raw_author[i] && o < 62; i++) st->title[o++] = raw_author[i];
    }
    if (raw_title[0]) {
      if (o > 0 && o + 3 < 62) { st->title[o++] = ' '; st->title[o++] = '-'; st->title[o++] = ' '; }
      for (int i = 0; raw_title[i] && o < 62; i++) st->title[o++] = raw_title[i];
    }
    st->title[o] = 0;
  }

  // Stub sample & ornament
  memset(&st->stub_sample, 0, sizeof(st->stub_sample));
  st->stub_sample.size = 1;
  st->stub_sample.loop = 0;
  st->stub_sample.lines[0].flags = 7; // toneMask + noiseMask + envMask
  memset(&st->stub_ornament, 0, sizeof(st->stub_ornament));
  st->stub_ornament.size = 1;
  st->stub_ornament.loop = 0;
  st->ornaments[0] = &st->stub_ornament;

  // Parse body sections ([OrnamentN], [SampleN], [PatternN]) until EOF or next [Module]
  while (cur < end) {
    const char *save = cur;
    if (!read_line(cur, end, ls, le)) break;
    if (ls == le) continue;
    if ((le - ls) == 8 && memcmp(ls, "[Module]", 8) == 0) {
      cur = save; // leave second [Module] for TurboSound parser!
      break;
    }

    int idx;
    if ((idx = parse_section_idx(ls, le, "[Ornament")) >= 0) {
      if (idx < (int)MAX_ORNAMENTS) {
        Ornament *orn = (Ornament *)st->arena.zalloc(sizeof(Ornament));
        if (!orn) return false;
        while (cur < end) {
          const char *s2 = cur;
          if (!read_line(cur, end, ls, le)) break;
          if (ls == le) break;
          if (*ls == '[') { cur = s2; break; }
          const char *p = ls;
          while (p < le && orn->size < MAX_ORN_LINES) {
            while (p < le && (*p == ' ' || *p == ',')) p++;
            if (p >= le) break;
            if (*p == 'L' || *p == 'l') { orn->loop = orn->size; p++; }
            int v = parse_dec_s(p, le);
            orn->lines[orn->size++] = (int8_t)v;
            while (p < le && *p != ',') p++;
          }
        }
        if (orn->size == 0) { orn->size = 1; orn->lines[0] = 0; }
        if (orn->loop >= orn->size) orn->loop = 0;
        st->ornaments[idx] = orn;
      } else {
        while (cur < end) { const char *s2 = cur; if (!read_line(cur, end, ls, le) || ls == le) break; if (*ls == '[') { cur = s2; break; } }
      }
    } else if ((idx = parse_section_idx(ls, le, "[Sample")) >= 0) {
      if (idx < (int)MAX_SAMPLES) {
        Sample *sam = (Sample *)st->arena.zalloc(sizeof(Sample));
        if (!sam) return false;
        bool has_loop = false;
        while (cur < end) {
          const char *s2 = cur;
          if (!read_line(cur, end, ls, le)) break;
          if (ls == le) break;
          if (*ls == '[') { cur = s2; break; }
          if (sam->size >= MAX_SAM_LINES) continue;
          // Format: "Tne +000_ +00_ F_ [L]"
          const char *p = ls;
          const char *toks[5]; int tlen[5]; int nt = 0;
          while (p < le && nt < 5) {
            while (p < le && (*p == ' ' || *p == '\t')) p++;
            if (p >= le) break;
            toks[nt] = p;
            while (p < le && *p != ' ' && *p != '\t') p++;
            tlen[nt] = (int)(p - toks[nt]);
            nt++;
          }
          if (nt >= 4 && tlen[0] == 3 && tlen[1] == 5 && tlen[2] == 4 && tlen[3] == 2) {
            SampleLine &sl = sam->lines[sam->size];
            uint8_t fl = 0;
            // Support both VT 2.0-2.4 ('t','n','e') and VT 2.5 ('.') disabled mask characters!
            if (toks[0][0] != 'T') fl |= 1; // toneMask
            if (toks[0][1] != 'N') fl |= 2; // noiseMask
            if (toks[0][2] != 'E') fl |= 4; // envMask
            if (toks[1][4] == '^') fl |= 8; // keepTone
            if (toks[2][3] == '^') fl |= 16; // keepNoiseEnv
            sl.flags = fl;
            sl.tone_off = (int16_t)parse_hex_s(toks[1], 3);
            sl.noise_env_off = (int16_t)parse_hex_s(toks[2], 2);
            int lv = hex_val(toks[3][0]);
            sl.level = (uint8_t)(lv >= 0 ? lv : 0);
            sl.vol_slide = (toks[3][1] == '+') ? 1 : (toks[3][1] == '-' ? -1 : 0);
            if (nt >= 5 && tlen[4] == 1 && (toks[4][0] == 'L' || toks[4][0] == 'l')) {
              sam->loop = sam->size;
              has_loop = true;
            }
            sam->size++;
          }
        }
        if (sam->size == 0) {
          sam->size = 1; sam->loop = 0; sam->lines[0].flags = 7;
        } else if (!has_loop) {
          sam->loop = (uint8_t)(sam->size - 1);
        }
        st->samples[idx] = sam;
      } else {
        while (cur < end) { const char *s2 = cur; if (!read_line(cur, end, ls, le) || ls == le) break; if (*ls == '[') { cur = s2; break; } }
      }
    } else if ((idx = parse_section_idx(ls, le, "[Pattern")) >= 0) {
      if (idx < (int)MAX_PATTERNS) {
        // Reserve max lines in arena, then shrink arena.pos to actual count
        uint32_t save_pos = st->arena.pos;
        PatternLine *lines = (PatternLine *)st->arena.alloc(MAX_PAT_LINES * sizeof(PatternLine), 4);
        if (!lines) return false;
        uint16_t nlines = 0;
        while (cur < end) {
          const char *s2 = cur;
          if (!read_line(cur, end, ls, le)) break;
          if (ls == le) break;
          if (*ls == '[') { cur = s2; break; }
          if (nlines >= MAX_PAT_LINES) continue;
          // Split by '|' into 5 fields: env|noise|ch0|ch1|ch2
          const char *f[5]; int flen[5]; int nf = 0;
          const char *p = ls;
          while (nf < 5) {
            f[nf] = p;
            while (p < le && *p != '|') p++;
            flen[nf] = (int)(p - f[nf]);
            nf++;
            if (p < le && *p == '|') p++; else break;
          }
          if (nf != 5 || flen[0] < 4 || flen[1] < 2) continue;

          PatternLine &pl = lines[nlines];
          memset(&pl, 0, sizeof(pl));
          pl.env_base = (uint16_t)parse_hex_u(f[0], 4);
          pl.noise_base = (uint8_t)parse_hex_u(f[1], 2);

          for (int c = 0; c < 3; c++) {
            // Channel format: "NNN SENV CPPP" (len >= 13)
            const char *cp = f[2 + c];
            int clen = flen[2 + c];
            if (clen < 13) continue;
            // Find 3 space-separated tokens: note(3), params(4), cmd(4)
            const char *t_note = cp;
            const char *t_par = cp + 4;
            const char *t_cmd = cp + 9;
            // Tolerate extra spaces if present
            if (cp[3] != ' ' || cp[8] != ' ') {
              const char *q = cp, *qe = cp + clen;
              while (q < qe && *q == ' ') q++;
              t_note = q;
              while (q < qe && *q != ' ') q++;
              while (q < qe && *q == ' ') q++;
              t_par = q;
              while (q < qe && *q != ' ') q++;
              while (q < qe && *q == ' ') q++;
              t_cmd = q;
              if (t_cmd + 4 > qe || t_par + 4 > t_cmd || t_note + 3 > t_par) continue;
            }

            Cell &cell = pl.ch[c];
            // 1) Parameters (exact fmt_vt2.cpp NoteParametersObject::Parse)
            int sam = sample_char_val(t_par[0]);
            int et = dot_hex(t_par[1]);
            int orn = dot_hex(t_par[2]);
            int vol = dot_hex(t_par[3]);
            if (sam > 0 && sam < (int)MAX_SAMPLES) {
              cell.flags |= VF_HAS_SAM;
              cell.sample = (uint8_t)sam;
            }
            if (et > 0) {
              if (et == 15) {
                cell.flags |= VF_HAS_NOENV;
              } else {
                cell.flags |= VF_HAS_ENV;
                cell.env_type = (uint8_t)et;
              }
              cell.flags |= VF_HAS_ORN;
              cell.orn_vol = (uint8_t)((cell.orn_vol & 0x0F) | ((orn & 0x0F) << 4));
            } else if (orn > 0) {
              cell.flags |= VF_HAS_ORN;
              cell.orn_vol = (uint8_t)((cell.orn_vol & 0x0F) | ((orn & 0x0F) << 4));
            }
            if (vol > 0) {
              cell.flags |= VF_HAS_VOL;
              cell.orn_vol = (uint8_t)((cell.orn_vol & 0xF0) | (vol & 0x0F));
            }

            // 2) Command (exact fmt_vt2.cpp NoteCommandObject::Parse)
            int cc = dot_hex(t_cmd[0]);
            int cper = dot_hex(t_cmd[1]);
            int cpar = parse_hex_u(t_cmd + 2, 2);
            if (cc == 11) { // TEMPO (B)
              if (cpar > 0) pl.tempo = (uint8_t)cpar;
            } else if (cc == 1 || cc == 2 || cc == 3 || cc == 4 || cc == 5 || cc == 6 || cc == 9 || cc == 10) {
              cell.cmd = (uint8_t)cc;
              cell.cmd_p1 = (uint8_t)cper;
              cell.cmd_p2 = (uint8_t)cpar;
            }

            // 3) Note (exact pl_pt3.cpp SetNote / SetRest)
            int nv = parse_note(t_note);
            if (nv == -2) {
              cell.flags |= VF_HAS_EN;
              cell.flags &= (uint8_t)~VF_EN;
            } else if (nv >= 0) {
              cell.flags |= VF_HAS_EN | VF_EN;
              if (cell.cmd == VC_GLISS_NOTE) {
                cell.note = (uint8_t)nv; // target note for GLISS_NOTE (does NOT set VF_HAS_NOTE!)
              } else {
                cell.flags |= VF_HAS_NOTE;
                cell.note = (uint8_t)nv;
              }
            }
          }
          nlines++;
        }
        // Trim arena allocation to exact number of parsed lines
        st->arena.pos = ((save_pos + 3u) & ~3u) + (uint32_t)nlines * sizeof(PatternLine);
        st->patterns[idx].length = nlines;
        st->patterns[idx].lines = nlines > 0 ? lines : 0;
      } else {
        while (cur < end) { const char *s2 = cur; if (!read_line(cur, end, ls, le) || ls == le) break; if (*ls == '[') { cur = s2; break; } }
      }
    } else {
      // Unknown section — skip until blank line or next '['
      while (cur < end) { const char *s2 = cur; if (!read_line(cur, end, ls, le) || ls == le) break; if (*ls == '[') { cur = s2; break; } }
    }
  }

  // Calculate total frames accounting for tempo changes
  uint8_t t = st->init_tempo;
  st->total_frames = 0;
  st->loop_frame = 0;
  for (uint32_t i = 0; i < st->order_len; i++) {
    if (i == st->order_loop) st->loop_frame = st->total_frames;
    const Pattern &pat = st->patterns[st->order[i]];
    if (pat.length == 0 || !pat.lines) continue;
    for (uint32_t l = 0; l < pat.length; l++) {
      if (pat.lines[l].tempo > 0) t = pat.lines[l].tempo;
      st->total_frames += t;
    }
  }
  if (st->total_frames == 0) return false;

  // Reset runtime state (exact vortex.cpp ChannelState defaults!)
  st->cur_tempo = st->init_tempo;
  st->cur_pos = 0;
  st->cur_line = 0;
  st->cur_quirk = 0;
  st->env_base = 0;
  st->env_slider = {0, 0, 0, 0};
  st->noise_base = 0;
  st->noise_addon = 0;
  for (int c = 0; c < 3; c++) {
    memset(&st->ch[c], 0, sizeof(st->ch[c]));
    st->ch[c].sample = 1;       // DEFAULT_SAMPLE = 1
    st->ch[c].ornament = 0;     // DEFAULT_ORNAMENT = 0
    st->ch[c].volume = 15;
    st->ch[c].slide_target = LIMITER;
  }
  return true;
}

static void tick_one(State *st, AYSongInfo *info, int chip) {
  if (!st || st->order_len == 0) return;
  ZXTTrackFrame tf;
  tf.begin(st->ftab);

  if (st->cur_quirk == 0) {
    if (st->cur_line == 0) {
      st->noise_base = 0;
    }
    const Pattern &pat = st->patterns[st->order[st->cur_pos]];
    if (pat.lines && st->cur_line < pat.length) {
      const PatternLine &pl = pat.lines[st->cur_line];
      if (pl.tempo > 0) st->cur_tempo = pl.tempo;

      for (int c = 0; c < 3; c++) {
        const Cell &src = pl.ch[c];
        ChanState &dst = st->ch[c];
        int32_t prev_slide = dst.tone_slider.value;

        if (src.flags & VF_HAS_EN) {
          dst.pos_sam = 0;
          dst.pos_orn = 0;
          dst.vol_slide = 0;
          dst.env_sliding = 0;
          dst.noise_sliding = 0;
          dst.tone_slider.reset();
          dst.tone_acc = 0;
          dst.vib_cnt = 0;
          dst.enabled = (src.flags & VF_EN) != 0;
        }
        if (src.flags & VF_HAS_NOTE) {
          dst.note = src.note;
        }
        if (src.flags & VF_HAS_SAM) {
          dst.sample = src.sample;
        }
        if (src.flags & VF_HAS_ORN) {
          dst.ornament = (src.orn_vol >> 4) & 0x0F;
          dst.pos_orn = 0;
        }
        if (src.flags & VF_HAS_VOL) {
          dst.volume = src.orn_vol & 0x0F;
        }
        if (src.flags & VF_HAS_ENV) {
          tf.set_env_type(src.env_type);
          st->env_base = pl.env_base;
          dst.envelope = true;
          st->env_slider.reset();
          dst.pos_orn = 0;
        }
        if (src.flags & VF_HAS_NOENV) {
          dst.envelope = false;
          dst.pos_orn = 0;
        }

        switch (src.cmd) {
          case VC_GLISS_UP:
          case VC_GLISS_DN: {
            dst.tone_slider.period = dst.tone_slider.counter = src.cmd_p1;
            if (src.cmd == VC_GLISS_UP) {
              dst.tone_slider.delta = (int32_t)src.cmd_p2;
            } else {
              dst.tone_slider.delta = (int16_t)(0xFF00u + ((uint32_t)(-(int)src.cmd_p2) & 0xFFu));
            }
            dst.slide_target = LIMITER;
            dst.vib_cnt = 0;
            if (dst.tone_slider.counter == 0 && st->version >= 7) {
              dst.tone_slider.counter = 1;
            }
            break;
          }
          case VC_GLISS_NOTE: {
            dst.vib_cnt = 0;
            dst.tone_slider.period = dst.tone_slider.counter = src.cmd_p1;
            dst.tone_slider.delta = (int32_t)src.cmd_p2;
            dst.slide_target = src.note;
            dst.slide_delta = tf.sliding_diff((int)dst.note, (int)dst.slide_target);
            if (st->version >= 6) {
              dst.tone_slider.value = prev_slide;
            }
            if (dst.slide_delta - dst.tone_slider.value < 0) {
              dst.tone_slider.delta = -dst.tone_slider.delta;
            }
            break;
          }
          case VC_SAM_OFF:
            dst.pos_sam = src.cmd_p2;
            break;
          case VC_ORN_OFF:
            dst.pos_orn = src.cmd_p2;
            break;
          case VC_VIBRATE:
            dst.vib_cnt = dst.vib_on = (uint32_t)(src.cmd_p2 >> 4);
            dst.vib_off = (uint32_t)(src.cmd_p2 & 0x0F);
            dst.tone_slider.value = 0;
            dst.tone_slider.counter = 0;
            break;
          case VC_ENV_UP:
            st->env_slider.period = st->env_slider.counter = src.cmd_p1;
            st->env_slider.delta = (int32_t)src.cmd_p2;
            break;
          case VC_ENV_DN:
            st->env_slider.period = st->env_slider.counter = src.cmd_p1;
            st->env_slider.delta = -(int32_t)src.cmd_p2;
            break;
          default:
            break;
        }
      }
      st->noise_base = pl.noise_base;
    }
  }

  // SynthesizeChannelsData (exact vortex.cpp)
  int32_t env_addon = 0;
  for (int c = 0; c < 3; c++) {
    ChanState &dst = st->ch[c];
    if (!dst.enabled) {
      tf.set_level(c, 0);
      tf.disable_tone(c);
      tf.disable_noise(c);
    } else {
      const Sample *sam = (dst.sample < MAX_SAMPLES && st->samples[dst.sample]) ? st->samples[dst.sample] : &st->stub_sample;
      const Ornament *orn = (dst.ornament < MAX_ORNAMENTS && st->ornaments[dst.ornament]) ? st->ornaments[dst.ornament] : &st->stub_ornament;
      const SampleLine &sl = sam->lines[dst.pos_sam < sam->size ? dst.pos_sam : 0];
      int8_t orn_val = orn->lines[dst.pos_orn < orn->size ? dst.pos_orn : 0];

      int32_t tone_addon = (int32_t)sl.tone_off + dst.tone_acc;
      if (sl.flags & 8) dst.tone_acc = tone_addon;
      int32_t half_tones = (int32_t)dst.note + (int32_t)orn_val;
      int32_t tone_off = dst.tone_slider.value + tone_addon;

      tf.set_tone_note(c, half_tones, tone_off);
      if (sl.flags & 1) tf.disable_tone(c);

      dst.vol_slide = zxt_clamp(dst.vol_slide + (int32_t)sl.vol_slide, -15, 15);
      int32_t lvl = zxt_clamp(dst.vol_slide + (int32_t)sl.level, 0, 15);
      tf.set_level(c, st->vtab[((dst.volume & 15) << 4) | (lvl & 15)]);

      if (dst.envelope && !(sl.flags & 4)) tf.enable_envelope(c);

      if (sl.flags & 2) {
        int32_t ea = (int32_t)sl.noise_env_off + dst.env_sliding;
        if (sl.flags & 16) dst.env_sliding = ea;
        env_addon += ea;
        tf.disable_noise(c);
      } else {
        st->noise_addon = (uint32_t)((int32_t)sl.noise_env_off + dst.noise_sliding);
        if (sl.flags & 16) dst.noise_sliding = (int32_t)st->noise_addon;
      }

      if (dst.tone_slider.update() && dst.slide_target != LIMITER) {
        if ((dst.tone_slider.delta < 0 && dst.tone_slider.value <= dst.slide_delta) ||
            (dst.tone_slider.delta >= 0 && dst.tone_slider.value >= dst.slide_delta)) {
          dst.note = dst.slide_target;
          dst.tone_slider.value = 0;
          dst.tone_slider.counter = 0;
        }
      }

      if (++dst.pos_sam >= sam->size) dst.pos_sam = sam->loop;
      if (++dst.pos_orn >= orn->size) dst.pos_orn = orn->loop;
    }

    // Update vibrato
    if (dst.vib_cnt > 0 && !--dst.vib_cnt) {
      dst.enabled = !dst.enabled;
      dst.vib_cnt = dst.enabled ? dst.vib_on : dst.vib_off;
    }
  }

  tf.set_noise((int)(st->noise_base + st->noise_addon));
  tf.set_env_tone((int)(env_addon + st->env_slider.value + (int32_t)st->env_base));
  st->env_slider.update();

  tf.emit(info, chip);

  // Advance track cursor
  if (++st->cur_quirk >= st->cur_tempo) {
    st->cur_quirk = 0;
    const Pattern &pat = st->patterns[st->order[st->cur_pos]];
    uint32_t plen = pat.length ? (uint32_t)pat.length : 1u;
    if (++st->cur_line >= plen) {
      st->cur_line = 0;
      if (++st->cur_pos >= st->order_len) {
        st->cur_pos = st->order_loop;
      }
    }
  }
}

} // namespace ZXT_VT2

static bool VT2_Detect(unsigned char *d, unsigned long sz) {
  return ZXT_VT2::detect_vt2(d, (uint32_t)sz);
}

static void VT2_Init(AYSongInfo &info) {
  info.data = 0;
  info.data1 = 0;
  info.is_ts = false;
  if (!info.module || info.module_len < 64) return;
  if (!ZXT_VT2::detect_vt2(info.module, (uint32_t)info.module_len)) return;

  ZXT_VT2::State *st0 = (ZXT_VT2::State *)calloc(1, sizeof(ZXT_VT2::State));
  if (!st0) return;

  const char *cur = (const char *)info.module;
  const char *end = cur + info.module_len;
  if (!ZXT_VT2::parse_one_module(st0, cur, end, &info == &ayi2)) {
    st0->arena.release();
    free(st0);
    return;
  }

  info.data = st0;
  info.Length = st0->total_frames;
  info.Loop = st0->loop_frame;
  info.int_freq = st0->int_freq;
  info.Name = st0->title;
  ay_resetay(&info, 0);

  // Check for second [Module] section (TurboSound dual-chip .vt2)
  if (!info.no_internal_ts && &info != &ayi2) {
    while (cur < end && (*cur == ' ' || *cur == '\t' || *cur == '\r' || *cur == '\n')) cur++;
    if ((end - cur) >= 64 && memcmp(cur, "[Module]", 8) == 0) {
      ZXT_VT2::State *st1 = (ZXT_VT2::State *)calloc(1, sizeof(ZXT_VT2::State));
      if (st1) {
        if (ZXT_VT2::parse_one_module(st1, cur, end, true)) {
          info.data1 = st1;
          info.is_ts = true;
          if (st1->total_frames > info.Length) info.Length = st1->total_frames;
          ay_resetay(&info, 1);
        } else {
          st1->arena.release();
          free(st1);
        }
      }
    }
  }
}

static void VT2_GetInfo(AYSongInfo &info) { (void)info; }

static void VT2_Play(AYSongInfo &info) {
  if (info.data) ZXT_VT2::tick_one((ZXT_VT2::State *)info.data, &info, 0);
  if (info.is_ts && info.data1) ZXT_VT2::tick_one((ZXT_VT2::State *)info.data1, &info, 1);
}

static void VT2_Cleanup(AYSongInfo &info) {
  if (info.data) {
    ZXT_VT2::State *st0 = (ZXT_VT2::State *)info.data;
    st0->arena.release();
    free(st0);
    info.data = 0;
  }
  if (info.data1) {
    ZXT_VT2::State *st1 = (ZXT_VT2::State *)info.data1;
    st1->arena.release();
    free(st1);
    info.data1 = 0;
  }
  info.is_ts = false;
}
