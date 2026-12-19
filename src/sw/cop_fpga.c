// E-Tracker (.cop) SAA1099 native parser & 50 Hz replayer for Cubic Player (Karabas Edition).
// Drives Dave Hooper's SAASound (saa1099.c) at 48 kHz with 4x oversampling (192 kHz internal).
#include <string.h>
#include <stdint.h>
#include "cop_fpga.h"
#include "saa1099.h"
#include "mmio.h"
#include "audio.h"
#include "player_info.h"
#include "analysis.h"

#define COP_MAX_FILE   32768u
#define COP_MAX_POS    256
#define COP_MAX_PAT    32
#define COP_MAX_ROWS   64
#define COP_MAX_SAM    32
#define COP_MAX_ORN    32
#define COP_MAX_SLEN   256
#define COP_MAX_OLEN   256
#define COP_FRAME_SMP  960u   // 48000 / 50 Hz
#define COP_BLK        64

// Parsed module lives in SDRAM right after the 32 KB raw file buffer (zero SRAM BSS cost!)
#define COP_MOD_ADDR   (SDRAM_BASE + 0x00010000u)

typedef struct {
  uint8_t pat;
  uint8_t transp;
} cop_pos_t;

typedef struct {
  uint8_t note;     // 0=none, 1..96=note+1, 254=rest
  int8_t  sample;   // -1=none, 0..31
  int8_t  orn;      // -1=none, 0..31
  int8_t  atten;    // -1=none, 0..15
  int8_t  swap;     // -1=none, 0..1
  int8_t  env;      // -1=none, 0..12
  int8_t  noise;    // -1=none, 0 or 3
  uint8_t pad;
} cop_cell_t;

typedef struct {
  uint8_t    len;
  uint8_t    tempo[COP_MAX_ROWS]; // 0=unchanged, 1..15
  cop_cell_t cells[COP_MAX_ROWS][6];
} cop_pat_t;

typedef struct {
  uint16_t tone_dev;
  uint8_t  left;
  uint8_t  right;
  uint8_t  flags;      // bit0=tone_en, bit1=noise_en, bits3:2=noise_freq
  uint8_t  pad;
} cop_sline_t;

typedef struct {
  uint16_t    len;
  uint16_t    loop;
  cop_sline_t lines[COP_MAX_SLEN];
} cop_sam_t;

typedef struct {
  uint16_t len;
  uint16_t loop;
  uint8_t  lines[COP_MAX_OLEN];
} cop_orn_t;

typedef struct {
  uint16_t  npos;
  uint16_t  loop_pos;
  uint8_t   npat_used;
  uint8_t   nsam_used;
  uint8_t   pat_valid[COP_MAX_PAT];
  uint8_t   sam_valid[COP_MAX_SAM];
  uint8_t   orn_valid[COP_MAX_ORN];
  cop_pos_t order[COP_MAX_POS];
  cop_pat_t pats[COP_MAX_PAT];
  cop_sam_t sams[COP_MAX_SAM];
  cop_orn_t orns[COP_MAX_ORN];
} cop_mod_t;

typedef struct {
  uint8_t  note;
  uint8_t  sam_idx;
  uint16_t sam_pos;
  uint8_t  sam_on;
  uint8_t  orn_idx;
  uint16_t orn_pos;
  uint8_t  atten;
  uint8_t  swap;
  uint8_t  ui_ins;
} cop_ch_t;

static int        C_active = 0;
static int        C_ended = 0;
static int        C_paused = 0;
static int        C_vol = 64;
static char       C_err[48];
static char       C_title[64];
static uint32_t   C_file_size = 0;
static cop_mod_t *C_mod = NULL;
static saa1099_t  C_saa;
static cop_ch_t   C_ch[6];
static uint8_t    C_noise[2];
static uint8_t    C_transp;
static uint8_t    C_tempo;
static uint8_t    C_quirk;
static uint16_t   C_pos;
static uint8_t    C_line;
static uint32_t   C_tick_rem;
static uint32_t   C_cur_ticks;
static uint32_t   C_tot_ticks;
static int32_t    C_last_l, C_last_r, C_peak_l, C_peak_r;
static uint32_t   C_scope_ph[6];

static uint16_t le16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void cop_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(C_err) - 1; i++) C_err[i] = s[i];
  C_err[i] = 0;
}

typedef struct {
  uint8_t marker;
  uint8_t count;
  uint8_t code[64];
  uint8_t len[64];
} cop_dectbl_t;

static uint8_t cop_dec_len(const cop_dectbl_t *dt, uint8_t code) {
  for (int i = 0; i < dt->count; i++) {
    if (dt->code[i] == code) return dt->len[i];
  }
  return 0;
}

static int cop_parse_sample(const uint8_t *d, uint32_t sz, uint32_t start,
                            const cop_dectbl_t *dt, cop_sam_t *dst) {
  dst->len = 0;
  dst->loop = 0xFFFFu;
  if (start >= sz) return -1;
  uint32_t cur = start;
  cop_sline_t line;
  memset(&line, 0, sizeof(line));
  uint32_t dev_skip = 0, vol_skip = 0;
  int guard = 0;
  while (cur < sz && dst->len < COP_MAX_SLEN && guard++ < 4096) {
    if (dev_skip == 0) {
      dev_skip = 1;
      int finished = 0;
      for (;;) {
        if (cur >= sz) { finished = 1; break; }
        uint8_t val = d[cur++];
        if ((val & 1u) == 0) {
          if (val == 0xFEu) {
            dst->loop = dst->len;
            continue;
          } else if (val == 0xFCu) {
            finished = 1;
            break;
          }
          dev_skip = 2u + (val >> 1);
        } else {
          if (cur >= sz) { finished = 1; break; }
          uint8_t lo = d[cur++];
          uint8_t fl = 0;
          if (val & 16u) fl |= 1u;
          if (val & 32u) fl |= 2u;
          fl |= (uint8_t)((val >> 6) << 2);
          line.flags = fl;
          line.tone_dev = (uint16_t)((((uint16_t)(val & 0x0Eu) >> 1) << 8) | lo);
          break;
        }
      }
      if (finished) break;
    }
    if (vol_skip == 0) {
      if (cur >= sz) break;
      uint8_t val = d[cur++];
      if (val == dt->marker) {
        if (cur + 2 > sz) break;
        vol_skip = d[cur++];
        uint8_t lv = d[cur++];
        line.left = lv & 15u;
        line.right = lv >> 4;
      } else {
        uint8_t dl = cop_dec_len(dt, val);
        if (dl) {
          if (cur >= sz) break;
          vol_skip = dl;
          uint8_t lv = d[cur++];
          line.left = lv & 15u;
          line.right = lv >> 4;
        } else {
          line.left = val & 15u;
          line.right = val >> 4;
          vol_skip = 1;
        }
      }
    }
    uint32_t take = dev_skip < vol_skip ? dev_skip : vol_skip;
    if (take == 0) break;
    for (uint32_t k = 0; k < take && dst->len < COP_MAX_SLEN; k++) {
      dst->lines[dst->len++] = line;
    }
    dev_skip -= take;
    vol_skip -= take;
  }
  if (dst->loop > dst->len) dst->loop = dst->len;
  return 0;
}

static int cop_parse_ornament(const uint8_t *d, uint32_t sz, uint32_t start, cop_orn_t *dst) {
  dst->len = 0;
  dst->loop = 0xFFFFu;
  if (start >= sz) return -1;
  uint32_t cur = start;
  uint32_t skip = 1;
  int guard = 0;
  while (cur < sz && dst->len < COP_MAX_OLEN && guard++ < 1024) {
    uint8_t val = d[cur++];
    if (val < 0x60u) {
      for (uint32_t k = 0; k < skip && dst->len < COP_MAX_OLEN; k++) {
        dst->lines[dst->len++] = val;
      }
      skip = 1;
    } else if (val == 0xFFu) {
      break;
    } else if (val == 0xFEu) {
      dst->loop = dst->len;
    } else {
      skip = (uint32_t)val + 2u - 0x60u;
    }
  }
  if (dst->loop > dst->len) dst->loop = dst->len;
  return 0;
}

static int cop_parse(const uint8_t *d, uint32_t sz, cop_mod_t *m) {
  if (sz < 0x1Eu || memcmp(d + 0x0A, "ETracker (C) BY ESI.", 20) != 0) return -1;
  uint16_t pos_off = le16(d + 0x00);
  uint16_t pat_off = le16(d + 0x02);
  uint16_t sam_off = le16(d + 0x04);
  uint16_t orn_off = le16(d + 0x06);
  uint16_t dec_off = le16(d + 0x08);
  if (pos_off >= sz || pat_off >= sz || sam_off >= sz || dec_off >= sz) return -1;

  memset(m, 0, sizeof(*m));

  // 1. Sample volume decode table
  cop_dectbl_t dt;
  memset(&dt, 0, sizeof(dt));
  {
    uint32_t c = dec_off;
    dt.marker = d[c++];
    while (c < sz && dt.count < 64) {
      uint8_t code = d[c++];
      if (!code) break;
      if (c >= sz) break;
      dt.code[dt.count] = code;
      dt.len[dt.count] = d[c++];
      dt.count++;
    }
  }

  // 2. Positions list
  {
    uint8_t transp = 0;
    uint32_t c = pos_off;
    while (c < sz && m->npos < COP_MAX_POS) {
      uint8_t val = d[c++];
      if (val == 0xFFu) break;
      if (val == 0xFEu) {
        m->loop_pos = m->npos;
      } else if (val >= 0x60u) {
        transp = (uint8_t)(val - 0x60u);
      } else {
        if ((val % 3u) != 0) return -1;
        uint8_t pidx = (uint8_t)(val / 3u);
        if (pidx >= COP_MAX_PAT) return -1;
        m->order[m->npos].pat = pidx;
        m->order[m->npos].transp = transp;
        m->pat_valid[pidx] = 1;
        m->npos++;
      }
    }
    if (m->npos == 0) return -1;
    if (m->loop_pos >= m->npos) m->loop_pos = 0;
  }

  // 3. Used patterns
  uint8_t sam_need[COP_MAX_SAM];
  uint8_t orn_need[COP_MAX_ORN];
  memset(sam_need, 0, sizeof(sam_need));
  memset(orn_need, 0, sizeof(orn_need));

  for (int p = 0; p < COP_MAX_PAT; p++) {
    if (!m->pat_valid[p]) continue;
    uint32_t pt = (uint32_t)pat_off + (uint32_t)p * 12u;
    if (pt + 12u > sz) return -1;

    uint32_t ch_off[6];
    uint32_t ch_cnt[6] = {0, 0, 0, 0, 0, 0};
    for (int c = 0; c < 6; c++) {
      ch_off[c] = le16(d + pt + c * 2);
      if (ch_off[c] < 0x1Eu || ch_off[c] >= sz) return -1;
    }

    cop_pat_t *pat = &m->pats[p];
    for (int r = 0; r < COP_MAX_ROWS; r++) {
      pat->tempo[r] = 0;
      for (int c = 0; c < 6; c++) {
        cop_cell_t *cell = &pat->cells[r][c];
        cell->note = 0;
        cell->sample = -1;
        cell->orn = -1;
        cell->atten = -1;
        cell->swap = -1;
        cell->env = -1;
        cell->noise = -1;
      }
    }

    int row = 0;
    for (; row < COP_MAX_ROWS; row++) {
      uint32_t min_c = ch_cnt[0];
      for (int c = 1; c < 6; c++) if (ch_cnt[c] < min_c) min_c = ch_cnt[c];
      if (min_c > 0) {
        for (int c = 0; c < 6; c++) ch_cnt[c] -= min_c;
        row += (int)min_c;
        if (row >= COP_MAX_ROWS) { row = COP_MAX_ROWS; break; }
      }

      // HasLine check
      int has_line = 1;
      for (int c = 0; c < 6; c++) {
        if (ch_cnt[c] == 0 && (ch_off[c] >= sz || d[ch_off[c]] == 0x51u)) {
          has_line = 0;
          break;
        }
      }
      if (!has_line) break;

      for (int c = 0; c < 6; c++) {
        if (ch_cnt[c] > 0) {
          ch_cnt[c]--;
          continue;
        }
        cop_cell_t *cell = &pat->cells[row][c];
        while (ch_off[c] < sz) {
          uint8_t cmd = d[ch_off[c]++];
          if (cmd >= 0xD2u) {
            ch_cnt[c] = (uint32_t)(cmd - 0xD2u);
            break;
          } else if (cmd >= 0x72u) {
            cell->note = (uint8_t)((cmd - 0x72u) + 1u);
          } else if (cmd >= 0x52u) {
            uint8_t si = (uint8_t)(cmd - 0x52u);
            if (si < COP_MAX_SAM) { cell->sample = (int8_t)si; sam_need[si] = 1; }
          } else if (cmd == 0x51u) {
            break;
          } else if (cmd == 0x50u) {
            cell->note = 254u;
          } else if (cmd >= 0x30u) {
            uint8_t oi = (uint8_t)(cmd - 0x30u);
            if (oi < COP_MAX_ORN) { cell->orn = (int8_t)oi; orn_need[oi] = 1; }
          } else if (cmd >= 0x2Eu) {
            cell->swap = (int8_t)(cmd > 0x2Eu ? 1 : 0);
          } else if (cmd >= 0x21u) {
            uint8_t ei = (uint8_t)(cmd - 0x21u);
            if (ei < 13u) cell->env = (int8_t)ei;
          } else if (cmd >= 0x11u) {
            cell->atten = (int8_t)(cmd - 0x11u);
          } else if (cmd >= 0x0Fu) {
            cell->noise = (int8_t)(cmd != 0x0Fu ? 3 : 0);
          } else {
            pat->tempo[row] = (uint8_t)(cmd + 1u);
          }
        }
      }
    }
    pat->len = (uint8_t)(row > 0 ? row : 1);
    m->npat_used++;
  }

  // 4. Samples
  for (int s = 0; s < COP_MAX_SAM; s++) {
    if (!sam_need[s]) continue;
    uint32_t off_pos = (uint32_t)sam_off + (uint32_t)s * 2u;
    if (off_pos + 2u > sz) continue;
    uint16_t so = le16(d + off_pos);
    if (cop_parse_sample(d, sz, so, &dt, &m->sams[s]) == 0) {
      m->sam_valid[s] = 1;
      m->nsam_used++;
    }
  }
  if (m->nsam_used == 0) return -1;

  // 5. Ornaments
  for (int o = 0; o < COP_MAX_ORN; o++) {
    if (!orn_need[o]) continue;
    uint32_t off_pos = (uint32_t)orn_off + (uint32_t)o * 2u;
    if (off_pos + 2u > sz) continue;
    uint16_t oo = le16(d + off_pos);
    if (cop_parse_ornament(d, sz, oo, &m->orns[o]) == 0) {
      m->orn_valid[o] = 1;
    }
  }

  return 0;
}

static uint32_t cop_calc_total_ticks(const cop_mod_t *m) {
  uint32_t total = 0;
  uint8_t tempo = 6;
  for (uint16_t p = 0; p < m->npos; p++) {
    const cop_pat_t *pat = &m->pats[m->order[p].pat];
    for (int r = 0; r < pat->len; r++) {
      if (pat->tempo[r]) tempo = pat->tempo[r];
      total += tempo;
    }
  }
  return total;
}

static void cop_tick_frame(void) {
  static const uint8_t ENV_TBL[13] = {
    0x00, 0x96, 0x9E, 0x9A, 0x86, 0x8E, 0x8A,
    0x97, 0x9F, 0x9B, 0x87, 0x8F, 0x8B
  };
  static const uint8_t TONE_TBL[12] = {
    0x05, 0x21, 0x3C, 0x55, 0x6D, 0x84,
    0x99, 0xAD, 0xC0, 0xD2, 0xE3, 0xF3
  };

  if (!C_mod || C_pos >= C_mod->npos) {
    C_active = 0;
    C_ended = 1;
    return;
  }

  uint8_t regs[32];
  uint32_t rmask = (1u << 20) | (1u << 21);
  memset(regs, 0, sizeof(regs));

  const cop_pat_t *pat = &C_mod->pats[C_mod->order[C_pos].pat];

  if (C_quirk == 0) {
    if (C_line == 0) C_transp = C_mod->order[C_pos].transp;
    if (pat->tempo[C_line]) C_tempo = pat->tempo[C_line];

    for (int c = 0; c < 6; c++) {
      const cop_cell_t *cell = &pat->cells[C_line][c];
      cop_ch_t *ch = &C_ch[c];
      if (cell->note == 254u) {
        ch->sam_on = 0;
        ch->orn_pos = 0;
      } else if (cell->note >= 1u && cell->note <= 96u) {
        ch->note = (uint8_t)(cell->note - 1u);
        ch->sam_pos = 0;
        ch->sam_on = (ch->sam_idx < COP_MAX_SAM) ? C_mod->sam_valid[ch->sam_idx] : 0;
        ch->orn_pos = 0;
      }
      if (cell->sample >= 0) {
        ch->sam_idx = (uint8_t)cell->sample;
        ch->sam_pos = 0;
        ch->sam_on = C_mod->sam_valid[ch->sam_idx];
        ch->orn_pos = 0;
        ch->ui_ins = (uint8_t)(cell->sample + 1);
      }
      if (cell->orn >= 0) {
        ch->orn_idx = (uint8_t)cell->orn;
        ch->orn_pos = 0;
      }
      if (cell->atten >= 0) {
        ch->atten = (uint8_t)cell->atten;
      }
      if (cell->env >= 0) {
        uint8_t er = (uint8_t)(24 + (c >= 3 ? 1 : 0));
        regs[er] = ENV_TBL[cell->env];
        rmask |= (1u << er);
      }
      if (cell->swap >= 0) {
        ch->swap = (uint8_t)cell->swap;
      }
      if (cell->noise >= 0) {
        C_noise[c >= 3 ? 1 : 0] = (uint8_t)cell->noise;
      }
    }
  }

  // Synthesize all 6 channels into SAA1099 register frame (exact ZXTune SAA::ChannelBuilder logic)
  for (int c = 0; c < 6; c++) {
    cop_ch_t *ch = &C_ch[c];
    cop_sline_t sl;
    memset(&sl, 0, sizeof(sl));

    if (ch->sam_on && ch->sam_idx < COP_MAX_SAM && C_mod->sam_valid[ch->sam_idx]) {
      const cop_sam_t *sam = &C_mod->sams[ch->sam_idx];
      if (ch->sam_pos < sam->len) {
        sl = sam->lines[ch->sam_pos];
        ch->sam_pos++;
        if (ch->sam_pos >= sam->len) {
          if (sam->loop < sam->len) ch->sam_pos = sam->loop;
          else ch->sam_on = 0;
        }
      } else {
        ch->sam_on = 0;
      }
    }

    uint32_t ht = ch->note;
    if (ch->orn_idx < COP_MAX_ORN && C_mod->orn_valid[ch->orn_idx]) {
      const cop_orn_t *orn = &C_mod->orns[ch->orn_idx];
      if (ch->orn_pos < orn->len) {
        ht += orn->lines[ch->orn_pos];
        ch->orn_pos++;
        if (ch->orn_pos >= orn->len) ch->orn_pos = orn->loop;
      }
    }

    uint32_t val = 0x7FFu;
    if (ht != 0x5Fu) {
      ht += C_transp;
      if (ht >= 0x100u) ht -= 0x60u;
      val = ((ht / 12u) << 8) + TONE_TBL[ht % 12u];
    }
    val += sl.tone_dev;
    uint8_t oct = (uint8_t)((val >> 8) & 7u);
    uint8_t num = (uint8_t)(val & 0xFFu);

    // Tone offset (reg 8+c) and octave (reg 16+c/2)
    regs[8 + c] = num;
    rmask |= (1u << (8 + c));
    uint8_t oreg = (uint8_t)(16 + (c >> 1));
    regs[oreg] |= (uint8_t)((c & 1) ? (oct << 4) : oct);
    rmask |= (1u << oreg);

    if (sl.flags & 1u) regs[20] |= (uint8_t)(1u << c);

    // Stereo amplitude (reg 0+c)
    int lv = (int)sl.left, rv = (int)sl.right;
    if (ch->swap) { int t = lv; lv = rv; rv = t; }
    lv -= (int)ch->atten; if (lv < 0) lv = 0; else if (lv > 15) lv = 15;
    rv -= (int)ch->atten; if (rv < 0) rv = 0; else if (rv > 15) rv = 15;
    regs[c] = (uint8_t)((rv << 4) | lv);
    rmask |= (1u << c);

    // Noise enable & clock
    uint8_t nsh = (uint8_t)(c >= 3 ? 4 : 0);
    if (sl.flags & 2u) regs[21] |= (uint8_t)(1u << c);
    if ((sl.flags & 2u) || c == 0) {
      uint8_t nf = (sl.flags >> 2) & 3u;
      regs[22] = (uint8_t)((regs[22] & ~(7u << nsh)) | (nf << nsh));
      rmask |= (1u << 22);
    }
    if (C_noise[c >= 3 ? 1 : 0]) {
      regs[22] |= (uint8_t)(C_noise[c >= 3 ? 1 : 0] << nsh);
      rmask |= (1u << 22);
    }
  }

  // Write masked registers in ascending order (note: offsets 8..13 before octaves 16..18!)
  for (uint8_t r = 0; r < 26u; r++) {
    if (rmask & (1u << r)) saa1099_write(&C_saa, r, regs[r]);
  }

  // Advance tracker state
  C_cur_ticks++;
  C_quirk++;
  if (C_quirk >= C_tempo) {
    C_quirk = 0;
    C_line++;
    if (C_line >= pat->len) {
      C_line = 0;
      C_pos++;
      if (C_pos >= C_mod->npos) {
        C_active = 0;
        C_ended = 1;
      }
    }
  }
}

void cop_fpga_stop(void) {
  C_active = 0;
  C_ended = 0;
  C_paused = 0;
  C_mod = NULL;
  C_last_l = C_last_r = C_peak_l = C_peak_r = 0;
}

int cop_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  cop_fpga_stop();
  C_err[0] = 0;
  C_title[0] = 0;
  if (!src || size < 96u) { cop_set_err("COP: file too small"); return -1; }
  if (size > COP_MAX_FILE) { cop_set_err("COP: over 32 KB"); return -1; }

  const uint8_t *raw = NULL;
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1)) {
    if ((uint32_t)(R_US - t0) > 200000u) { cop_set_err("COP: SDRAM not ready"); return -1; }
  }
  if (src->f) {
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096u) n = 4096u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        cop_set_err("COP: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 14) != ((off - got) >> 14) || off == size)) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  cop_mod_t *mod = (cop_mod_t *)COP_MOD_ADDR;
  if (cop_parse(raw, size, mod) != 0) {
    cop_set_err("COP: bad E-Tracker module");
    return -1;
  }

  C_mod = mod;
  C_file_size = size;
  C_tot_ticks = cop_calc_total_ticks(mod);
  C_cur_ticks = 0;
  C_pos = 0;
  C_line = 0;
  C_quirk = 0;
  C_tempo = 6;
  C_transp = 0;
  C_noise[0] = C_noise[1] = 0;
  memset(C_ch, 0, sizeof(C_ch));
  for (int i = 0; i < 6; i++) {
    C_ch[i].sam_idx = 0xFFu;
    C_ch[i].orn_idx = 0xFFu;
  }
  memset(C_scope_ph, 0, sizeof(C_scope_ph));

  // Dave Hooper SAASound at 8 MHz, 48 kHz output, 2x oversampling (96 kHz internal = >3x max noise clk, ~18 MIPS)
  saa1099_init(&C_saa, 8000000u, 48000u, 1);
  saa1099_clear(&C_saa);
  saa1099_write(&C_saa, 28, 1); // Global sound enable

  C_tick_rem = 0;
  C_active = 1;
  C_ended = 0;
  C_paused = 0;
  info_begin();

  // Prefill ~42 ms
  for (int b = 0; b < 4 && C_active; b++) cop_fpga_service();
  return 0;
}

void cop_fpga_service(void) {
  if (!C_active || C_paused) return;
  int free = audio_free();
  if (free < 256) return;

  int rem = (free > 4096) ? 1024 : 512;
  if (rem > free - 32) rem = free - 32;
  if (rem <= 0) return;

  int vol = C_vol;
  int32_t pk_l = C_peak_l, pk_r = C_peak_r;
  int16_t last_l = (int16_t)C_last_l, last_r = (int16_t)C_last_r;
  int total_out = 0;
  int32_t bl[COP_BLK], br[COP_BLK];

  while (rem > 0 && C_active) {
    if (C_tick_rem == 0) {
      cop_tick_frame();
      if (!C_active) break;
      C_tick_rem = COP_FRAME_SMP;
    }
    int n = rem < COP_BLK ? rem : COP_BLK;
    if ((uint32_t)n > C_tick_rem) n = (int)C_tick_rem;

    for (int i = 0; i < n; i++) { bl[i] = 0; br[i] = 0; }
    saa1099_render(&C_saa, bl, br, n);

    for (int i = 0; i < n; i++) {
      int32_t sl = (bl[i] * vol) >> 6;
      int32_t sr = (br[i] * vol) >> 6;
      if (sl > 32767) sl = 32767; else if (sl < -32768) sl = -32768;
      if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;
      int16_t cl = (int16_t)sl, cr = (int16_t)sr;
      MMIO(0x70) = ((uint32_t)(uint16_t)cl << 16) | (uint32_t)(uint16_t)cr;
      int32_t al = cl < 0 ? -cl : cl;
      int32_t ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }

    C_tick_rem -= (uint32_t)n;
    rem -= n;
    total_out += n;
  }

  C_peak_l = pk_l; C_peak_r = pk_r;
  C_last_l = last_l; C_last_r = last_r;
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
}

int cop_fpga_active(void) { return C_active; }
int cop_fpga_finished(void) { return C_ended; }
const char *cop_fpga_error(void) { return C_err; }
const char *cop_fpga_title(void) { return C_title; }

int cop_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!C_active) return 0;
  if (cur) *cur = C_cur_ticks / 50u;
  if (total) *total = C_tot_ticks / 50u;
  return 2;
}

void cop_fpga_info(fmt_info_t *o) {
  o->channels = 6;
  o->samples = C_mod ? (int)C_mod->nsam_used : 0;
  o->order = (int)C_pos;
  o->pattern = (C_mod && C_pos < C_mod->npos) ? (int)C_mod->order[C_pos].pat : 0;
  o->row = (int)C_line;
  o->song_len = C_mod ? (int)C_mod->npos : 0;
  o->speed = (int)C_tempo;
  o->bpm = 125;
  o->size = C_file_size;
}

void cop_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  memset(o->vu, 0, sizeof(o->vu));
  for (int i = 0; i < 6; i++) {
    uint8_t v = C_saa.vu[i];
    o->vu[i] = v;
    info_channel(i, v);
  }
  o->level_l = C_last_l;
  o->level_r = C_last_r;
  o->peak_l = C_peak_l;
  o->peak_r = C_peak_r;
  o->volume = C_vol;
  o->paused = C_paused;
  C_peak_l = C_peak_r = 0;
}

int cop_fpga_get_volume(void) { return C_vol; }
int cop_fpga_set_volume(int v) {
  if (v < 0) v = 0; else if (v > 64) v = 64;
  C_vol = v;
  return C_vol;
}
int cop_fpga_pause(int on) {
  if (on < 0) C_paused = !C_paused; else C_paused = on ? 1 : 0;
  return C_paused;
}

int cop_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!C_active || !C_mod || !dst || max_rows <= 0 || max_ch <= 0) return 0;
  if (C_pos >= C_mod->npos) return 0;
  const cop_pat_t *pat = &C_mod->pats[C_mod->order[C_pos].pat];
  int rows = pat->len;
  if (rows > max_rows) rows = max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  for (int r = 0; r < rows; r++) {
    for (int j = 0; j < max_ch; j++) {
      int c = ch_off + j;
      if (c < 0 || c >= 6) continue;
      const cop_cell_t *src = &pat->cells[r][c];
      fmt_pat_cell_t *out = &dst[r * max_ch + j];
      if (src->note == 254u) out->note = 254u;
      else if (src->note >= 1u && src->note <= 96u) {
        int n = (int)src->note + 12; // map E-Tracker C-0..B-7 to C-1..B-8
        out->note = (uint8_t)(n <= 120 ? n : 120);
      }
      if (src->sample >= 0) out->ins = (uint8_t)(src->sample + 1);
      if (src->atten >= 0)  out->vol = (uint8_t)((15 - src->atten) * 4 + 1);
      if (src->env >= 0)    { out->eff = 'E'; out->par = (uint8_t)src->env; }
      else if (src->noise >= 0) { out->eff = 'N'; out->par = (uint8_t)src->noise; }
      else if (src->orn >= 0)   { out->eff = 'O'; out->par = (uint8_t)src->orn; }
      else if (src->swap >= 0)  { out->eff = 'S'; out->par = (uint8_t)src->swap; }
    }
  }
  return rows;
}

int cop_fpga_inst_name(int idx1, char *dst, int cap) {
  if (!dst || cap <= 0 || idx1 < 1 || idx1 > 32) return 0;
  static const char pfx[] = "SAA1099 Sample ";
  int i = 0;
  for (; pfx[i] && i < cap - 3; i++) dst[i] = pfx[i];
  if (idx1 >= 10 && i < cap - 2) dst[i++] = (char)('0' + (idx1 / 10));
  if (i < cap - 1) dst[i++] = (char)('0' + (idx1 % 10));
  dst[i] = 0;
  return i;
}

int cop_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!C_active) return 0;
  int n = 6 < max_ch ? 6 : max_ch;
  for (int i = 0; i < n; i++) {
    uint8_t vu = C_saa.vu[i];
    out[i].active = (uint8_t)(vu > 4);
    out[i].pan = C_saa.pan[i];
    out[i].vol = (uint8_t)(vu >> 2);
    out[i].ins = C_ch[i].ui_ins ? C_ch[i].ui_ins : 1;
    out[i].fx_kind = FMT_FX_NONE;
    out[i].eff = 0;
    out[i].par = 0;
    out[i].pad = 0;
  }
  return n;
}

int cop_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!C_active || C_paused || ch < 0 || ch >= 6 || !dst || n <= 0) return 0;
  uint8_t vu = C_saa.vu[ch];
  if (vu <= 4) return 0;
  uint32_t ph = C_scope_ph[ch];
  // Scale scope pitch from SAA1099 oscillator phase increment
  uint32_t step = (C_saa.osc[ch].add >> 3);
  if (step < 0x01000000u) step = 0x01000000u;
  int16_t amp = (int16_t)((int32_t)vu * 96);
  for (int i = 0; i < n; i++) {
    ph += step;
    dst[i] = (ph & 0x80000000u) ? amp : (int16_t)(-amp);
  }
  C_scope_ph[ch] = ph;
  return n;
}
