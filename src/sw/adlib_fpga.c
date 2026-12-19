// Multi-format AdLib / OPL2 / OPL3 music engine for Karabas Go Open Cubic Player
// Runs directly on hardware OPL3 (opl3_soc.v in FPGA, ~0.02 MIPS) with fast_opl SW fallback.
// Formats: DRO (v1/v2), RAW (Rdos), IMF/WLF (id Software), CMF (Creative),
//          HSC, RAD (v1/v1.1), AMD (AMUSIC), SA2 (Surprise! AdLib Tracker 2), LDS (Tyrian).
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include "adlib_fpga.h"
#include "opl3/fast_opl.h"
#include "mmio.h"
#include "audio.h"
#include "player_info.h"

#define ADLIB_MAX_SIZE (4u * 1024u * 1024u)
#define ADLIB_SR       48000u

static const uint8_t op_mod[9] = { 0x00, 0x01, 0x02, 0x08, 0x09, 0x0A, 0x10, 0x11, 0x12 };
static const uint8_t op_car[9] = { 0x03, 0x04, 0x05, 0x0B, 0x0C, 0x0D, 0x13, 0x14, 0x15 };

// Standard 3.579545 MHz OPL2 F-number tables
static const uint16_t fnum_std[12] = {
  0x157, 0x16B, 0x181, 0x198, 0x1B0, 0x1CA, 0x1E5, 0x202, 0x220, 0x241, 0x263, 0x287
};
static const uint16_t fnum_hsc[12] = {
  0x16B, 0x181, 0x198, 0x1B0, 0x1CA, 0x1E5, 0x202, 0x220, 0x241, 0x263, 0x287, 0x2AE
};
static const uint16_t fnum_lds[12] = {
  343, 363, 385, 408, 432, 458, 485, 514, 544, 577, 611, 647
};

// ---- Shared engine state ----
static int      A_active = 0;
static int      A_ended = 0;
static int      A_paused = 0;
static int      A_vol = 64;
static int      A_hw_opl = 0;
static int      A_fmt = ADLIB_AUTO;
static char     A_err[48];
static char     A_title[64];
static uint32_t A_file_size = 0;
static const uint8_t *A_buf = NULL;
static uint32_t A_len = 0;

static uint32_t A_hw_kon_on = 0;
static uint32_t A_hw_kon_off = 0;
static uint8_t  A_hw_rhy_on = 0;
static uint8_t  A_hw_rhy_off = 0;
static fast_opl_t A_sw_opl;

// Timing: exact 48 kHz samples pending until next tick/event
static uint32_t A_wait_s48 = 0;     // 48 kHz samples remaining before next player step
static uint32_t A_played_s48 = 0;
static uint32_t A_total_s48 = 0;    // 0 if unknown
static uint32_t A_tick_rem = 0;     // rational accumulator for non-integer samples/tick
static uint32_t A_tick_num = 960;   // numerator for samples/tick (48000 * mult)
static uint32_t A_tick_den = 1;     // denominator (Hz or PIT divisor)

// Telemetry for OCP UI
static int      A_nch = 9;
static int      A_order = 0, A_song_len = 1, A_pattern = 0, A_row = 0, A_speed = 6, A_bpm = 125;
static uint8_t  A_vu[18];
static uint8_t  A_ch_ins[18];
static uint8_t  A_fnum_lo[18];
static uint8_t  A_opl3_en = 0;
static uint32_t A_scope_ph[18];
static int16_t  A_prev_l = 0, A_prev_r = 0;
static int32_t  A_last_l = 0, A_last_r = 0, A_peak_l = 0, A_peak_r = 0;

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(A_err) - 1; i++) A_err[i] = s[i];
  A_err[i] = 0;
}
static void copy_ascii(char *dst, int cap, const uint8_t *src, int max_in) {
  int o = 0;
  for (int i = 0; i < max_in && src[i] && o < cap - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

// ---- Hardware / Software OPL3 low-level driver ----
static inline void hw_opl_wait_idle(void) {
  (void)R_OPL_STAT;
  (void)R_OPL_STAT;
  uint32_t t0 = R_US;
  while ((R_OPL_STAT & 0x10000u) && (uint32_t)(R_US - t0) < 50000u) {}
}

static inline void hw_opl_reset(void) {
  R_OPL_RUN = 0;
  R_OPL_REG = 0x80000000u;
  A_hw_kon_on = 0;
  A_hw_kon_off = 0;
  A_hw_rhy_on = 0;
  A_hw_rhy_off = 0;
  uint32_t t0 = R_US;
  while (!(R_OPL_STAT & 0x20000u) && (uint32_t)(R_US - t0) < 2000u) {}
}

static inline void hw_opl_latch_keyoff(void) {
  hw_opl_wait_idle();
  R_OPL_RUN = 0x10001u;
  hw_opl_wait_idle();
  A_hw_kon_off = 0;
  A_hw_rhy_off = 0;
}

static uint8_t opl_fnum_to_note(uint16_t fnum, uint8_t oct) {
  if (fnum < 0x80u) return 0;
  int best = 0;
  int best_d = 9999;
  for (int i = 0; i < 12; i++) {
    int d = (int)fnum - (int)fnum_std[i];
    if (d < 0) d = -d;
    if (d < best_d) { best_d = d; best = i; }
  }
  int n = (int)oct * 12 + best + 12;
  if (n < 1) n = 1; else if (n > 119) n = 119;
  return (uint8_t)n;
}

static void opl_w(uint16_t reg, uint8_t val) {
  uint8_t hi = (uint8_t)((reg >> 8) & 1u);
  uint8_t lo = (uint8_t)(reg & 0xFFu);
  if (lo == 0x05u && hi) {
    A_opl3_en = val & 1u;
    if (A_opl3_en) A_nch = 18;
  }
  // In OPL3 mode, OPL2-in-OPL3 captures (DRO/RAW) sometimes write 0xC0..0xC8 with bits 4..5=0 -> ensure L+R!
  if (A_opl3_en && (lo & 0xF0u) == 0xC0u && (lo & 0x0Fu) < 9u && (val & 0x30u) == 0u) {
    val |= 0x30u;
  }
  if (A_hw_opl) {
    if ((lo & 0xF0u) == 0xB0u && lo != 0xBDu && (lo & 0x0Fu) < 9u) {
      uint32_t bit = 1u << (hi * 9 + (lo & 0x0Fu));
      if (val & 0x20u) {
        if (A_hw_kon_off & bit) hw_opl_latch_keyoff();
        A_hw_kon_on |= bit;
      } else {
        if (A_hw_kon_on & bit) A_hw_kon_off |= bit;
        A_hw_kon_on &= ~bit;
      }
    } else if (!hi && lo == 0xBDu) {
      uint8_t r = (val & 0x20u) ? (val & 0x1Fu) : 0u;
      if (r & A_hw_rhy_off) hw_opl_latch_keyoff();
      A_hw_rhy_off |= (uint8_t)(A_hw_rhy_on & ~r);
      A_hw_rhy_on = r;
    }
    R_OPL_REG = (((uint32_t)(reg & 0x1FFu)) << 8) | (uint32_t)val;
  } else {
    fast_opl_write(&A_sw_opl, reg, val);
  }
  if ((lo & 0xF0u) == 0xA0u && (lo & 0x0Fu) < 9u) {
    A_fnum_lo[hi * 9 + (lo & 0x0Fu)] = val;
  } else if ((lo & 0xF0u) == 0xB0u && lo != 0xBDu && (lo & 0x0Fu) < 9u) {
    int c = hi * 9 + (lo & 0x0Fu);
    if (val & 0x20u) {
      A_vu[c] = 224;
      uint16_t fn = (uint16_t)(((uint16_t)(val & 3u) << 8) | A_fnum_lo[c]);
      uint8_t oct = (val >> 2) & 7u;
      uint8_t note = opl_fnum_to_note(fn, oct);
      uint8_t ins = A_ch_ins[c] ? A_ch_ins[c] : (uint8_t)(c + 1);
      if (note) info_note(c, note, ins, 64);
    } else if (A_vu[c] > 64) {
      A_vu[c] = 64;
    }
  }
}

static void opl_init_clean(void) {
  if (A_hw_opl) {
    hw_opl_reset();
    R_OPL_CTL = (uint32_t)A_vol;
  } else {
    fast_opl_reset(&A_sw_opl);
  }
  opl_w(0x01, 0x20); // enable waveform select (OPL2 standard)
}

static uint32_t add_ticks_s48(uint32_t ticks) {
  uint64_t num = (uint64_t)A_tick_rem + (uint64_t)ticks * (uint64_t)A_tick_num;
  uint32_t s = (uint32_t)(num / (uint64_t)A_tick_den);
  A_tick_rem = (uint32_t)(num - (uint64_t)s * (uint64_t)A_tick_den);
  return s;
}

// Hooks exported for adlib_a2m.c
void adlib_opl_w(uint16_t reg, uint8_t val) { opl_w(reg, val); }
void adlib_set_ch_ins(int ch, uint8_t ins) { if (ch >= 0 && ch < 18) A_ch_ins[ch] = ins; }
void adlib_set_tick_hz(uint32_t hz_num, uint32_t hz_den) {
  if (!hz_num) hz_num = 50u;
  if (!hz_den) hz_den = 1u;
  A_tick_num = ADLIB_SR * hz_den;
  A_tick_den = hz_num;
  A_tick_rem = 0;
}

extern int  a2m_init_buf(const uint8_t *buf, uint32_t len, char *title, int title_cap);
extern int  a2m_step(void);
extern void a2m_get_info(int *nch, int *ord, int *slen, int *pat, int *row, int *spd, int *bpm);
extern int  a2m_inst_name(int idx1, char *dst, int cap);
extern int  a2m_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);

// ============================================================================
// 1. DRO (DOSBox Raw OPL v1 & v2)
// ============================================================================
static struct {
  int      ver;       // 1 or 2
  uint32_t pos, end;
  uint8_t  bank;
  uint8_t  sdelay, ldelay;
  uint8_t  cmap_len;
  uint8_t  cmap[128];
} D_dro;

static int dro_init(void) {
  if (A_len < 24 || memcmp(A_buf, "DBRAWOPL", 8) != 0) return -1;
  uint16_t vmaj = le16(A_buf + 8), vmin = le16(A_buf + 10);
  memset(&D_dro, 0, sizeof(D_dro));
  A_tick_num = 48u; A_tick_den = 1u; A_tick_rem = 0; // 1 ms = 48 samples @ 48 kHz
  if (vmaj == 0 && vmin == 1) {
    D_dro.ver = 1;
    uint32_t len_ms = le32(A_buf + 12);
    uint32_t len_b  = le32(A_buf + 16);
    uint8_t hw = A_buf[20];
    A_nch = (hw >= 1) ? 18 : 9;
    A_total_s48 = len_ms * 48u;
    D_dro.pos = (A_len >= 24 && A_buf[21] == 0 && A_buf[22] == 0 && A_buf[23] == 0) ? 24u : 21u;
    D_dro.end = (D_dro.pos + len_b <= A_len) ? (D_dro.pos + len_b) : A_len;
    return 0;
  } else if (vmaj == 2 && vmin == 0) {
    if (A_len < 26) return -1;
    D_dro.ver = 2;
    uint32_t pairs  = le32(A_buf + 12);
    uint32_t len_ms = le32(A_buf + 16);
    uint8_t hw = A_buf[20];
    if (A_buf[22] != 0) { set_err("DRO v2: compressed unsupported"); return -1; }
    D_dro.sdelay = A_buf[23];
    D_dro.ldelay = A_buf[24];
    D_dro.cmap_len = A_buf[25];
    if (D_dro.cmap_len > 128 || 26u + D_dro.cmap_len > A_len) return -1;
    memcpy(D_dro.cmap, A_buf + 26, D_dro.cmap_len);
    D_dro.pos = 26u + D_dro.cmap_len;
    D_dro.end = D_dro.pos + pairs * 2u;
    if (D_dro.end > A_len) D_dro.end = A_len;
    A_nch = (hw >= 1) ? 18 : 9;
    A_total_s48 = len_ms * 48u;
    return 0;
  } else {
    // DRO v0 (early DOSBox): no version field; [len_ms @8][len_bytes @12][hw_type @16][data @17..]
    // Note: do NOT force 0x105=1 here because DRO v0 OPL2 tracks omit 0xC0 L/R bits!
    D_dro.ver = 1;
    uint32_t len_ms = le32(A_buf + 8);
    uint32_t len_b  = le32(A_buf + 12);
    uint8_t hw = A_buf[16];
    A_nch = (hw >= 1) ? 18 : 9;
    A_total_s48 = len_ms * 48u;
    D_dro.pos = 17u;
    D_dro.end = (D_dro.pos + len_b <= A_len) ? (D_dro.pos + len_b) : A_len;
    return 0;
  }
}

static void dro_step(void) {
  int guard = 0;
  while (A_wait_s48 == 0 && A_active && guard++ < 2048) {
    if (D_dro.ver == 1) {
      if (D_dro.pos >= D_dro.end) { A_active = 0; A_ended = 1; return; }
      uint8_t c = A_buf[D_dro.pos++];
      if (c == 0x00) {
        if (D_dro.pos >= D_dro.end) { A_active = 0; A_ended = 1; return; }
        A_wait_s48 = ((uint32_t)A_buf[D_dro.pos++] + 1u) * 48u;
      } else if (c == 0x01) {
        if (D_dro.pos + 2 > D_dro.end) { A_active = 0; A_ended = 1; return; }
        uint32_t ms = (uint32_t)le16(A_buf + D_dro.pos) + 1u;
        D_dro.pos += 2;
        A_wait_s48 = ms * 48u;
      } else if (c == 0x02) {
        D_dro.bank = 0;
      } else if (c == 0x03) {
        D_dro.bank = 1;
      } else if (c == 0x04) {
        if (D_dro.pos + 2 > D_dro.end) { A_active = 0; A_ended = 1; return; }
        uint8_t r = A_buf[D_dro.pos++], v = A_buf[D_dro.pos++];
        opl_w((uint16_t)(((uint16_t)D_dro.bank << 8) | r), v);
      } else {
        if (D_dro.pos >= D_dro.end) { A_active = 0; A_ended = 1; return; }
        opl_w((uint16_t)(((uint16_t)D_dro.bank << 8) | c), A_buf[D_dro.pos++]);
      }
    } else {
      if (D_dro.pos + 2 > D_dro.end) { A_active = 0; A_ended = 1; return; }
      uint8_t code = A_buf[D_dro.pos], val = A_buf[D_dro.pos + 1];
      D_dro.pos += 2;
      if (code == D_dro.sdelay) {
        A_wait_s48 = ((uint32_t)val + 1u) * 48u;
      } else if (code == D_dro.ldelay) {
        A_wait_s48 = (((uint32_t)val + 1u) << 8) * 48u;
      } else {
        uint16_t bank = (code & 0x80u) ? 0x100u : 0u;
        uint8_t idx = code & 0x7Fu;
        if (idx < D_dro.cmap_len) opl_w(bank | D_dro.cmap[idx], val);
      }
    }
  }
}

// ============================================================================
// 2. RAW (Rdos Raw OPL Capture)
// ============================================================================
static struct {
  uint32_t pos;
  uint16_t clock;
  uint8_t  bank;
} D_raw;

static void raw_set_clock(uint16_t clk) {
  D_raw.clock = clk ? clk : 0xFFFFu;
  // tick_hz = 1193180 / clock -> samples_per_tick = 48000 * clock / 1193180
  A_tick_num = 48000u * (uint32_t)D_raw.clock;
  A_tick_den = 1193180u;
}

static int raw_init(void) {
  if (A_len < 12 || memcmp(A_buf, "RAWADATA", 8) != 0) return -1;
  D_raw.pos = 10;
  D_raw.bank = 0;
  A_tick_rem = 0;
  raw_set_clock(le16(A_buf + 8));
  A_nch = 9;
  return 0;
}

static void raw_step(void) {
  int guard = 0;
  while (A_wait_s48 == 0 && A_active && guard++ < 2048) {
    if (D_raw.pos + 2 > A_len) { A_active = 0; A_ended = 1; return; }
    uint8_t dat = A_buf[D_raw.pos], reg = A_buf[D_raw.pos + 1];
    D_raw.pos += 2;
    if (reg == 0x00) {
      A_wait_s48 = add_ticks_s48(dat ? dat : 1u);
    } else if (reg == 0x02) {
      if (dat == 0x00) {
        if (D_raw.pos + 2 <= A_len) { raw_set_clock(le16(A_buf + D_raw.pos)); D_raw.pos += 2; }
      } else if (dat == 0x01) {
        D_raw.bank = 0;
      } else if (dat == 0x02) {
        D_raw.bank = 1;
        opl_w(0x105, 0x01);
      }
    } else if (reg == 0xFF && dat == 0xFF) {
      A_active = 0; A_ended = 1; return;
    } else {
      opl_w((uint16_t)(((uint16_t)D_raw.bank << 8) | reg), dat);
    }
  }
}

// ============================================================================
// 3. IMF / WLF (id Software Music Format: Wolf3D, Keen, Duke2, Cosmo, etc.)
// ============================================================================
static struct {
  uint32_t pos, end;
} D_imf;

static int imf_init(int is_wlf) {
  if (A_len < 8) return -1;
  uint16_t hsz = le16(A_buf);
  if (hsz != 0 && (uint32_t)hsz + 2u <= A_len && (hsz & 3u) == 0u) {
    D_imf.pos = 2;
    D_imf.end = 2u + hsz;
    // Check optional tag after IMF data (e.g. Title)
    if (D_imf.end + 4 < A_len && A_buf[D_imf.end] == 0x1Au) {
      copy_ascii(A_title, (int)sizeof(A_title), A_buf + D_imf.end + 1, (int)(A_len - D_imf.end - 1));
    }
  } else {
    D_imf.pos = 0;
    D_imf.end = A_len & ~3u;
  }
  uint32_t hz = is_wlf ? 700u : 560u;
  A_tick_num = ADLIB_SR;
  A_tick_den = hz;
  A_tick_rem = 0;
  // Compute total duration in 48 kHz samples
  uint64_t tot_t = 0;
  for (uint32_t p = D_imf.pos; p + 4 <= D_imf.end; p += 4) tot_t += le16(A_buf + p + 2);
  A_total_s48 = (uint32_t)((tot_t * (uint64_t)ADLIB_SR) / hz);
  A_nch = 9;
  return 0;
}

static void imf_step(void) {
  int guard = 0;
  while (A_wait_s48 == 0 && A_active && guard++ < 2048) {
    if (D_imf.pos + 4 > D_imf.end) { A_active = 0; A_ended = 1; return; }
    uint8_t reg = A_buf[D_imf.pos];
    uint8_t val = A_buf[D_imf.pos + 1];
    uint16_t dly = le16(A_buf + D_imf.pos + 2);
    D_imf.pos += 4;
    opl_w(reg, val);
    if (dly) A_wait_s48 = add_ticks_s48(dly);
  }
}

// ============================================================================
// 4. CMF (Creative Music Format - Sound Blaster OPL2 MIDI)
// ============================================================================
static struct {
  uint32_t pos, start;
  uint32_t ins_off;
  uint16_t num_ins;
  uint8_t  running;
  uint8_t  rhythm;
  uint8_t  reg_bd;
  uint8_t  m_prog[16];
  uint8_t  m_vol[16];
  int16_t  m_bend[16];
  // 9 OPL2 hardware voices
  uint8_t  v_on[9];
  uint8_t  v_ch[9];
  uint8_t  v_note[9];
  uint8_t  v_ins[9];
  uint8_t  v_ksl_m[9];
  uint8_t  v_ksl_c[9];
  uint8_t  v_conn[9];
  uint32_t v_age[9];
  uint32_t age_seq;
} D_cmf;

static uint32_t cmf_read_vlq(void) {
  uint32_t v = 0;
  for (int i = 0; i < 4 && D_cmf.pos < A_len; i++) {
    uint8_t b = A_buf[D_cmf.pos++];
    v = (v << 7) | (b & 0x7Fu);
    if (!(b & 0x80u)) break;
  }
  return v;
}

static void cmf_load_sbi(int v, uint8_t ins) {
  if (ins >= D_cmf.num_ins) ins = 0;
  uint32_t off = D_cmf.ins_off + (uint32_t)ins * 16u;
  if (off + 11u > A_len) return;
  const uint8_t *s = A_buf + off;
  uint8_t m = op_mod[v], c = op_car[v];
  opl_w(0x20u + m, s[0]); opl_w(0x20u + c, s[1]);
  opl_w(0x40u + m, s[2]); opl_w(0x40u + c, s[3]);
  opl_w(0x60u + m, s[4]); opl_w(0x60u + c, s[5]);
  opl_w(0x80u + m, s[6]); opl_w(0x80u + c, s[7]);
  opl_w(0xE0u + m, s[8]); opl_w(0xE0u + c, s[9]);
  opl_w(0xC0u + (uint8_t)v, s[10]);
  D_cmf.v_ins[v] = ins;
  D_cmf.v_ksl_m[v] = s[2];
  D_cmf.v_ksl_c[v] = s[3];
  D_cmf.v_conn[v] = s[10] & 1u;
  A_ch_ins[v] = (uint8_t)(ins + 1);
}

static void cmf_set_vol(int v, uint8_t vel, uint8_t cvol) {
  uint32_t amp = ((uint32_t)vel * (uint32_t)cvol) >> 7; // 0..127
  uint32_t att = (127u - amp) >> 2;                     // 0..31 dB-ish
  uint32_t tl_c = (D_cmf.v_ksl_c[v] & 0x3Fu) + att;
  if (tl_c > 63u) tl_c = 63u;
  opl_w(0x40u + op_car[v], (uint8_t)((D_cmf.v_ksl_c[v] & 0xC0u) | tl_c));
  if (D_cmf.v_conn[v]) {
    uint32_t tl_m = (D_cmf.v_ksl_m[v] & 0x3Fu) + att;
    if (tl_m > 63u) tl_m = 63u;
    opl_w(0x40u + op_mod[v], (uint8_t)((D_cmf.v_ksl_m[v] & 0xC0u) | tl_m));
  }
}

static void cmf_set_pitch(int v, uint8_t note, int16_t bend, int kon) {
  int n = (int)note - 12;
  if (n < 0) n = 0; else if (n > 95) n = 95;
  int oct = n / 12;
  if (oct > 7) oct = 7;
  int fn = (int)fnum_std[n % 12];
  if (bend) {
    fn += (fn * bend) >> 14;
    if (fn < 1) fn = 1; else if (fn > 1023) fn = 1023;
  }
  opl_w(0xA0u + (uint8_t)v, (uint8_t)(fn & 0xFF));
  opl_w(0xB0u + (uint8_t)v, (uint8_t)((kon ? 0x20 : 0) | ((oct & 7) << 2) | ((fn >> 8) & 3)));
}

static int cmf_init(void) {
  if (A_len < 40 || memcmp(A_buf, "CTMF", 4) != 0) return -1;
  uint16_t ver = le16(A_buf + 4);
  memset(&D_cmf, 0, sizeof(D_cmf));
  D_cmf.ins_off = le16(A_buf + 6);
  D_cmf.start   = le16(A_buf + 8);
  D_cmf.pos     = D_cmf.start;
  uint16_t clk  = le16(A_buf + 12);
  if (!clk) clk = 96;
  uint16_t title_off = le16(A_buf + 14);
  if (title_off && title_off < A_len) copy_ascii(A_title, (int)sizeof(A_title), A_buf + title_off, (int)(A_len - title_off));
  D_cmf.num_ins = (ver >= 0x0101u) ? le16(A_buf + 36) : A_buf[36];
  if (!D_cmf.num_ins) D_cmf.num_ins = 128;
  for (int i = 0; i < 16; i++) { D_cmf.m_prog[i] = (uint8_t)i; D_cmf.m_vol[i] = 127; }
  for (int v = 0; v < 9; v++) D_cmf.v_ins[v] = 0xFF;
  A_tick_num = ADLIB_SR;
  A_tick_den = clk;
  A_tick_rem = 0;
  A_nch = 9;
  // Read initial delta time
  uint32_t d0 = cmf_read_vlq();
  if (d0) A_wait_s48 = add_ticks_s48(d0);
  return 0;
}

static void cmf_step(void) {
  int guard = 0;
  while (A_wait_s48 == 0 && A_active && guard++ < 512) {
    if (D_cmf.pos >= A_len) { A_active = 0; A_ended = 1; return; }
    uint8_t st = A_buf[D_cmf.pos];
    if (st & 0x80u) {
      D_cmf.pos++;
      if (st < 0xF0u) D_cmf.running = st;
    } else {
      st = D_cmf.running;
    }
    uint8_t cmd = st & 0xF0u, ch = st & 0x0Fu;
    if (st == 0xFFu) {
      if (D_cmf.pos >= A_len) { A_active = 0; A_ended = 1; return; }
      uint8_t mt = A_buf[D_cmf.pos++];
      uint32_t ml = cmf_read_vlq();
      if (mt == 0x2Fu) { A_active = 0; A_ended = 1; return; }
      D_cmf.pos += ml;
    } else if (st == 0xF0u || st == 0xF7u) {
      uint32_t sl = cmf_read_vlq();
      D_cmf.pos += sl;
    } else if (cmd == 0x80u || cmd == 0x90u) {
      if (D_cmf.pos + 2 > A_len) { A_active = 0; A_ended = 1; return; }
      uint8_t note = A_buf[D_cmf.pos++], vel = A_buf[D_cmf.pos++];
      int is_on = (cmd == 0x90u && vel > 0);
      if (D_cmf.rhythm && ch >= 11u) {
        static const uint8_t rbit[5] = { 0x10, 0x08, 0x04, 0x02, 0x01 }; // BD, SD, TT, CY, HH
        static const uint8_t rch[5]  = { 6, 7, 8, 8, 7 };
        int ri = (int)(ch - 11u);
        if (ri < 5) {
          if (is_on) {
            uint8_t ins = D_cmf.m_prog[ch];
            if (ins >= D_cmf.num_ins) ins = 0;
            uint32_t ioff = D_cmf.ins_off + (uint32_t)ins * 16u;
            if (ioff + 11u <= A_len) {
              const uint8_t *s = A_buf + ioff;
              uint32_t att = (127u - (((uint32_t)vel * (uint32_t)D_cmf.m_vol[ch]) >> 7)) >> 2;
              if (ri == 0) {
                // Bass Drum: full 2-op ch 6
                cmf_load_sbi(6, ins);
                cmf_set_vol(6, vel, D_cmf.m_vol[ch]);
              } else {
                // Single-operator rhythm voices (SD=car7, TT=mod8, CY=car8, HH=mod7) — never clobber partner!
                uint8_t op = (ri == 1) ? op_car[7] : (ri == 2) ? op_mod[8] : (ri == 3) ? op_car[8] : op_mod[7];
                int use_car = (ri == 1 || ri == 3);
                uint8_t ksl = s[use_car ? 3 : 2];
                uint32_t tl = (ksl & 0x3Fu) + att; if (tl > 63u) tl = 63u;
                opl_w(0x20u + op, s[use_car ? 1 : 0]);
                opl_w(0x40u + op, (uint8_t)((ksl & 0xC0u) | tl));
                opl_w(0x60u + op, s[use_car ? 5 : 4]);
                opl_w(0x80u + op, s[use_car ? 7 : 6]);
                opl_w(0xE0u + op, s[use_car ? 9 : 8]);
              }
            }
            cmf_set_pitch(rch[ri], note, 0, 0);
            D_cmf.reg_bd &= (uint8_t)~rbit[ri];
            opl_w(0xBD, D_cmf.reg_bd);
            D_cmf.reg_bd |= rbit[ri];
            opl_w(0xBD, D_cmf.reg_bd);
            A_vu[rch[ri]] = 224;
          } else {
            D_cmf.reg_bd &= (uint8_t)~rbit[ri];
            opl_w(0xBD, D_cmf.reg_bd);
          }
        }
      } else {
        int maxv = D_cmf.rhythm ? 6 : 9;
        if (!is_on) {
          for (int v = 0; v < maxv; v++) {
            if (D_cmf.v_on[v] && D_cmf.v_ch[v] == ch && D_cmf.v_note[v] == note) {
              D_cmf.v_on[v] = 0;
              cmf_set_pitch(v, note, D_cmf.m_bend[ch], 0);
            }
          }
        } else {
          // Find free or oldest voice
          int best = -1;
          uint32_t best_age = 0xFFFFFFFFu;
          for (int v = 0; v < maxv; v++) {
            if (!D_cmf.v_on[v]) {
              if (D_cmf.v_ins[v] == D_cmf.m_prog[ch]) { best = v; break; }
              if (best < 0 || D_cmf.v_age[v] < best_age) { best = v; best_age = D_cmf.v_age[v]; }
            }
          }
          if (best < 0) {
            best = 0; best_age = D_cmf.v_age[0];
            for (int v = 1; v < maxv; v++) if (D_cmf.v_age[v] < best_age) { best = v; best_age = D_cmf.v_age[v]; }
          }
          if (D_cmf.v_on[best]) cmf_set_pitch(best, D_cmf.v_note[best], 0, 0);
          if (D_cmf.v_ins[best] != D_cmf.m_prog[ch]) cmf_load_sbi(best, D_cmf.m_prog[ch]);
          cmf_set_vol(best, vel, D_cmf.m_vol[ch]);
          cmf_set_pitch(best, note, D_cmf.m_bend[ch], 1);
          D_cmf.v_on[best] = 1; D_cmf.v_ch[best] = ch; D_cmf.v_note[best] = note;
          D_cmf.v_age[best] = ++D_cmf.age_seq;
        }
      }
    } else if (cmd == 0xB0u) {
      if (D_cmf.pos + 2 > A_len) { A_active = 0; A_ended = 1; return; }
      uint8_t cc = A_buf[D_cmf.pos++], val = A_buf[D_cmf.pos++];
      if (cc == 0x67u) {
        D_cmf.rhythm = (val != 0);
        D_cmf.reg_bd = D_cmf.rhythm ? 0x20u : 0x00u;
        opl_w(0xBD, D_cmf.reg_bd);
      } else if (cc == 0x07u) {
        D_cmf.m_vol[ch] = val;
      } else if (cc == 0x7Bu) {
        for (int v = 0; v < 9; v++) if (D_cmf.v_on[v] && D_cmf.v_ch[v] == ch) {
          D_cmf.v_on[v] = 0; cmf_set_pitch(v, D_cmf.v_note[v], 0, 0);
        }
      }
    } else if (cmd == 0xC0u) {
      if (D_cmf.pos >= A_len) { A_active = 0; A_ended = 1; return; }
      D_cmf.m_prog[ch] = A_buf[D_cmf.pos++];
    } else if (cmd == 0xD0u) {
      D_cmf.pos++;
    } else if (cmd == 0xE0u) {
      if (D_cmf.pos + 2 > A_len) { A_active = 0; A_ended = 1; return; }
      uint8_t lsb = A_buf[D_cmf.pos++], msb = A_buf[D_cmf.pos++];
      D_cmf.m_bend[ch] = (int16_t)((((int)msb << 7) | lsb) - 8192);
      for (int v = 0; v < 9; v++) if (D_cmf.v_on[v] && D_cmf.v_ch[v] == ch)
        cmf_set_pitch(v, D_cmf.v_note[v], D_cmf.m_bend[ch], 1);
    } else if (cmd == 0xA0u) {
      D_cmf.pos += 2;
    }
    if (D_cmf.pos >= A_len) { A_active = 0; A_ended = 1; return; }
    uint32_t dt = cmf_read_vlq();
    if (dt) A_wait_s48 = add_ticks_s48(dt);
  }
}

// ============================================================================
// 5. HSC (Hannes Seifert / AdLib Tracker)
// ============================================================================
static struct {
  int     ord, row, speed, del, loops;
  uint8_t ch_ins[9];
  uint8_t ch_freq[9];
  uint8_t ch_oct[9];
  int8_t  ch_slide[9];
  uint8_t reg_bd;
} D_hsc;

static void hsc_set_ins(int ch, uint8_t ins) {
  ins &= 0x7Fu;
  const uint8_t *s = A_buf + (uint32_t)ins * 12u;
  uint8_t m = op_mod[ch], c = op_car[ch];
  opl_w(0xB0u + (uint8_t)ch, 0);
  opl_w(0x20u + c, s[0]); opl_w(0x20u + m, s[1]);
  opl_w(0x40u + c, s[2]); opl_w(0x40u + m, s[3]);
  opl_w(0x60u + c, s[4]); opl_w(0x60u + m, s[5]);
  opl_w(0x80u + c, s[6]); opl_w(0x80u + m, s[7]);
  opl_w(0xC0u + (uint8_t)ch, s[8]);
  opl_w(0xE0u + c, s[9]); opl_w(0xE0u + m, s[10]);
  D_hsc.ch_ins[ch] = ins;
  D_hsc.ch_slide[ch] = (int8_t)(s[11] >> 4);
  A_ch_ins[ch] = (uint8_t)(ins + 1);
}

static int hsc_init(void) {
  if (A_len < 1587u + 1152u) return -1;
  memset(&D_hsc, 0, sizeof(D_hsc));
  D_hsc.speed = 2; D_hsc.del = 1;
  // Count valid orders
  int slen = 0;
  while (slen < 51 && A_buf[0x600 + slen] < 0x80u) slen++;
  if (slen == 0) return -1;
  A_song_len = slen;
  A_speed = 2; A_bpm = 125; A_nch = 9;
  A_tick_num = 48000u * 65536u; A_tick_den = 1193180u; A_tick_rem = 0; // 18.2065 Hz
  for (int ch = 0; ch < 9; ch++) hsc_set_ins(ch, (uint8_t)ch);
  return 0;
}

static void hsc_step(void) {
  A_wait_s48 = add_ticks_s48(1);
  if (--D_hsc.del > 0) return;
  D_hsc.del = D_hsc.speed;

  if (D_hsc.ord >= 51) { A_active = 0; A_ended = 1; return; }
  uint8_t pat = A_buf[0x600 + D_hsc.ord];
  if (pat >= 0x80u) {
    if (pat == 0xFFu || D_hsc.loops >= 1) { A_active = 0; A_ended = 1; return; }
    D_hsc.ord = pat & 0x7Fu;
    D_hsc.loops++;
    pat = A_buf[0x600 + D_hsc.ord];
    if (pat >= 0x80u) { A_active = 0; A_ended = 1; return; }
  }
  uint32_t poff = 0x633u + (uint32_t)pat * 1152u + (uint32_t)D_hsc.row * 18u;
  if (poff + 18u > A_len) { A_active = 0; A_ended = 1; return; }

  A_order = D_hsc.ord; A_pattern = pat; A_row = D_hsc.row; A_speed = D_hsc.speed;
  int pat_break = 0;

  for (int ch = 0; ch < 9; ch++) {
    uint8_t note = A_buf[poff + ch * 2];
    uint8_t eff  = A_buf[poff + ch * 2 + 1];
    if (note == 0x80u) {
      hsc_set_ins(ch, eff);
      continue;
    }
    if (note == 0x7Fu) {
      opl_w(0xB0u + (uint8_t)ch, D_hsc.ch_oct[ch] & 0x1Fu);
    } else if (note >= 1u && note <= 0x60u) {
      int n = (int)(note - 1u);
      uint16_t fn = (uint16_t)((int)fnum_hsc[n % 12] + D_hsc.ch_slide[ch]);
      uint8_t oct = (uint8_t)(n / 12);
      if (oct > 7) oct = 7;
      D_hsc.ch_freq[ch] = (uint8_t)(fn & 0xFFu);
      D_hsc.ch_oct[ch]  = (uint8_t)((oct << 2) | ((fn >> 8) & 3u));
      opl_w(0xB0u + (uint8_t)ch, D_hsc.ch_oct[ch]); // key-off first
      opl_w(0xA0u + (uint8_t)ch, D_hsc.ch_freq[ch]);
      opl_w(0xB0u + (uint8_t)ch, (uint8_t)(0x20u | D_hsc.ch_oct[ch]));
    }
    uint8_t ehi = eff & 0xF0u, elo = eff & 0x0Fu;
    if (eff == 0x01u) pat_break = 1;
    else if (eff == 0x05u) { D_hsc.reg_bd |= 0x20u; opl_w(0xBD, D_hsc.reg_bd); }
    else if (eff == 0x06u) { D_hsc.reg_bd &= ~0x20u; opl_w(0xBD, D_hsc.reg_bd); }
    else if (ehi == 0x10u) {
      uint16_t fn = (uint16_t)(((D_hsc.ch_oct[ch] & 3u) << 8) | D_hsc.ch_freq[ch]) + elo + 1u;
      D_hsc.ch_freq[ch] = (uint8_t)(fn & 0xFFu);
      D_hsc.ch_oct[ch]  = (uint8_t)((D_hsc.ch_oct[ch] & 0xFCu) | ((fn >> 8) & 3u));
      opl_w(0xA0u + (uint8_t)ch, D_hsc.ch_freq[ch]);
      opl_w(0xB0u + (uint8_t)ch, (uint8_t)(0x20u | D_hsc.ch_oct[ch]));
    } else if (ehi == 0x20u) {
      int fn = (int)(((D_hsc.ch_oct[ch] & 3u) << 8) | D_hsc.ch_freq[ch]) - (int)(elo + 1u);
      if (fn < 0) fn = 0;
      D_hsc.ch_freq[ch] = (uint8_t)(fn & 0xFFu);
      D_hsc.ch_oct[ch]  = (uint8_t)((D_hsc.ch_oct[ch] & 0xFCu) | ((fn >> 8) & 3u));
      opl_w(0xA0u + (uint8_t)ch, D_hsc.ch_freq[ch]);
      opl_w(0xB0u + (uint8_t)ch, (uint8_t)(0x20u | D_hsc.ch_oct[ch]));
    } else if (ehi == 0xA0u) {
      const uint8_t *s = A_buf + (uint32_t)D_hsc.ch_ins[ch] * 12u;
      opl_w(0x40u + op_car[ch], (uint8_t)((s[2] & 0xC0u) | (elo << 2)));
    } else if (ehi == 0xB0u) {
      const uint8_t *s = A_buf + (uint32_t)D_hsc.ch_ins[ch] * 12u;
      opl_w(0x40u + op_mod[ch], (uint8_t)((s[3] & 0xC0u) | (elo << 2)));
    } else if (ehi == 0xC0u) {
      const uint8_t *s = A_buf + (uint32_t)D_hsc.ch_ins[ch] * 12u;
      opl_w(0x40u + op_car[ch], (uint8_t)((s[2] & 0xC0u) | (elo << 2)));
      if (s[8] & 1u) opl_w(0x40u + op_mod[ch], (uint8_t)((s[3] & 0xC0u) | (elo << 2)));
    } else if (ehi == 0xF0u) {
      D_hsc.speed = (int)elo + 1;
      D_hsc.del = D_hsc.speed;
    }
  }

  D_hsc.row++;
  if (pat_break || D_hsc.row >= 64) {
    D_hsc.row = 0;
    D_hsc.ord++;
    if (D_hsc.ord >= 51 || A_buf[0x600 + D_hsc.ord] == 0xFFu) {
      A_active = 0; A_ended = 1;
    }
  }
}

// ============================================================================
// 6. RAD (Reality AdLib Tracker v1.0 & v1.1)
// ============================================================================
static struct {
  uint8_t  inst[32][11];
  uint8_t  order[128];
  uint8_t  ord_len;
  uint16_t pat_off[32];
  int      ord, row, speed, cnt, loops;
  uint16_t ch_freq[9];
  uint8_t  ch_oct[9];
  uint8_t  ch_kon[9];
  uint8_t  ch_vol[9];
  uint8_t  ch_ins[9];
  int8_t   ch_pslide[9];
  int8_t   ch_vslide[9];
  int16_t  ch_ptgt_lin[9];
  uint8_t  ch_ptgt_set[9];
  uint8_t  ch_pspd[9];
  uint8_t  ch_pspd_mem[9];
} D_rad;

static int rad_pitch_to_lin(uint8_t o, uint16_t f) {
  return (int)o * 0x157 + ((int)f - 0x157);
}

static void rad_lin_to_pitch(int lin, uint16_t *f, uint8_t *o) {
  if (lin < 0) lin = 0;
  else if (lin > 8 * 0x157) lin = 8 * 0x157;
  int oc = lin / 0x157;
  int fn = (lin % 0x157) + 0x157;
  if (oc > 7) { oc = 7; fn = 0x2AE; }
  *o = (uint8_t)oc;
  *f = (uint16_t)fn;
}

static void rad_set_vol(int ch, int vol) {
  if (vol < 0) vol = 0; else if (vol > 63) vol = 63;
  D_rad.ch_vol[ch] = (uint8_t)vol;
  uint8_t inv = (uint8_t)(63 - vol);
  const uint8_t *s = D_rad.inst[D_rad.ch_ins[ch] & 31];
  opl_w(0x40u + op_car[ch], (uint8_t)((s[2] & 0xC0u) | inv));
  if (s[8] & 1u) opl_w(0x40u + op_mod[ch], (uint8_t)((s[3] & 0xC0u) | inv));
  if (vol == 0) A_vu[ch] = 0;
}

static void rad_load_ins(int ch, uint8_t ins) {
  ins &= 31u;
  D_rad.ch_ins[ch] = ins;
  A_ch_ins[ch] = ins;
  const uint8_t *s = D_rad.inst[ins];
  uint8_t c = op_car[ch], m = op_mod[ch];
  opl_w(0x20u + c, s[0]); opl_w(0x20u + m, s[1]);
  opl_w(0x40u + c, s[2]); opl_w(0x40u + m, s[3]);
  opl_w(0x60u + c, s[4]); opl_w(0x60u + m, s[5]);
  opl_w(0x80u + c, s[6]); opl_w(0x80u + m, s[7]);
  opl_w(0xC0u + (uint8_t)ch, s[8]);
  opl_w(0xE0u + c, s[9]); opl_w(0xE0u + m, s[10]);
  D_rad.ch_vol[ch] = (uint8_t)(63u - (s[2] & 0x3Fu));
}

static void rad_set_freq(int ch, uint16_t f, uint8_t oct, int kon) {
  D_rad.ch_freq[ch] = f;
  D_rad.ch_oct[ch] = oct;
  D_rad.ch_kon[ch] = (uint8_t)(kon ? 1u : 0u);
  opl_w(0xA0u + (uint8_t)ch, (uint8_t)(f & 0xFFu));
  opl_w(0xB0u + (uint8_t)ch, (uint8_t)((kon ? 0x20u : 0u) | ((oct & 7u) << 2) | ((f >> 8) & 3u)));
}

static int rad_init(void) {
  if (A_len < 32 || memcmp(A_buf, "RAD by REALiTY!!", 16) != 0) return -1;
  uint8_t ver = A_buf[16];
  if (ver != 0x10u && ver != 0x11u) { set_err("RAD: v2 not supported yet"); return -1; }
  memset(&D_rad, 0, sizeof(D_rad));
  uint8_t flags = A_buf[17];
  D_rad.speed = (flags & 0x1Fu) ? (flags & 0x1Fu) : 6;
  D_rad.cnt = 1;
  uint32_t pos = 18;
  if (flags & 0x80u) {
    uint32_t s0 = pos;
    while (pos < A_len && A_buf[pos] != 0) pos++;
    copy_ascii(A_title, (int)sizeof(A_title), A_buf + s0, (int)(pos - s0));
    if (pos < A_len) pos++;
  }
  while (pos < A_len) {
    uint8_t idx = A_buf[pos++];
    if (idx == 0) break;
    if (pos + 11 > A_len) return -1;
    if (idx <= 31) memcpy(D_rad.inst[idx], A_buf + pos, 11);
    pos += 11;
  }
  if (pos >= A_len) return -1;
  D_rad.ord_len = A_buf[pos++];
  if (D_rad.ord_len > 128 || pos + D_rad.ord_len + 64u > A_len) return -1;
  memcpy(D_rad.order, A_buf + pos, D_rad.ord_len);
  pos += D_rad.ord_len;
  for (int i = 0; i < 32; i++) { D_rad.pat_off[i] = le16(A_buf + pos); pos += 2; }
  if (flags & 0x40u) { // slow timer (18.2 Hz)
    A_tick_num = 48000u * 65536u; A_tick_den = 1193180u;
  } else {             // normal 50 Hz
    A_tick_num = ADLIB_SR; A_tick_den = 50u;
  }
  A_tick_rem = 0;
  A_song_len = D_rad.ord_len; A_speed = D_rad.speed; A_bpm = (flags & 0x40u) ? 45 : 125; A_nch = 9;
  return 0;
}

static void rad_step(void) {
  A_wait_s48 = add_ticks_s48(1);
  if (--D_rad.cnt > 0) {
    // Tick effects: slides & volume slides
    for (int ch = 0; ch < 9; ch++) {
      if (D_rad.ch_vslide[ch]) rad_set_vol(ch, (int)D_rad.ch_vol[ch] + D_rad.ch_vslide[ch]);
      if (D_rad.ch_pslide[ch] && D_rad.ch_freq[ch]) {
        int lin = rad_pitch_to_lin(D_rad.ch_oct[ch], D_rad.ch_freq[ch]) + (int)D_rad.ch_pslide[ch];
        uint16_t fn; uint8_t oc;
        rad_lin_to_pitch(lin, &fn, &oc);
        rad_set_freq(ch, fn, oc, D_rad.ch_kon[ch]);
      }
      if (D_rad.ch_pspd[ch] && D_rad.ch_ptgt_set[ch] && D_rad.ch_freq[ch]) {
        int cur = rad_pitch_to_lin(D_rad.ch_oct[ch], D_rad.ch_freq[ch]);
        int tgt = (int)D_rad.ch_ptgt_lin[ch];
        int d = (int)D_rad.ch_pspd[ch];
        if (cur < tgt) { cur += d; if (cur > tgt) cur = tgt; }
        else if (cur > tgt) { cur -= d; if (cur < tgt) cur = tgt; }
        uint16_t fn; uint8_t oc;
        rad_lin_to_pitch(cur, &fn, &oc);
        rad_set_freq(ch, fn, oc, D_rad.ch_kon[ch]);
      }
    }
    return;
  }
  D_rad.cnt = D_rad.speed;

  if (D_rad.ord >= D_rad.ord_len) { A_active = 0; A_ended = 1; return; }
  uint8_t pat = D_rad.order[D_rad.ord];
  if (pat >= 0x80u) {
    if (D_rad.loops >= 1) { A_active = 0; A_ended = 1; return; }
    D_rad.ord = pat & 0x7Fu;
    D_rad.loops++;
    if (D_rad.ord >= D_rad.ord_len) { A_active = 0; A_ended = 1; return; }
    pat = D_rad.order[D_rad.ord];
  }
  A_order = D_rad.ord; A_pattern = pat & 31; A_row = D_rad.row; A_speed = D_rad.speed;
  for (int ch = 0; ch < 9; ch++) { D_rad.ch_pslide[ch] = 0; D_rad.ch_vslide[ch] = 0; D_rad.ch_pspd[ch] = 0; }

  int next_row = -1;
  uint16_t poff = (pat < 32) ? D_rad.pat_off[pat] : 0;
  if (poff && poff < A_len) {
    uint32_t p = poff;
    while (p < A_len) {
      uint8_t rb = A_buf[p++];
      int rnum = rb & 0x7Fu;
      int last_r = (rb & 0x80u) != 0;
      if (rnum == D_rad.row) {
        while (p < A_len) {
          uint8_t cb = A_buf[p++];
          int ch = cb & 0x7Fu;
          int last_c = (cb & 0x80u) != 0;
          if (p + 2 > A_len) break;
          uint8_t b1 = A_buf[p++], b2 = A_buf[p++];
          uint8_t fx = b2 & 0x0Fu, par = 0;
          if (fx && p < A_len) par = A_buf[p++];
          if (ch < 9) {
            uint8_t note = b1 & 0x0Fu;
            uint8_t oct  = (b1 >> 4) & 7u;
            uint8_t ins  = (uint8_t)(((b1 >> 3) & 0x10u) | (b2 >> 4));
            if (ins) rad_load_ins(ch, ins);
            if (note == 15u) {
              rad_set_freq(ch, D_rad.ch_freq[ch], D_rad.ch_oct[ch], 0);
            } else if (note >= 1u && note <= 12u) {
              uint16_t fn = fnum_hsc[note - 1u];
              if ((fx == 0x03u || fx == 0x05u) && D_rad.ch_freq[ch]) {
                D_rad.ch_ptgt_lin[ch] = (int16_t)rad_pitch_to_lin(oct, fn);
                D_rad.ch_ptgt_set[ch] = 1;
              } else {
                D_rad.ch_ptgt_set[ch] = 0;
                rad_set_freq(ch, fn, oct, 0);
                rad_set_freq(ch, fn, oct, 1);
              }
            }
            if (fx == 0x01u) D_rad.ch_pslide[ch] = (int8_t)par;
            else if (fx == 0x02u) D_rad.ch_pslide[ch] = (int8_t)(-(int)par);
            else if (fx == 0x03u) {
              if (par) D_rad.ch_pspd_mem[ch] = par;
              D_rad.ch_pspd[ch] = D_rad.ch_pspd_mem[ch] ? D_rad.ch_pspd_mem[ch] : 1u;
            } else if (fx == 0x05u) {
              D_rad.ch_pspd[ch] = D_rad.ch_pspd_mem[ch] ? D_rad.ch_pspd_mem[ch] : 1u;
              D_rad.ch_vslide[ch] = (par < 50u) ? (int8_t)(-(int)par) : (int8_t)(par - 50u);
            } else if (fx == 0x0Au) D_rad.ch_vslide[ch] = (par < 50u) ? (int8_t)(-(int)par) : (int8_t)(par - 50u);
            else if (fx == 0x0Cu) rad_set_vol(ch, par);
            else if (fx == 0x0Du) next_row = par;
            else if (fx == 0x0Fu && par) { D_rad.speed = par; D_rad.cnt = par; }
          }
          if (last_c) break;
        }
        break;
      } else {
        // Skip row
        while (p < A_len) {
          uint8_t cb = A_buf[p++];
          if (p + 2 > A_len) break;
          uint8_t fx = A_buf[p + 1] & 0x0Fu;
          p += fx ? 3u : 2u;
          if (cb & 0x80u) break;
        }
      }
      if (last_r || rnum > D_rad.row) break;
    }
  }

  if (next_row >= 0) {
    D_rad.row = next_row < 64 ? next_row : 0;
    D_rad.ord++;
  } else if (++D_rad.row >= 64) {
    D_rad.row = 0;
    D_rad.ord++;
  }
  if (D_rad.ord >= D_rad.ord_len) { A_active = 0; A_ended = 1; }
}

// ============================================================================
// 7. AMD (AMUSIC AdLib Tracker - unpacked & packed)
// ============================================================================
static struct {
  uint8_t  inst[26][11];
  uint8_t  order[128];
  uint8_t  song_len;
  uint8_t  packed;
  uint16_t track_off[64][9];
  uint32_t pat_base;
  int      ord, row, speed, cnt;
  uint8_t  ch_ins[9];
  uint16_t ch_freq[9];
  uint8_t  ch_oct[9];
} D_amd;

static void amd_load_ins(int ch, uint8_t ins) {
  if (ins >= 26) ins = 0;
  D_amd.ch_ins[ch] = ins;
  A_ch_ins[ch] = (uint8_t)(ins + 1);
  // AMD instrument layout: mod(20,40,60,80,E0), car(20,40,60,80,E0), C0
  const uint8_t *s = D_amd.inst[ins];
  uint8_t m = op_mod[ch], c = op_car[ch];
  opl_w(0x20u + m, s[0]); opl_w(0x40u + m, s[1]); opl_w(0x60u + m, s[2]); opl_w(0x80u + m, s[3]); opl_w(0xE0u + m, s[4]);
  opl_w(0x20u + c, s[5]); opl_w(0x40u + c, s[6]); opl_w(0x60u + c, s[7]); opl_w(0x80u + c, s[8]); opl_w(0xE0u + c, s[9]);
  opl_w(0xC0u + (uint8_t)ch, s[10]);
}

static int amd_init(void) {
  if (A_len < 1072) return -1;
  if (memcmp(A_buf + 0x426, "<o\xEFQU\xEE" "RoR", 9) != 0 &&
      memcmp(A_buf + 0x426, "MaDoKaN96", 9) != 0) return -1;
  memset(&D_amd, 0, sizeof(D_amd));
  copy_ascii(A_title, (int)sizeof(A_title), A_buf, 24);
  for (int i = 0; i < 26; i++) memcpy(D_amd.inst[i], A_buf + 48 + i * 34 + 23, 11);
  D_amd.song_len = A_buf[932];
  if (!D_amd.song_len || D_amd.song_len > 128) return -1;
  memcpy(D_amd.order, A_buf + 934, 128);
  D_amd.packed = (A_buf[1071] == 0x11u);
  D_amd.pat_base = 1072;
  if (D_amd.packed) {
    uint32_t p = 1072;
    uint8_t max_pat = A_buf[933];
    if (max_pat >= 64) max_pat = 63;
    for (int pat = 0; pat <= max_pat && p + 18 <= A_len; pat++) {
      for (int ch = 0; ch < 9; ch++) { D_amd.track_off[pat][ch] = le16(A_buf + p); p += 2; }
    }
    if (p + 2 > A_len) return -1;
    p += 2; // uint16_t num_tracks immediately precedes packed track stream
    D_amd.pat_base = p;
  }
  D_amd.speed = 6; D_amd.cnt = 1;
  A_tick_num = ADLIB_SR; A_tick_den = 50u; A_tick_rem = 0;
  A_song_len = D_amd.song_len; A_speed = 6; A_bpm = 125; A_nch = 9;
  return 0;
}

static void amd_apply_cell(int ch, uint8_t b0, uint8_t b1, uint8_t b2, int *pat_break) {
  // AMD cell: b0 = param, b1 = (ins_lo<<4)|fx, b2 = (note<<4)|(oct<<1)|ins_hi
  uint8_t param = b0;
  uint8_t fx    = b1 & 0x0Fu;
  uint8_t ins   = (uint8_t)(((b1 >> 4) & 0x0Fu) | ((b2 & 1u) << 4));
  uint8_t oct   = (b2 >> 1) & 7u;
  uint8_t note  = (b2 >> 4) & 0x0Fu;
  if (ins) amd_load_ins(ch, (uint8_t)(ins - 1));
  if (note >= 1 && note <= 12) {
    uint16_t fn = fnum_hsc[note - 1];
    D_amd.ch_freq[ch] = fn; D_amd.ch_oct[ch] = oct;
    opl_w(0xB0u + (uint8_t)ch, (uint8_t)((oct << 2) | (fn >> 8)));
    opl_w(0xA0u + (uint8_t)ch, (uint8_t)(fn & 0xFF));
    opl_w(0xB0u + (uint8_t)ch, (uint8_t)(0x20u | (oct << 2) | (fn >> 8)));
  }
  if (fx == 0x05u) *pat_break = param;
  else if (fx == 0x09u && param) { D_amd.speed = param; D_amd.cnt = param; }
  else if (fx == 0x04u) {
    uint8_t v = (param > 63) ? 0 : (uint8_t)(63 - param);
    const uint8_t *s = D_amd.inst[D_amd.ch_ins[ch]];
    opl_w(0x40u + op_car[ch], (uint8_t)((s[6] & 0xC0u) | v));
  }
}

static void amd_step(void) {
  A_wait_s48 = add_ticks_s48(1);
  if (--D_amd.cnt > 0) return;
  D_amd.cnt = D_amd.speed;
  if (D_amd.ord >= D_amd.song_len) { A_active = 0; A_ended = 1; return; }
  uint8_t pat = D_amd.order[D_amd.ord];
  if (pat >= 0x80u) { A_active = 0; A_ended = 1; return; }
  A_order = D_amd.ord; A_pattern = pat; A_row = D_amd.row; A_speed = D_amd.speed;
  int pat_break = -1;

  if (!D_amd.packed) {
    uint32_t poff = D_amd.pat_base + (uint32_t)pat * 64u * 9u * 3u + (uint32_t)D_amd.row * 27u;
    if (poff + 27u > A_len) { A_active = 0; A_ended = 1; return; }
    for (int ch = 0; ch < 9; ch++)
      amd_apply_cell(ch, A_buf[poff + ch * 3], A_buf[poff + ch * 3 + 1], A_buf[poff + ch * 3 + 2], &pat_break);
  } else {
    for (int ch = 0; ch < 9; ch++) {
      uint16_t tr = (pat < 64) ? D_amd.track_off[pat][ch] : 0;
      uint32_t p = D_amd.pat_base;
      int found = 0;
      while (p + 2 <= A_len) {
        uint16_t tid = le16(A_buf + p); p += 2;
        if (tid == tr) { found = 1; break; }
        int r = 0;
        while (r < 64 && p < A_len) {
          uint8_t b = A_buf[p++];
          if (b & 0x80u) r += (b & 0x7Fu);
          else { p += 2; r++; }
        }
      }
      if (!found) continue;
      int r = 0;
      while (r <= D_amd.row && p < A_len) {
        uint8_t b0 = A_buf[p++];
        if (b0 & 0x80u) { r += (b0 & 0x7Fu); continue; }
        if (p + 2 > A_len) break;
        uint8_t b1 = A_buf[p++], b2 = A_buf[p++];
        if (r == D_amd.row) amd_apply_cell(ch, b0, b1, b2, &pat_break);
        r++;
      }
    }
  }
  if (pat_break >= 0) { D_amd.row = pat_break < 64 ? pat_break : 0; D_amd.ord++; }
  else if (++D_amd.row >= 64) { D_amd.row = 0; D_amd.ord++; }
  if (D_amd.ord >= D_amd.song_len) { A_active = 0; A_ended = 1; }
}

// ============================================================================
// 8. SA2 / SAT (Surprise! AdLib Tracker v1..v9 - "SAdT")
// ============================================================================
static const uint16_t sa2_notetab[12] = {
  340, 363, 385, 408, 432, 458, 485, 514, 544, 577, 611, 647
};
static const uint8_t sa2_vibtab[32] = {
  1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,
  16,15,14,13,12,11,10,9,8,7,6,5,4,3,2,1
};

static struct {
  uint8_t  ver;
  uint8_t  pat_mode;      // 0=old 5B/cell [pat][row][ch], 1=v7 3B/cell [pat][row][ch], 2=v8/9 trackord
  uint8_t  notedis;
  uint8_t  has_arplist;
  uint16_t active_mask;
  uint8_t  inst[31][15];  // 0..10 OPL regs, 11=arpstart, 12=arpspeed, 13=arppos, 14=arpspdcnt
  uint8_t  arplist[256];
  uint8_t  arpcmd[256];
  uint8_t  order[128];
  uint8_t  song_len, restart, npats;
  uint16_t track_map[64][9];
  uint32_t trk_base;
  int      ord, row, speed, cnt, loops;
  uint8_t  ch_ins[9];
  uint8_t  ch_note[9];
  uint16_t ch_freq[9], ch_nfreq[9];
  uint8_t  ch_oct[9], ch_noct[9], ch_key[9];
  uint8_t  ch_vol1[9], ch_vol2[9];
  uint8_t  ch_fx[9], ch_i1[9], ch_i2[9];
  uint8_t  ch_porta[9], ch_vib1[9], ch_vib2[9], ch_vibpos[9], ch_trig[9];
  uint8_t  ch_arppos[9], ch_arpspdcnt[9];
} D_sa2;

static void sa2_set_vol(int ch) {
  const uint8_t *s = D_sa2.inst[D_sa2.ch_ins[ch] % 31];
  opl_w(0x40u + op_mod[ch], (uint8_t)((63u - D_sa2.ch_vol2[ch]) | (s[9] & 0xC0u)));
  opl_w(0x40u + op_car[ch], (uint8_t)((63u - D_sa2.ch_vol1[ch]) | (s[10] & 0xC0u)));
}

static void sa2_set_freq(int ch) {
  opl_w(0xA0u + (uint8_t)ch, (uint8_t)(D_sa2.ch_freq[ch] & 0xFFu));
  opl_w(0xB0u + (uint8_t)ch, (uint8_t)((D_sa2.ch_key[ch] ? 0x20u : 0u) |
        ((D_sa2.ch_oct[ch] & 7u) << 2) | ((D_sa2.ch_freq[ch] >> 8) & 3u)));
}

static void sa2_set_note(int ch, int note) {
  if (note <= 0) return;
  if (note > 96) note = 96;
  D_sa2.ch_freq[ch] = sa2_notetab[(note - 1) % 12];
  D_sa2.ch_oct[ch]  = (uint8_t)((note - 1) / 12);
}

static void sa2_slide_up(int ch, int val) {
  int f = (int)D_sa2.ch_freq[ch] + val;
  if (f >= 686 && D_sa2.ch_oct[ch] < 7) { f -= 343; D_sa2.ch_oct[ch]++; }
  if (f > 1023) f = 1023;
  D_sa2.ch_freq[ch] = (uint16_t)f;
}

static void sa2_slide_dn(int ch, int val) {
  int f = (int)D_sa2.ch_freq[ch] - val;
  if (f <= 342 && D_sa2.ch_oct[ch] > 0) { f += 343; D_sa2.ch_oct[ch]--; }
  if (f < 0) f = 0;
  D_sa2.ch_freq[ch] = (uint16_t)f;
}

static void sa2_tone_porta(int ch, int spd) {
  int cur = (int)D_sa2.ch_oct[ch] * 343 + (int)D_sa2.ch_freq[ch];
  int tgt = (int)D_sa2.ch_noct[ch] * 343 + (int)D_sa2.ch_nfreq[ch];
  if (cur < tgt) {
    sa2_slide_up(ch, spd);
    if ((int)D_sa2.ch_oct[ch] * 343 + (int)D_sa2.ch_freq[ch] > tgt) {
      D_sa2.ch_freq[ch] = D_sa2.ch_nfreq[ch]; D_sa2.ch_oct[ch] = D_sa2.ch_noct[ch];
    }
  } else if (cur > tgt) {
    sa2_slide_dn(ch, spd);
    if ((int)D_sa2.ch_oct[ch] * 343 + (int)D_sa2.ch_freq[ch] < tgt) {
      D_sa2.ch_freq[ch] = D_sa2.ch_nfreq[ch]; D_sa2.ch_oct[ch] = D_sa2.ch_noct[ch];
    }
  }
  sa2_set_freq(ch);
}

static void sa2_vibrato(int ch) {
  uint8_t spd = D_sa2.ch_vib1[ch], dep = D_sa2.ch_vib2[ch];
  if (!spd || !dep) return;
  int d = (int)sa2_vibtab[D_sa2.ch_vibpos[ch] & 31u] * (int)dep / 16;
  if (D_sa2.ch_vibpos[ch] & 32u) sa2_slide_dn(ch, d);
  else sa2_slide_up(ch, d);
  sa2_set_freq(ch);
  D_sa2.ch_vibpos[ch] = (uint8_t)((D_sa2.ch_vibpos[ch] + spd) & 63u);
}

static void sa2_play_note(int ch) {
  const uint8_t *s = D_sa2.inst[D_sa2.ch_ins[ch] % 31];
  uint8_t m = op_mod[ch], c = op_car[ch];
  opl_w(0xB0u + (uint8_t)ch, 0);
  opl_w(0xC0u + (uint8_t)ch, s[0]);
  opl_w(0x20u + m, s[1]); opl_w(0x20u + c, s[2]);
  opl_w(0x60u + m, s[3]); opl_w(0x60u + c, s[4]);
  opl_w(0x80u + m, s[5]); opl_w(0x80u + c, s[6]);
  opl_w(0xE0u + m, s[7]); opl_w(0xE0u + c, s[8]);
  sa2_set_vol(ch);
  D_sa2.ch_key[ch] = 1;
  sa2_set_freq(ch);
}

static int sa2_read_cell(uint8_t pat, int row, int ch, uint8_t *note, uint8_t *ins, uint8_t *fx, uint8_t *p1, uint8_t *p2) {
  static const uint8_t convfx[16] = { 0,1,2,3,4,5,6,255,8,255,10,11,12,13,255,15 };
  if (D_sa2.pat_mode == 0) {
    uint32_t off = D_sa2.trk_base + ((uint32_t)pat * 64u * 9u + (uint32_t)row * 9u + (uint32_t)ch) * 5u;
    if (off + 5u > A_len) return 0;
    uint8_t b0 = A_buf[off];
    *note = b0 ? (uint8_t)(b0 + D_sa2.notedis) : 0u;
    *ins  = A_buf[off + 1];
    *fx   = convfx[A_buf[off + 2] & 0x0Fu];
    *p1   = A_buf[off + 3];
    *p2   = A_buf[off + 4];
    return 1;
  } else if (D_sa2.pat_mode == 1) {
    uint32_t off = D_sa2.trk_base + ((uint32_t)pat * 64u * 9u + (uint32_t)row * 9u + (uint32_t)ch) * 3u;
    if (off + 3u > A_len) return 0;
    uint8_t b0 = A_buf[off], b1 = A_buf[off + 1], b2 = A_buf[off + 2];
    *note = b0 >> 1;
    *ins  = (uint8_t)(((b0 & 1u) << 4) | (b1 >> 4));
    *fx   = convfx[b1 & 0x0Fu];
    *p1   = b2 >> 4;
    *p2   = b2 & 0x0Fu;
    return 1;
  } else {
    uint16_t tr = D_sa2.track_map[pat & 63][ch];
    if (tr == 0) return 0;
    uint32_t off = D_sa2.trk_base + (uint32_t)(tr - 1u) * 64u * 3u + (uint32_t)row * 3u;
    if (off + 3u > A_len) return 0;
    uint8_t b0 = A_buf[off], b1 = A_buf[off + 1], b2 = A_buf[off + 2];
    *note = b0 >> 1;
    *ins  = (uint8_t)(((b0 & 1u) << 4) | (b1 >> 4));
    *fx   = convfx[b1 & 0x0Fu];
    *p1   = b2 >> 4;
    *p2   = b2 & 0x0Fu;
    return 1;
  }
}

static int sa2_init(void) {
  if (A_len < 1024 || memcmp(A_buf, "SAdT", 4) != 0) return -1;
  uint8_t ver = A_buf[4];
  if (ver < 1 || ver > 9) return -1;
  memset(&D_sa2, 0, sizeof(D_sa2));
  D_sa2.ver = ver;
  D_sa2.active_mask = 0xFFFFu;

  enum {
    F_ARPLIST = 1 << 7, F_V7PAT = 1 << 6, F_ACTCH = 1 << 5, F_TRKORD = 1 << 4,
    F_ARP = 1 << 3, F_OLDBPM = 1 << 2, F_OLDPAT = 1 << 1, F_UNK127 = 1 << 0
  };
  static const uint8_t stype[10] = {
    0,
    F_UNK127 | F_OLDPAT | F_OLDBPM,                        // v1
    F_OLDPAT | F_OLDBPM,                                   // v2
    F_OLDPAT | F_OLDBPM,                                   // v3
    F_ARP | F_OLDPAT | F_OLDBPM,                           // v4
    F_ARP | F_ARPLIST | F_OLDPAT | F_OLDBPM,               // v5
    F_ARP | F_ARPLIST | F_OLDPAT | F_OLDBPM,               // v6
    F_ARP | F_ARPLIST | F_V7PAT,                           // v7
    F_ARP | F_ARPLIST | F_TRKORD,                          // v8
    F_ARP | F_ARPLIST | F_TRKORD | F_ACTCH                 // v9
  };
  static const uint8_t ndis[10] = { 0, 24, 24, 12, 12, 12, 0, 0, 0, 0 };
  uint8_t fl = stype[ver];
  D_sa2.notedis = ndis[ver];
  D_sa2.pat_mode = (fl & F_OLDPAT) ? 0u : ((fl & F_V7PAT) ? 1u : 2u);
  D_sa2.has_arplist = (fl & F_ARPLIST) ? 1u : 0u;

  uint32_t p = 5;
  int isz = (fl & F_ARP) ? 15 : 11;
  if (p + 31u * (uint32_t)isz + 29u * 17u + 3u + 128u > A_len) return -1;
  for (int i = 0; i < 31; i++) {
    memcpy(D_sa2.inst[i], A_buf + p, (size_t)isz);
    p += (uint32_t)isz;
  }

  // Parse quoted song title from 29x17 instrument names (AdPlug Csa2Loader::gettitle)
  uint32_t iname_off = p;
  int found_q = 0, out = 0;
  for (int i = 0; i < 29 && out < (int)sizeof(A_title) - 1; i++) {
    for (int j = 1; j < 17 && out < (int)sizeof(A_title) - 1; j++) {
      uint8_t c = A_buf[iname_off + (uint32_t)i * 17u + (uint32_t)j];
      if (!c) c = ' ';
      if (c == '"') {
        if (!found_q) { found_q = 1; continue; }
        else { found_q = 2; break; }
      }
      if (found_q == 1 && c >= 0x20 && c < 0x7F) A_title[out++] = (char)c;
    }
    if (found_q == 2) break;
    if (found_q == 1 && out > 0 && A_title[out - 1] != ' ' && out < (int)sizeof(A_title) - 1)
      A_title[out++] = ' ';
  }
  while (out > 0 && A_title[out - 1] == ' ') out--;
  A_title[out] = 0;
  if (!A_title[0] && A_buf[iname_off] > 0 && A_buf[iname_off] <= 16)
    copy_ascii(A_title, (int)sizeof(A_title), A_buf + iname_off + 1, A_buf[iname_off]);

  p += 29u * 17u + 3u;
  memcpy(D_sa2.order, A_buf + p, 128); p += 128;
  if (fl & F_UNK127) p += 127;
  if (p + 6u > A_len) return -1;
  uint16_t nop  = le16(A_buf + p); p += 2;
  uint8_t  slen = A_buf[p++];
  uint8_t  rpos = A_buf[p++];
  uint16_t bpm  = le16(A_buf + p); p += 2;
  if (fl & F_OLDBPM) bpm = (uint16_t)((uint32_t)bpm * 125u / 50u);
  if (bpm < 32 || bpm > 255) bpm = 125;
  if (nop < 1 || nop > 64 || slen < 1 || slen > 128) return -1;

  if (fl & F_ARPLIST) {
    if (p + 512u > A_len) return -1;
    memcpy(D_sa2.arplist, A_buf + p, 256); p += 256;
    memcpy(D_sa2.arpcmd, A_buf + p, 256);  p += 256;
  }
  if (fl & F_TRKORD) {
    if (p + 64u * 9u > A_len) return -1;
    for (int pat = 0; pat < 64; pat++)
      for (int ch = 0; ch < 9; ch++) D_sa2.track_map[pat][ch] = A_buf[p++];
  }
  if (fl & F_ACTCH) {
    if (p + 2u > A_len) return -1;
    D_sa2.active_mask = le16(A_buf + p); p += 2;
  }
  D_sa2.trk_base = p;
  D_sa2.npats = (uint8_t)nop;
  D_sa2.song_len = slen;
  D_sa2.restart = (rpos < slen) ? rpos : 0;
  D_sa2.speed = 6; D_sa2.cnt = 0;
  A_tick_num = ADLIB_SR * 5u; A_tick_den = (uint32_t)bpm * 2u; A_tick_rem = 0;
  A_song_len = slen; A_speed = 6; A_bpm = bpm; A_nch = 9;
  return 0;
}

static void sa2_step(void) {
  A_wait_s48 = add_ticks_s48(1);
  if (!D_sa2.speed) { A_active = 0; A_ended = 1; return; }

  // Per-tick effects & special arpeggio
  for (int ch = 0; ch < 9; ch++) {
    const uint8_t *ins = D_sa2.inst[D_sa2.ch_ins[ch] % 31];
    if (D_sa2.has_arplist && ins[11]) {
      if (D_sa2.ch_arpspdcnt[ch]) D_sa2.ch_arpspdcnt[ch]--;
      else if (D_sa2.arpcmd[D_sa2.ch_arppos[ch]] != 255u) {
        uint8_t cmd = D_sa2.arpcmd[D_sa2.ch_arppos[ch]];
        uint8_t val = D_sa2.arplist[D_sa2.ch_arppos[ch]];
        if (cmd == 252u) {
          D_sa2.ch_vol1[ch] = D_sa2.ch_vol2[ch] = (val > 63u) ? 63u : val;
          sa2_set_vol(ch);
        } else if (cmd == 253u) {
          D_sa2.ch_key[ch] = 0; sa2_set_freq(ch);
        } else if (cmd == 254u) {
          D_sa2.ch_arppos[ch] = val;
        } else if (cmd) {
          if (cmd / 10u) opl_w(0xE0u + op_car[ch], (uint8_t)(cmd / 10u - 1u));
          if (cmd % 10u) opl_w(0xE0u + op_mod[ch], (uint8_t)((cmd % 10u) - 1u));
        }
        if (cmd != 252u) {
          val = D_sa2.arplist[D_sa2.ch_arppos[ch]];
          if (val <= 96u) sa2_set_note(ch, (int)D_sa2.ch_note[ch] + (int)val);
          else if (val >= 100u) sa2_set_note(ch, (int)val - 100);
        } else sa2_set_note(ch, D_sa2.ch_note[ch]);
        sa2_set_freq(ch);
        if (D_sa2.arpcmd[D_sa2.ch_arppos[ch]] != 255u) D_sa2.ch_arppos[ch]++;
        D_sa2.ch_arpspdcnt[ch] = ins[12] ? (uint8_t)(ins[12] - 1u) : 0u;
      }
    }

    uint8_t i1 = D_sa2.ch_i1[ch], i2 = D_sa2.ch_i2[ch];
    uint8_t info = (uint8_t)((i1 << 4) | i2);
    switch (D_sa2.ch_fx[ch]) {
      case 0: if (info) {
        D_sa2.ch_trig[ch] = (uint8_t)((D_sa2.ch_trig[ch] + 1u) % 3u);
        int semi = (D_sa2.ch_trig[ch] == 1) ? i1 : (D_sa2.ch_trig[ch] == 2 ? i2 : 0);
        sa2_set_note(ch, (int)D_sa2.ch_note[ch] + semi);
        sa2_set_freq(ch);
      } break;
      case 1: sa2_slide_up(ch, info); sa2_set_freq(ch); break;
      case 2: sa2_slide_dn(ch, info); sa2_set_freq(ch); break;
      case 3: sa2_tone_porta(ch, D_sa2.ch_porta[ch]); break;
      case 4: sa2_vibrato(ch); break;
      case 5: case 6:
        if (D_sa2.ch_fx[ch] == 5) sa2_tone_porta(ch, D_sa2.ch_porta[ch]);
        else sa2_vibrato(ch);
        /* fall through */
      case 10:
        if ((D_sa2.cnt & 3) == 0) {
          if (i1) {
            int v1 = (int)D_sa2.ch_vol1[ch] + i1; D_sa2.ch_vol1[ch] = (uint8_t)(v1 > 63 ? 63 : v1);
            int v2 = (int)D_sa2.ch_vol2[ch] + i1; D_sa2.ch_vol2[ch] = (uint8_t)(v2 > 63 ? 63 : v2);
          } else {
            int v1 = (int)D_sa2.ch_vol1[ch] - i2; D_sa2.ch_vol1[ch] = (uint8_t)(v1 < 0 ? 0 : v1);
            int v2 = (int)D_sa2.ch_vol2[ch] - i2; D_sa2.ch_vol2[ch] = (uint8_t)(v2 < 0 ? 0 : v2);
          }
          sa2_set_vol(ch);
        }
        break;
    }
  }

  if (D_sa2.cnt > 0) { D_sa2.cnt--; return; }

  if (D_sa2.ord >= D_sa2.song_len) { A_active = 0; A_ended = 1; return; }
  uint8_t pat = D_sa2.order[D_sa2.ord];
  if (pat >= 0x80u || pat >= D_sa2.npats) { A_active = 0; A_ended = 1; return; }
  A_order = D_sa2.ord; A_pattern = pat; A_row = D_sa2.row; A_speed = D_sa2.speed;

  int pbreak = 0, next_ord = -1, next_row = -1;
  for (int ch = 0; ch < 9; ch++) {
    if (!((D_sa2.active_mask >> (15 - ch)) & 1u)) continue;
    uint8_t note = 0, ins = 0, fx = 0, p1 = 0, p2 = 0;
    if (!sa2_read_cell(pat, D_sa2.row, ch, &note, &ins, &fx, &p1, &p2)) continue;
    if (ins >= 1 && ins <= 31) {
      D_sa2.ch_ins[ch] = (uint8_t)(ins - 1);
      A_ch_ins[ch] = ins;
      D_sa2.ch_vol1[ch] = (uint8_t)(63u - (D_sa2.inst[ins - 1][10] & 63u));
      D_sa2.ch_vol2[ch] = (uint8_t)(63u - (D_sa2.inst[ins - 1][9] & 63u));
      sa2_set_vol(ch);
    }
    int donote = 0;
    if (note && fx != 3) {
      D_sa2.ch_note[ch] = note;
      sa2_set_note(ch, note);
      D_sa2.ch_nfreq[ch] = D_sa2.ch_freq[ch];
      D_sa2.ch_noct[ch]  = D_sa2.ch_oct[ch];
      D_sa2.ch_arppos[ch] = D_sa2.inst[D_sa2.ch_ins[ch] % 31][11];
      D_sa2.ch_arpspdcnt[ch] = 0;
      if (note != 127u) donote = 1;
    }
    D_sa2.ch_fx[ch] = fx; D_sa2.ch_i1[ch] = p1; D_sa2.ch_i2[ch] = p2;
    if (donote) sa2_play_note(ch);

    uint8_t info = (uint8_t)((p1 << 4) | p2);
    switch (fx) {
      case 3:
        if (note && note <= 96u) {
          D_sa2.ch_nfreq[ch] = sa2_notetab[(note - 1) % 12];
          D_sa2.ch_noct[ch]  = (uint8_t)((note - 1) / 12);
        }
        if (info) D_sa2.ch_porta[ch] = info;
        break;
      case 4:
        if (info) { D_sa2.ch_vib1[ch] = p1; D_sa2.ch_vib2[ch] = p2; }
        break;
      case 8:
        D_sa2.ch_key[ch] = 0; sa2_set_freq(ch);
        break;
      case 11:
        pbreak = 1; next_ord = info; next_row = 0;
        break;
      case 12:
        D_sa2.ch_vol1[ch] = D_sa2.ch_vol2[ch] = (info > 63u) ? 63u : info;
        sa2_set_vol(ch);
        break;
      case 13:
        if (!pbreak) { pbreak = 1; next_ord = D_sa2.ord + 1; next_row = (info < 64u) ? info : 0; }
        break;
      case 15:
        if (info == 0) { A_active = 0; A_ended = 1; return; }
        else if (info <= 0x1Fu) D_sa2.speed = info;
        else if (info >= 0x32u) { A_bpm = info; A_tick_num = ADLIB_SR * 5u; A_tick_den = (uint32_t)info * 2u; }
        break;
    }
  }
  D_sa2.cnt = D_sa2.speed > 0 ? (D_sa2.speed - 1) : 0;
  if (pbreak) {
    if (next_ord <= D_sa2.ord && next_row == 0) { A_active = 0; A_ended = 1; return; }
    D_sa2.ord = next_ord; D_sa2.row = next_row;
  } else if (++D_sa2.row >= 64) {
    D_sa2.row = 0; D_sa2.ord++;
  }
  if (D_sa2.ord >= D_sa2.song_len) { A_active = 0; A_ended = 1; }
}

// ============================================================================
// 9. LDS (Loudness Sound System - Tyrian)
// ============================================================================
static struct {
  uint8_t  mode, tempo, patt_len, reg_bd;
  uint16_t speed, num_patch, num_pos;
  uint32_t patch_off, pos_off, pat_off;
  uint8_t  ch_delay[9];
  int      pos_idx, pat_row, tempo_cnt, loops;
  uint16_t ch_pat[9], ch_pos[9];
  uint8_t  ch_wait[9], ch_ins[9], ch_vol_c[9], ch_vol_m[9];
  uint16_t ch_pack[9];
  int16_t  ch_glide[9];
  uint16_t ch_freq[9];
  uint8_t  ch_oct[9];
} D_lds;

static void lds_load_patch(int ch, uint16_t ins) {
  if (ins >= D_lds.num_patch) ins = 0;
  uint32_t off = D_lds.patch_off + (uint32_t)ins * 46u;
  if (off + 16u > A_len) return;
  const uint8_t *p = A_buf + off;
  uint8_t m = op_mod[ch], c = op_car[ch];
  opl_w(0x20u + m, p[0]); opl_w(0x20u + c, p[1]);
  opl_w(0x40u + m, p[2]); opl_w(0x40u + c, p[3]);
  opl_w(0x60u + m, p[4]); opl_w(0x60u + c, p[5]);
  opl_w(0x80u + m, p[6]); opl_w(0x80u + c, p[7]);
  opl_w(0xE0u + m, p[8]); opl_w(0xE0u + c, p[9]);
  opl_w(0xC0u + (uint8_t)ch, p[10]);
  D_lds.ch_ins[ch] = (uint8_t)ins;
  D_lds.ch_vol_m[ch] = p[2];
  D_lds.ch_vol_c[ch] = p[3];
  A_ch_ins[ch] = (uint8_t)((ins & 127u) + 1);
}

static int lds_init(void) {
  if (A_len < 32) return -1;
  memset(&D_lds, 0, sizeof(D_lds));
  D_lds.mode     = A_buf[0];
  D_lds.speed    = le16(A_buf + 1);
  D_lds.tempo    = A_buf[3] ? A_buf[3] : 3;
  D_lds.patt_len = A_buf[4] ? A_buf[4] : 64;
  memcpy(D_lds.ch_delay, A_buf + 5, 9);
  D_lds.reg_bd   = A_buf[14];
  D_lds.num_patch = le16(A_buf + 15);
  uint32_t p = 17;
  D_lds.patch_off = p;
  p += (uint32_t)D_lds.num_patch * 46u;
  if (p + 2u > A_len) return -1;
  D_lds.num_pos = le16(A_buf + p); p += 2;
  D_lds.pos_off = p;
  p += (uint32_t)D_lds.num_pos * 18u;
  if (p + 2u > A_len) return -1;
  p += 2; // num_pats
  D_lds.pat_off = p;
  if (D_lds.num_pos == 0 || D_lds.num_patch == 0) return -1;
  opl_w(0xBD, D_lds.reg_bd);
  A_tick_num = ADLIB_SR; A_tick_den = 70u; A_tick_rem = 0; // 70 Hz Tyrian timer
  A_song_len = D_lds.num_pos; A_speed = D_lds.tempo; A_bpm = 140; A_nch = 9;
  D_lds.tempo_cnt = 1;
  return 0;
}

static void lds_step(void) {
  A_wait_s48 = add_ticks_s48(1);
  if (--D_lds.tempo_cnt > 0) return;
  D_lds.tempo_cnt = D_lds.tempo;
  if (D_lds.pos_idx >= D_lds.num_pos) { A_active = 0; A_ended = 1; return; }

  if (D_lds.pat_row == 0) {
    uint32_t po = D_lds.pos_off + (uint32_t)D_lds.pos_idx * 18u;
    if (po + 18u > A_len) { A_active = 0; A_ended = 1; return; }
    for (int ch = 0; ch < 9; ch++) {
      D_lds.ch_pat[ch] = le16(A_buf + po + ch * 2);
      D_lds.ch_pos[ch] = 0;
      D_lds.ch_wait[ch] = 0;
    }
  }
  A_order = D_lds.pos_idx; A_pattern = D_lds.pos_idx; A_row = D_lds.pat_row; A_speed = D_lds.tempo;

  int jump = -1;
  for (int ch = 0; ch < 9; ch++) {
    if (D_lds.ch_wait[ch] > 0) { D_lds.ch_wait[ch]--; continue; }
    uint32_t off = D_lds.pat_off + ((uint32_t)D_lds.ch_pat[ch] + (uint32_t)D_lds.ch_pos[ch]) * 2u;
    if (off + 2u > A_len) continue;
    uint8_t comlo = A_buf[off], comhi = A_buf[off + 1];
    D_lds.ch_pos[ch]++;
    if (comhi == 0x80u) { // wait / sound off
      opl_w(0xB0u + (uint8_t)ch, (uint8_t)(D_lds.ch_oct[ch] << 2));
    } else if (comhi == 0x00u && comlo == 0x00u) {
      // NOP
    } else if (comhi < 0x80u) {
      // Note event: comhi = pitch/note, comlo = wait
      if (comhi > 0) {
        int n = (int)comhi - 1;
        uint16_t fn = fnum_lds[n % 12];
        uint8_t oct = (uint8_t)(n / 12); if (oct > 7) oct = 7;
        D_lds.ch_freq[ch] = fn; D_lds.ch_oct[ch] = oct;
        opl_w(0xB0u + (uint8_t)ch, (uint8_t)((oct << 2) | (fn >> 8)));
        opl_w(0xA0u + (uint8_t)ch, (uint8_t)(fn & 0xFF));
        opl_w(0xB0u + (uint8_t)ch, (uint8_t)(0x20u | (oct << 2) | (fn >> 8)));
      }
      if (comlo) D_lds.ch_wait[ch] = comlo;
    } else {
      // Command: 0xFF = instrument, 0xFE = tempo, 0xFA = jump, 0xF6 = carrier vol, 0xF5 = mod vol
      if (comhi == 0xFFu) lds_load_patch(ch, comlo);
      else if (comhi == 0xFEu && comlo) { D_lds.tempo = comlo; D_lds.tempo_cnt = comlo; }
      else if (comhi == 0xFAu) jump = comlo;
      else if (comhi == 0xF6u) opl_w(0x40u + op_car[ch], (uint8_t)((D_lds.ch_vol_c[ch] & 0xC0u) | (comlo & 0x3Fu)));
      else if (comhi == 0xF5u) opl_w(0x40u + op_mod[ch], (uint8_t)((D_lds.ch_vol_m[ch] & 0xC0u) | (comlo & 0x3Fu)));
    }
  }

  if (jump >= 0) {
    if (jump <= D_lds.pos_idx && D_lds.loops >= 1) { A_active = 0; A_ended = 1; return; }
    if (jump <= D_lds.pos_idx) D_lds.loops++;
    D_lds.pos_idx = jump;
    D_lds.pat_row = 0;
  } else if (++D_lds.pat_row >= D_lds.patt_len) {
    D_lds.pat_row = 0;
    D_lds.pos_idx++;
    if (D_lds.pos_idx >= D_lds.num_pos) { A_active = 0; A_ended = 1; }
  }
}

// ============================================================================
// 10. D00 (EdLib / Vibrants JCH v0..v4 + subsongs!)
// ============================================================================
typedef struct {
  uint32_t order_off;
  uint16_t ordpos, pattpos, del, speed, rhcnt, key, freq, inst;
  uint16_t spfx, ispfx, irhcnt;
  int16_t  transpose, slide, slideval, vibspeed;
  uint8_t  seqend, vol, vibdepth, fxdel, modvol, cvol, levpuls;
  uint8_t  frameskip, nextnote, note, ilevpuls, trigger, fxflag;
} d00_ch_t;

static struct {
  const uint8_t *base;
  uint32_t len;
  uint8_t  ver, speed_hz, nsub, cursub;
  uint16_t tpoin_off, seq_off, inst_off, spfx_off, lpul_off;
  int      has_spfx, has_lpul;
  d00_ch_t ch[9];
} D_d00;

static inline int d00_ok(uint32_t off, uint32_t sz) {
  return off <= D_d00.len && sz <= D_d00.len - off;
}
static inline const uint8_t *d00_inst_p(uint16_t idx) {
  uint32_t off = (uint32_t)D_d00.inst_off + (uint32_t)idx * 16u;
  return d00_ok(off, 16u) ? (D_d00.base + off) : NULL;
}
static inline const uint8_t *d00_spfx_p(uint16_t idx) {
  if (!D_d00.has_spfx) return NULL;
  uint32_t off = (uint32_t)D_d00.spfx_off + (uint32_t)idx * 8u;
  return d00_ok(off, 8u) ? (D_d00.base + off) : NULL;
}
static inline const uint8_t *d00_lpul_p(uint8_t idx) {
  if (!D_d00.has_lpul) return NULL;
  uint32_t off = (uint32_t)D_d00.lpul_off + (uint32_t)idx * 4u;
  return d00_ok(off, 4u) ? (D_d00.base + off) : NULL;
}

static void d00_setvolume(int c) {
  const uint8_t *in = d00_inst_p(D_d00.ch[c].inst);
  if (!in) return;
  int cv = 63 - ((63 - (int)(in[2] & 63u)) * (63 - (int)D_d00.ch[c].vol)) / 63;
  opl_w(0x40u + op_car[c], (uint8_t)((cv & 63) | (in[2] & 0xC0u)));
  if (in[10] & 1u) {
    int mv = 63 - ((63 - (int)D_d00.ch[c].modvol) * (63 - (int)D_d00.ch[c].vol)) / 63;
    opl_w(0x40u + op_mod[c], (uint8_t)((mv & 63) | (in[7] & 0xC0u)));
  } else {
    opl_w(0x40u + op_mod[c], (uint8_t)((D_d00.ch[c].modvol & 63u) | (in[7] & 0xC0u)));
  }
}

static void d00_setfreq(int c) {
  uint16_t f = D_d00.ch[c].freq;
  if (D_d00.ver == 4) {
    const uint8_t *in = d00_inst_p(D_d00.ch[c].inst);
    if (in) f = (uint16_t)(f + in[11]);
  }
  f = (uint16_t)(f + D_d00.ch[c].slideval);
  opl_w(0xA0u + (uint8_t)c, (uint8_t)(f & 0xFFu));
  opl_w(0xB0u + (uint8_t)c, (uint8_t)(((f >> 8) & 0x1Fu) | (D_d00.ch[c].key ? 0x20u : 0u)));
}

static void d00_setinst(int c) {
  const uint8_t *in = d00_inst_p(D_d00.ch[c].inst);
  if (!in) return;
  uint8_t m = op_mod[c], cr = op_car[c];
  opl_w(0x60u + cr, in[0]);
  opl_w(0x80u + cr, in[1]);
  opl_w(0x20u + cr, in[3]);
  opl_w(0xE0u + cr, in[4]);
  opl_w(0x60u + m,  in[5]);
  opl_w(0x80u + m,  in[6]);
  opl_w(0x20u + m,  in[8]);
  opl_w(0xE0u + m,  in[9]);
  if (D_d00.ver) opl_w(0xC0u + (uint8_t)c, in[10]);
  else opl_w(0xC0u + (uint8_t)c, (uint8_t)((in[10] << 1) + (in[11] & 1u)));
  A_ch_ins[c] = (uint8_t)((D_d00.ch[c].inst & 127u) + 1u);
}

static void d00_playnote(int c) {
  opl_w(0xB0u + (uint8_t)c, 0);
  d00_setinst(c);
  D_d00.ch[c].key = 1;
  d00_setfreq(c);
  d00_setvolume(c);
}

static void d00_vibrato(int c) {
  if (!D_d00.ch[c].vibdepth) return;
  if (D_d00.ch[c].trigger) D_d00.ch[c].trigger--;
  else {
    D_d00.ch[c].trigger = D_d00.ch[c].vibdepth;
    D_d00.ch[c].vibspeed = (int16_t)(-D_d00.ch[c].vibspeed);
  }
  D_d00.ch[c].freq = (uint16_t)(D_d00.ch[c].freq + D_d00.ch[c].vibspeed);
  d00_setfreq(c);
}

static void d00_rewind(int sub) {
  if (sub < 0 || sub >= D_d00.nsub) sub = 0;
  D_d00.cursub = (uint8_t)sub;
  memset(D_d00.ch, 0, sizeof(D_d00.ch));
  uint32_t dofs = (uint32_t)D_d00.tpoin_off + (uint32_t)sub * 32u;
  uint8_t tpoin[32];
  if (d00_ok(dofs, 32u)) memcpy(tpoin, D_d00.base + dofs, 32);
  else memset(tpoin, 0, 32);

  for (int i = 0; i < 9; i++) {
    uint16_t ptr = le16(tpoin + i * 2);
    if (ptr && d00_ok(ptr, 4u)) {
      D_d00.ch[i].speed = le16(D_d00.base + ptr);
      D_d00.ch[i].order_off = (uint32_t)ptr + 2u;
    } else {
      D_d00.ch[i].speed = 0;
      D_d00.ch[i].order_off = 0;
    }
    D_d00.ch[i].ispfx = 0xFFFFu; D_d00.ch[i].spfx = 0xFFFFu;
    D_d00.ch[i].ilevpuls = 0xFFu; D_d00.ch[i].levpuls = 0xFFu;
    D_d00.ch[i].cvol = tpoin[18 + i] & 0x7Fu;
    D_d00.ch[i].vol = D_d00.ch[i].cvol;
  }
  opl_init_clean();
  A_tick_num = ADLIB_SR;
  A_tick_den = D_d00.speed_hz ? D_d00.speed_hz : 70u;
  A_tick_rem = 0;
  A_played_s48 = 0;
  A_wait_s48 = 0;
  A_nch = 9;
  A_order = 0; A_pattern = 0; A_row = 0;
  A_song_len = 64; A_speed = D_d00.ch[0].speed ? D_d00.ch[0].speed : 6;
  A_bpm = (int)((uint32_t)A_tick_den * 5u / 2u);
}

static int d00_init(void) {
  if (A_len < 16u) return -1;
  memset(&D_d00, 0, sizeof(D_d00));
  int ver1 = 0;
  uint32_t hstart = 0;

  if (A_len >= 119u && memcmp(A_buf, "JCH\x26\x02\x66", 6) == 0 && (A_buf[7] & 0x80u)) {
    // Reheadered old v0/v1 song at 0x6B
    if (A_len < 0x6Bu + 15u) return -1;
    hstart = 0x6Bu;
    ver1 = 1;
  } else if (A_len >= 119u && memcmp(A_buf, "JCH\x26\x02\x66", 6) == 0 &&
             A_buf[6] == 0 && A_buf[9] > 0 && A_buf[10] == 0 &&
             A_buf[7] >= 2 && A_buf[7] <= 4) {
    ver1 = 0;
  } else if (A_buf[0] <= 1 && A_buf[2] > 0) {
    ver1 = 1;
  } else {
    return -1;
  }

  D_d00.base = A_buf + hstart;
  D_d00.len  = A_len - hstart;
  if (!ver1) {
    if (D_d00.len < 119u) return -1;
    D_d00.ver       = D_d00.base[7];
    D_d00.speed_hz  = D_d00.base[8] ? D_d00.base[8] : 70u;
    D_d00.nsub      = D_d00.base[9];
    D_d00.tpoin_off = le16(D_d00.base + 107);
    D_d00.seq_off   = le16(D_d00.base + 109);
    D_d00.inst_off  = le16(D_d00.base + 111);
    D_d00.spfx_off  = le16(D_d00.base + 115);
    if (D_d00.seq_off >= D_d00.len || D_d00.inst_off >= D_d00.len) return -1;
    copy_ascii(A_title, (int)sizeof(A_title), D_d00.base + 11, 32);
  } else {
    if (D_d00.len < 15u) return -1;
    D_d00.ver       = D_d00.base[0];
    D_d00.speed_hz  = (D_d00.ver == 0 || !D_d00.base[1]) ? 70u : D_d00.base[1];
    D_d00.nsub      = D_d00.base[2];
    D_d00.tpoin_off = le16(D_d00.base + 3);
    D_d00.seq_off   = le16(D_d00.base + 5);
    D_d00.inst_off  = le16(D_d00.base + 7);
    D_d00.lpul_off  = le16(D_d00.base + 11);
    if (D_d00.seq_off >= D_d00.len || D_d00.inst_off >= D_d00.len) return -1;
  }
  if (D_d00.ver == 1 && D_d00.lpul_off < D_d00.len) D_d00.has_lpul = 1;
  else if (D_d00.ver == 2 && D_d00.spfx_off < D_d00.len) { D_d00.lpul_off = D_d00.spfx_off; D_d00.has_lpul = 1; }
  else if (D_d00.ver == 4 && D_d00.spfx_off < D_d00.len) D_d00.has_spfx = 1;

  d00_rewind(0);
  return 0;
}

static void d00_step(void) {
  A_wait_s48 = add_ticks_s48(1);

  // Per-tick effects (slide, vibrato, SpFX, LevPuls)
  for (int c = 0; c < 9; c++) {
    d00_ch_t *ch = &D_d00.ch[c];
    ch->slideval = (int16_t)(ch->slideval + ch->slide);
    d00_setfreq(c);
    d00_vibrato(c);

    if (ch->spfx != 0xFFFFu) {
      if (ch->fxdel) ch->fxdel--;
      else {
        const uint8_t *sp = d00_spfx_p(ch->spfx);
        uint16_t nxt = sp ? le16(sp + 6) : 0xFFFFu;
        ch->spfx = nxt;
        sp = (nxt != 0xFFFFu) ? d00_spfx_p(nxt) : NULL;
        if (!sp) { ch->spfx = 0xFFFFu; }
        else {
          ch->fxdel = sp[5];
          uint16_t inr = le16(sp);
          ch->inst = inr & 0x0FFFu;
          if (sp[3] != 0xFFu) ch->modvol = sp[3];
          d00_setinst(c);
          uint8_t note = (inr & 0x8000u) ? (uint8_t)sp[2] : (uint8_t)((int8_t)sp[2] + (int)ch->note);
          ch->freq = (uint16_t)(sa2_notetab[note % 12] + ((note / 12) << 10));
          d00_setfreq(c);
        }
      }
      if (ch->spfx != 0xFFFFu) {
        const uint8_t *sp = d00_spfx_p(ch->spfx);
        if (sp) {
          ch->modvol = (uint8_t)((ch->modvol + (int8_t)sp[4]) & 63u);
          d00_setvolume(c);
        }
      }
    }

    if (ch->levpuls != 0xFFu) {
      if (ch->frameskip) ch->frameskip--;
      else {
        const uint8_t *in = d00_inst_p(ch->inst);
        if (in) {
          ch->frameskip = in[12];
          if (ch->fxdel) ch->fxdel--;
          else {
            const uint8_t *lp = d00_lpul_p(ch->levpuls);
            if (lp && lp[3] > 0) {
              ch->levpuls = (uint8_t)(lp[3] - 1u);
              lp = d00_lpul_p(ch->levpuls);
              if (lp) {
                ch->fxdel = lp[2];
                if (lp[0] != 0xFFu) ch->modvol = lp[0];
              }
            }
          }
          const uint8_t *lp = d00_lpul_p(ch->levpuls);
          if (lp) {
            ch->modvol = (uint8_t)((ch->modvol + (int8_t)lp[1]) & 63u);
            d00_setvolume(c);
          }
        }
      }
    }
  }

  // Song handling across 9 channels
  int trackend = 0;
  for (int c = 0; c < 9; c++) {
    d00_ch_t *ch = &D_d00.ch[c];
    if (D_d00.ver < 3 ? (ch->del > 0) : (ch->del <= 0x7Fu)) {
      if (D_d00.ver == 4 && ch->nextnote) {
        const uint8_t *in = d00_inst_p(ch->inst);
        if (in && ch->del == in[12]) opl_w(0x80u + op_car[c], in[13]);
      }
      if (D_d00.ver < 3) ch->del--;
      else if (ch->speed) ch->del = (uint16_t)(ch->del + ch->speed);
      else ch->seqend = 1;
    } else {
      if (ch->speed) {
        if (D_d00.ver < 3) ch->del = ch->speed;
        else ch->del = (uint16_t)((ch->del & 0x7Fu) + ch->speed);
      } else { ch->seqend = 1; continue; }

      if (ch->rhcnt) { ch->rhcnt--; continue; }

      int guard = 0;
    d00_readorder:
      if (++guard > 32 || !ch->order_off || !d00_ok(ch->order_off + (uint32_t)ch->ordpos * 2u, 2u)) {
        ch->seqend = 1; continue;
      }
      uint16_t ord = le16(D_d00.base + ch->order_off + (uint32_t)ch->ordpos * 2u);
      if (ord == 0xFFFEu) { ch->seqend = 1; continue; }
      if (ord == 0xFFFFu) {
        ch->seqend = 1;
        if (!d00_ok(ch->order_off + (uint32_t)(ch->ordpos + 1u) * 2u, 2u)) continue;
        ch->ordpos = le16(D_d00.base + ch->order_off + (uint32_t)(ch->ordpos + 1u) * 2u);
        goto d00_readorder;
      }
      if (ord >= 0x9000u) {
        ch->speed = ord & 0xFFu;
        ord = (ch->ordpos > 0) ? le16(D_d00.base + ch->order_off + (uint32_t)(ch->ordpos - 1u) * 2u) : 0u;
        ch->ordpos++;
      } else if (ord >= 0x8000u) {
        ch->transpose = (int16_t)(ord & 0xFFu);
        if (ord & 0x100u) ch->transpose = (int16_t)(-ch->transpose);
        ch->ordpos++;
        if (!d00_ok(ch->order_off + (uint32_t)ch->ordpos * 2u, 2u)) { ch->seqend = 1; continue; }
        ord = le16(D_d00.base + ch->order_off + (uint32_t)ch->ordpos * 2u);
      }
      if (!d00_ok((uint32_t)D_d00.seq_off + (uint32_t)ord * 2u, 2u)) { ch->seqend = 1; continue; }
      uint16_t pat_off = le16(D_d00.base + D_d00.seq_off + (uint32_t)ord * 2u);
      if (!d00_ok(pat_off, 2u)) { ch->seqend = 1; continue; }

      if (c == 0) { A_order = ch->ordpos; A_pattern = ord & 0xFF; A_row = ch->pattpos & 63; }
      ch->fxflag = 0;

      int sguard = 0;
    d00_readseq:
      if (++sguard > 32) continue;
      if (!D_d00.ver) ch->rhcnt = ch->irhcnt;
      uint16_t pval = d00_ok((uint32_t)pat_off + (uint32_t)ch->pattpos * 2u, 2u)
                      ? le16(D_d00.base + pat_off + (uint32_t)ch->pattpos * 2u) : 0xFFFFu;
      if (pval == 0xFFFFu) {
        ch->pattpos = 0;
        ch->ordpos++;
        goto d00_readorder;
      }
      uint8_t cnt = (uint8_t)(pval >> 8);
      uint8_t note = (uint8_t)(pval & 0xFFu);
      uint8_t fx = (uint8_t)(pval >> 12);
      uint16_t fxop = pval & 0x0FFFu;
      ch->pattpos++;
      uint16_t nxtv = d00_ok((uint32_t)pat_off + (uint32_t)ch->pattpos * 2u, 2u)
                      ? le16(D_d00.base + pat_off + (uint32_t)ch->pattpos * 2u) : 0u;
      ch->nextnote = (uint8_t)(nxtv & 0x7Fu);

      if (D_d00.ver ? (cnt < 0x40u) : (!fx)) {
        if (note == 0 || note == 0x80u || note == 0x7Eu) {
          if (note == 0 || (note == 0x80u && D_d00.ver)) {
            ch->key = 0; d00_setfreq(c);
          }
          if (D_d00.ver) ch->rhcnt = cnt;
          ch->nextnote = 0;
        } else {
          if (!(ch->fxflag & 1u)) ch->vibdepth = 0;
          if (!(ch->fxflag & 2u)) ch->slideval = ch->slide = 0;
          if (D_d00.ver) {
            if (note > 0x80u) note = (uint8_t)(note - 0x80u);
            else note = (uint8_t)((int)note + ch->transpose);
            ch->note = note;
            if (ch->ispfx != 0xFFFFu && cnt < 0x20u) {
              const uint8_t *sp = d00_spfx_p(ch->ispfx);
              if (sp) {
                ch->spfx = ch->ispfx;
                uint16_t inr = le16(sp);
                note = (inr & 0x8000u) ? (uint8_t)sp[2] : (uint8_t)(note + (int8_t)sp[2]);
                ch->inst = inr & 0x0FFFu;
                ch->fxdel = sp[5];
                const uint8_t *in = d00_inst_p(ch->inst);
                ch->modvol = (sp[3] != 0xFFu) ? sp[3] : (in ? (in[7] & 63u) : 0u);
              }
            }
            if (ch->ilevpuls != 0xFFu && cnt < 0x20u) {
              const uint8_t *lp = d00_lpul_p(ch->ilevpuls);
              const uint8_t *in = d00_inst_p(ch->inst);
              if (lp && in) {
                ch->levpuls = ch->ilevpuls;
                ch->fxdel = lp[2];
                ch->frameskip = in[12];
                ch->modvol = (lp[0] != 0xFFu) ? lp[0] : (in[7] & 63u);
              }
            }
            ch->freq = (uint16_t)(sa2_notetab[note % 12] + ((note / 12) << 10));
            if (cnt < 0x20u) d00_playnote(c);
            else { d00_setfreq(c); cnt -= 0x20u; }
            ch->rhcnt = cnt;
          } else {
            if (cnt < 2u) note = (uint8_t)((int)note + ch->transpose);
            ch->note = note;
            ch->freq = (uint16_t)(sa2_notetab[note % 12] + ((note / 12) << 10));
            if (cnt == 1u) d00_setfreq(c);
            else d00_playnote(c);
          }
        }
      } else {
        switch (fx) {
          case 6: {
            uint16_t save = ch->inst; ch->inst = 0; d00_playnote(c); ch->inst = save;
            ch->rhcnt = fxop;
            continue;
          }
          case 7:
            ch->vibspeed = (int16_t)(fxop & 0xFFu);
            ch->vibdepth = (uint8_t)(fxop >> 8);
            ch->trigger  = (uint8_t)(fxop >> 9);
            ch->fxflag |= 1u;
            break;
          case 8: if (!D_d00.ver) ch->irhcnt = fxop; break;
          case 9: {
            int v = (int)(fxop & 63u) + (int)ch->cvol;
            ch->vol = (uint8_t)(v < 63 ? v : 63);
            d00_setvolume(c);
            break;
          }
          case 0xB: if (D_d00.ver == 4) ch->ispfx = fxop; break;
          case 0xC: {
            ch->ispfx = 0xFFFFu; ch->spfx = 0xFFFFu;
            ch->inst = fxop;
            const uint8_t *in = d00_inst_p(fxop);
            if (!in) { ch->modvol = 0; ch->levpuls = ch->ilevpuls = 0xFFu; }
            else {
              ch->modvol = in[7] & 63u;
              if (D_d00.ver >= 1 && D_d00.ver < 3 && in[11]) ch->ilevpuls = (uint8_t)(in[11] - 1u);
              else ch->ilevpuls = ch->levpuls = 0xFFu;
            }
            break;
          }
          case 0xD: ch->slide = (int16_t)fxop; ch->fxflag |= 2u; break;
          case 0xE: ch->slide = (int16_t)(-(int)fxop); ch->fxflag |= 2u; break;
        }
        goto d00_readseq;
      }
    }
  }
  for (int c = 0; c < 9; c++) if (D_d00.ch[c].seqend) trackend++;
  if (trackend == 9) { A_active = 0; A_ended = 1; }
}

// ============================================================================
// Unified start / service / stop / OCP telemetry
// ============================================================================
static void adlib_step_current(void) {
  switch (A_fmt) {
    case ADLIB_DRO: dro_step(); break;
    case ADLIB_RAW: raw_step(); break;
    case ADLIB_IMF:
    case ADLIB_WLF: imf_step(); break;
    case ADLIB_CMF: cmf_step(); break;
    case ADLIB_HSC: hsc_step(); break;
    case ADLIB_RAD: rad_step(); break;
    case ADLIB_AMD: amd_step(); break;
    case ADLIB_SA2:
    case ADLIB_SAT: sa2_step(); break;
    case ADLIB_LDS: lds_step(); break;
    case ADLIB_D00: d00_step(); break;
    case ADLIB_A2M:
      A_wait_s48 = add_ticks_s48(1);
      if (a2m_step()) { A_active = 0; A_ended = 1; }
      else a2m_get_info(&A_nch, &A_order, &A_song_len, &A_pattern, &A_row, &A_speed, &A_bpm);
      break;
    default: A_active = 0; A_ended = 1; break;
  }
}

void adlib_fpga_stop(void) {
  if (A_hw_opl) {
    R_OPL_RUN = 0;
    R_OPL_REG = 0x80000000u;
    A_hw_opl = 0;
  }
  A_active = 0;
  A_ended = 0;
  A_paused = 0;
  A_buf = NULL;
  A_len = 0;
  A_fmt = ADLIB_AUTO;
  memset(A_vu, 0, sizeof(A_vu));
  memset(A_ch_ins, 0, sizeof(A_ch_ins));
  A_last_l = A_last_r = A_peak_l = A_peak_r = 0;
}

int adlib_fpga_start(const play_src_t *src, uint32_t size, int hint, play_progress_t progress) {
  adlib_fpga_stop();
  if (!src || size < 8) { set_err("AdLib: file too small"); return -1; }
  if (size > ADLIB_MAX_SIZE) { set_err("AdLib: file too large"); return -1; }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { set_err("AdLib: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096u) n = 4096u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        set_err("AdLib: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  A_buf = raw;
  A_len = size;
  A_file_size = size;
  A_title[0] = 0;
  A_err[0] = 0;
  A_wait_s48 = 0;
  A_played_s48 = 0;
  A_total_s48 = 0;
  A_order = A_pattern = A_row = 0;
  A_song_len = 1; A_speed = 6; A_bpm = 125; A_nch = 9;
  A_prev_l = A_prev_r = 0;
  memset(A_vu, 0, sizeof(A_vu));
  memset(A_ch_ins, 0, sizeof(A_ch_ins));
  memset(A_fnum_lo, 0, sizeof(A_fnum_lo));
  memset(A_scope_ph, 0, sizeof(A_scope_ph));
  A_opl3_en = 0;

  // Auto-detect by magic if hint == ADLIB_AUTO
  int fmt = hint;
  if (fmt == ADLIB_AUTO) {
    if (size >= 24 && memcmp(raw, "DBRAWOPL", 8) == 0) fmt = ADLIB_DRO;
    else if (size >= 12 && memcmp(raw, "RAWADATA", 8) == 0) fmt = ADLIB_RAW;
    else if (size >= 40 && memcmp(raw, "CTMF", 4) == 0) fmt = ADLIB_CMF;
    else if (size >= 32 && memcmp(raw, "RAD by REALiTY!!", 16) == 0) fmt = ADLIB_RAD;
    else if (size >= 1024 && memcmp(raw, "SAdT", 4) == 0) fmt = (raw[4] <= 7) ? ADLIB_SAT : ADLIB_SA2;
    else if (size >= 16 && memcmp(raw, "_A2module_", 10) == 0) fmt = ADLIB_A2M;
    else if (size >= 12 && memcmp(raw, "JCH\x26\x02\x66", 6) == 0) fmt = ADLIB_D00;
    else if (size >= 1072 && (memcmp(raw + 0x426, "<o\xEFQU\xEE" "RoR", 9) == 0 ||
                              memcmp(raw + 0x426, "MaDoKaN96", 9) == 0)) fmt = ADLIB_AMD;
    else fmt = ADLIB_IMF;
  }
  A_fmt = fmt;

  A_hw_opl = (R_OPL_MAGIC == OPL3_HW_MAGIC) ? 1 : 0;
  opl_init_clean();

  int rc = -1;
  switch (fmt) {
    case ADLIB_DRO: rc = dro_init(); break;
    case ADLIB_RAW: rc = raw_init(); break;
    case ADLIB_IMF: rc = imf_init(0); break;
    case ADLIB_WLF: rc = imf_init(1); break;
    case ADLIB_CMF: rc = cmf_init(); break;
    case ADLIB_HSC: rc = hsc_init(); break;
    case ADLIB_RAD: rc = rad_init(); break;
    case ADLIB_AMD: rc = amd_init(); break;
    case ADLIB_SA2:
    case ADLIB_SAT: rc = sa2_init(); break;
    case ADLIB_LDS: rc = lds_init(); break;
    case ADLIB_D00: rc = d00_init(); break;
    case ADLIB_A2M:
      rc = a2m_init_buf(A_buf, A_len, A_title, (int)sizeof(A_title));
      if (rc == 0) a2m_get_info(&A_nch, &A_order, &A_song_len, &A_pattern, &A_row, &A_speed, &A_bpm);
      break;
  }
  if (rc != 0) {
    if (!A_err[0]) set_err("AdLib: bad format");
    adlib_fpga_stop();
    return -1;
  }

  info_begin();
  A_active = 1;
  A_ended = 0;
  A_paused = 0;

  // Prefill ~42 ms
  for (int b = 0; b < 4 && A_active; b++) {
    if (A_hw_opl) hw_opl_wait_idle();
    adlib_fpga_service();
  }
  return 0;
}

void adlib_fpga_service(void) {
  if (!A_active || A_paused) return;

  if (A_hw_opl) {
    uint32_t smp = R_OPL_SAMPLE;
    int16_t sl = (int16_t)(smp >> 16), sr = (int16_t)(smp & 0xFFFFu);
    A_last_l = sl; A_last_r = sr;
    int32_t al = sl < 0 ? -sl : sl, ar = sr < 0 ? -sr : sr;
    if (al > A_peak_l) A_peak_l = al;
    if (ar > A_peak_r) A_peak_r = ar;

    if (R_OPL_STAT & 0x10000u) return;

    int free = audio_free();
    if (free < 512) return;
    int budget = (free > 4096) ? 2048 : 1024;
    if (budget > free - 64) budget = free - 64;
    if (budget <= 0) return;

    int guard = 0;
    while (budget > 0 && A_active && guard++ < 512) {
      if (A_wait_s48 == 0) {
        hw_opl_wait_idle();
        adlib_step_current();
        if (!A_active) break;
      }
      if (A_wait_s48 == 0) continue;

      uint32_t take = A_wait_s48;
      if (take > (uint32_t)budget) take = (uint32_t)budget;
      if (take > 2048u) take = 2048u;
      A_wait_s48 -= take;
      A_played_s48 += take;

      hw_opl_wait_idle();
      R_OPL_RUN = take;
      A_hw_kon_off = 0;
      A_hw_rhy_off = 0;
      audio_note_written((int)take);
      budget -= (int)take;
      if (take >= 256u) break;
    }
    return;
  }

  // Software fallback (fast_opl @ 24 kHz -> 2x linear upsample to 48 kHz)
  int free = audio_free();
  if (free < 256) return;
  int rem = (free > 4096) ? 512 : 256;
  int max_f = (free - 16) >> 1;
  if (rem > max_f) rem = max_f;
  if (rem <= 0) return;

  int vol = A_vol;
  int16_t pl = A_prev_l, pr = A_prev_r;
  int32_t pk_l = A_peak_l, pk_r = A_peak_r;
  int16_t last_l = (int16_t)A_last_l, last_r = (int16_t)A_last_r;
  int total_out = 0;
  int32_t bl[32], br[32];

  while (rem > 0 && A_active) {
    if (A_wait_s48 == 0) {
      adlib_step_current();
      if (!A_active) break;
    }
    if (A_wait_s48 == 0) continue;
    int n = (int)((A_wait_s48 + 1u) >> 1);
    if (n > 32) n = 32;
    if (n > rem) n = rem;
    if (n < 1) n = 1;
    uint32_t s48 = (uint32_t)(n << 1);
    if (s48 >= A_wait_s48) { A_played_s48 += A_wait_s48; A_wait_s48 = 0; }
    else { A_wait_s48 -= s48; A_played_s48 += s48; }

    for (int i = 0; i < n; i++) { bl[i] = 0; br[i] = 0; }
    fast_opl_render(&A_sw_opl, bl, br, n);
    for (int i = 0; i < n; i++) {
      int32_t sl = (bl[i] * vol) >> 6;
      int32_t sr = (br[i] * vol) >> 6;
      if (sl > 32767) sl = 32767; else if (sl < -32768) sl = -32768;
      if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;
      int16_t cl = (int16_t)sl, cr = (int16_t)sr;
      int16_t ml = (int16_t)(((int32_t)pl + cl) >> 1);
      int16_t mr = (int16_t)(((int32_t)pr + cr) >> 1);
      pl = cl; pr = cr;
      MMIO(0x70) = ((uint32_t)(uint16_t)ml << 16) | (uint32_t)(uint16_t)mr;
      MMIO(0x70) = ((uint32_t)(uint16_t)cl << 16) | (uint32_t)(uint16_t)cr;
      int32_t al = cl < 0 ? -cl : cl, ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }
    total_out += n << 1;
    rem -= n;
  }
  A_prev_l = pl; A_prev_r = pr;
  A_peak_l = pk_l; A_peak_r = pk_r;
  A_last_l = last_l; A_last_r = last_r;
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
}

int adlib_fpga_active(void) { return A_active; }
int adlib_fpga_finished(void) { return A_ended; }
const char *adlib_fpga_error(void) { return A_err; }
const char *adlib_fpga_title(void) { return A_title; }

int adlib_fpga_subsong(int delta, int *cur1, int *total) {
  if (!A_active || A_fmt != ADLIB_D00 || D_d00.nsub <= 1) return 0;
  if (delta == 0) {
    if (cur1) *cur1 = (int)D_d00.cursub + 1;
    if (total) *total = (int)D_d00.nsub;
    return 1;
  }
  int nxt = ((int)D_d00.cursub + delta) % (int)D_d00.nsub;
  if (nxt < 0) nxt += (int)D_d00.nsub;
  d00_rewind(nxt);
  A_ended = 0;
  if (cur1) *cur1 = (int)D_d00.cursub + 1;
  if (total) *total = (int)D_d00.nsub;
  return 1;
}

int adlib_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!A_active) return 0;
  if (cur) *cur = A_played_s48 / ADLIB_SR;
  if (total) *total = A_total_s48 ? (A_total_s48 / ADLIB_SR) : 0;
  return 2;
}

void adlib_fpga_info(fmt_info_t *o) {
  o->channels = A_nch;
  o->samples = 18;
  if (A_fmt == ADLIB_HSC || A_fmt == ADLIB_RAD || A_fmt == ADLIB_AMD ||
      A_fmt == ADLIB_SA2 || A_fmt == ADLIB_SAT || A_fmt == ADLIB_LDS ||
      A_fmt == ADLIB_D00 || A_fmt == ADLIB_A2M) {
    o->order = A_order;
    o->pattern = A_pattern;
    o->row = A_row;
    o->song_len = A_song_len;
  } else {
    // Stream formats (DRO/RAW/IMF/WLF/CMF): 64-row quantized patterns @ 100 ms/row (4800 s48/row)
    uint32_t rtot = A_played_s48 / 4800u;
    uint32_t ptot = A_total_s48 ? ((A_total_s48 / (4800u * 64u)) + 1u) : 64u;
    if (ptot > 255u) ptot = 255u;
    o->order = (int)((rtot >> 6) > 255u ? 255u : (rtot >> 6));
    o->pattern = (int)((rtot >> 6) & 0xFFu);
    o->row = (int)(rtot & 63u);
    o->song_len = (int)ptot;
  }
  o->speed = A_speed;
  o->bpm = A_bpm;
  o->size = A_file_size;
}

void adlib_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  memset(o->vu, 0, sizeof(o->vu));
  for (int i = 0; i < A_nch && i < FMT_CHANNELS; i++) {
    uint8_t v = A_vu[i];
    o->vu[i] = v;
    info_channel(i, v);
    if (A_vu[i] > 6) A_vu[i] -= 6;
    else A_vu[i] = 0;
  }
  o->level_l = A_last_l; o->level_r = A_last_r;
  o->peak_l = A_peak_l; o->peak_r = A_peak_r;
  o->volume = A_vol; o->paused = A_paused;
  A_peak_l = A_peak_r = 0;
}

int adlib_fpga_get_volume(void) { return A_vol; }
int adlib_fpga_set_volume(int v) {
  if (v < 0) v = 0; else if (v > 64) v = 64;
  A_vol = v;
  if (A_hw_opl) R_OPL_CTL = (uint32_t)A_vol;
  return A_vol;
}
int adlib_fpga_pause(int on) {
  if (on < 0) A_paused = !A_paused; else A_paused = on ? 1 : 0;
  if (A_paused) { A_prev_l = A_prev_r = 0; }
  return A_paused;
}

int adlib_fpga_inst_name(int idx1, char *dst, int cap) {
  if (!dst || cap <= 0 || idx1 < 1) return 0;
  if (A_fmt == ADLIB_A2M) {
    int n = a2m_inst_name(idx1, dst, cap);
    if (n > 0) return n;
  }
  if (idx1 > 32) return 0;
  static const char pfx[] = "OPL3 FM Patch ";
  int o = 0;
  for (int i = 0; pfx[i] && o < cap - 1; i++) dst[o++] = pfx[i];
  if (idx1 >= 10 && o < cap - 1) dst[o++] = (char)('0' + (idx1 / 10));
  if (o < cap - 1) dst[o++] = (char)('0' + (idx1 % 10));
  dst[o] = 0;
  return o;
}

int adlib_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!A_active) return 0;
  int n = A_nch < max_ch ? A_nch : max_ch;
  for (int i = 0; i < n; i++) {
    uint8_t vu = A_vu[i];
    out[i].active = (uint8_t)(vu > 4);
    out[i].pan = 128;
    out[i].vol = (uint8_t)(vu >> 2);
    out[i].ins = A_ch_ins[i] ? A_ch_ins[i] : (uint8_t)(i + 1);
    out[i].fx_kind = FMT_FX_NONE;
    out[i].eff = 0; out[i].par = 0; out[i].pad = 0;
  }
  return n;
}

// Unpack full 64-row pattern (past + current + upcoming future rows!) so OCP Track View (T)
// scrolls smoothly from the bottom through the centered playbar, identical to MOD/XM/S3M/MIDI!
static void pat_put_opl(fmt_pat_cell_t *dst, int rows, int ch_off, int max_ch,
                        int r, int ch, uint16_t fn, uint8_t oct, uint8_t ins) {
  if (r < 0 || r >= rows || ch < ch_off || ch >= ch_off + max_ch) return;
  uint8_t note = opl_fnum_to_note(fn, oct);
  if (!note) return;
  fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
  o->note = (uint8_t)(note + 1u);
  o->ins  = ins ? ins : (uint8_t)(ch + 1);
  o->vol  = 65;
}

int adlib_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!A_active || !A_buf || !dst || max_rows <= 0 || max_ch <= 0) return 0;
  int rows = (A_fmt == ADLIB_LDS) ? (int)D_lds.patt_len : 64;
  if (rows > max_rows) rows = max_rows;
  if (rows <= 0) rows = 64;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));

  if (A_fmt == ADLIB_HSC) {
    uint8_t pat = (uint8_t)A_pattern;
    for (int r = 0; r < rows; r++) {
      uint32_t poff = 0x633u + (uint32_t)pat * 1152u + (uint32_t)r * 18u;
      if (poff + 18u > A_len) break;
      for (int ch = 0; ch < 9; ch++) {
        if (ch < ch_off || ch >= ch_off + max_ch) continue;
        uint8_t n = A_buf[poff + ch * 2], e = A_buf[poff + ch * 2 + 1];
        fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
        if (n == 0x7Fu) o->note = 254;
        else if (n >= 1u && n <= 0x60u) {
          int nn = (int)n + 12; if (nn > 120) nn = 120;
          o->note = (uint8_t)nn;
          o->ins = (uint8_t)(D_hsc.ch_ins[ch] + 1);
        }
        if (n != 0x80u && e) { o->eff = 'E'; o->par = e; }
      }
    }
    return rows;
  }

  if (A_fmt == ADLIB_RAD) {
    uint16_t poff = (A_pattern < 32) ? D_rad.pat_off[A_pattern] : 0;
    if (poff && poff < A_len) {
      uint32_t p = poff;
      while (p < A_len) {
        uint8_t rb = A_buf[p++];
        int rnum = rb & 0x7Fu;
        int last_r = (rb & 0x80u) != 0;
        while (p < A_len) {
          uint8_t cb = A_buf[p++];
          int ch = cb & 0x7Fu;
          int last_c = (cb & 0x80u) != 0;
          if (p + 2 > A_len) break;
          uint8_t b1 = A_buf[p++], b2 = A_buf[p++];
          uint8_t fx = b2 & 0x0Fu, par = 0;
          if (fx && p < A_len) par = A_buf[p++];
          if (rnum < rows && ch >= ch_off && ch < ch_off + max_ch) {
            fmt_pat_cell_t *o = &dst[rnum * max_ch + (ch - ch_off)];
            uint8_t note = b1 & 0x0Fu, oct = (b1 >> 4) & 7u;
            uint8_t ins = (uint8_t)(((b1 >> 3) & 0x10u) | (b2 >> 4));
            if (note == 15u) o->note = 254;
            else if (note >= 1u && note <= 12u) {
              int nn = (int)oct * 12 + (int)note + 12; if (nn > 120) nn = 120;
              o->note = (uint8_t)nn;
            }
            if (ins) o->ins = ins;
            if (fx) { o->eff = (char)(fx < 10 ? ('0' + fx) : ('A' + fx - 10)); o->par = par; }
          }
          if (last_c) break;
        }
        if (last_r) break;
      }
    }
    return rows;
  }

  if (A_fmt == ADLIB_AMD) {
    uint8_t pat = (uint8_t)A_pattern;
    if (!D_amd.packed) {
      for (int r = 0; r < rows; r++) {
        uint32_t poff = D_amd.pat_base + (uint32_t)pat * 64u * 9u * 3u + (uint32_t)r * 27u;
        if (poff + 27u > A_len) break;
        for (int ch = 0; ch < 9; ch++) {
          if (ch < ch_off || ch >= ch_off + max_ch) continue;
          uint8_t b0 = A_buf[poff + ch * 3], b1 = A_buf[poff + ch * 3 + 1], b2 = A_buf[poff + ch * 3 + 2];
          uint8_t fx = b1 & 0x0Fu, ins = (uint8_t)(((b1 >> 4) & 0x0Fu) | ((b2 & 1u) << 4));
          uint8_t oct = (b2 >> 1) & 7u, note = (b2 >> 4) & 0x0Fu;
          fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
          if (note >= 1 && note <= 12) { int nn = oct * 12 + note + 12; o->note = (uint8_t)(nn > 120 ? 120 : nn); }
          if (ins) o->ins = ins;
          if (fx) { o->eff = (char)(fx < 10 ? ('0' + fx) : ('A' + fx - 10)); o->par = b0; }
        }
      }
    } else {
      for (int ch = 0; ch < 9; ch++) {
        if (ch < ch_off || ch >= ch_off + max_ch) continue;
        uint16_t tr = (pat < 64) ? D_amd.track_off[pat][ch] : 0;
        uint32_t p = D_amd.pat_base;
        int found = 0;
        while (p + 2 <= A_len) {
          uint16_t tid = le16(A_buf + p); p += 2;
          if (tid == tr) { found = 1; break; }
          int r = 0;
          while (r < 64 && p < A_len) { uint8_t b = A_buf[p++]; if (b & 0x80u) r += (b & 0x7Fu); else { p += 2; r++; } }
        }
        if (!found) continue;
        int r = 0;
        while (r < rows && p < A_len) {
          uint8_t b0 = A_buf[p++];
          if (b0 & 0x80u) { r += (b0 & 0x7Fu); continue; }
          if (p + 2 > A_len) break;
          uint8_t b1 = A_buf[p++], b2 = A_buf[p++];
          uint8_t fx = b1 & 0x0Fu, ins = (uint8_t)(((b1 >> 4) & 0x0Fu) | ((b2 & 1u) << 4));
          uint8_t oct = (b2 >> 1) & 7u, note = (b2 >> 4) & 0x0Fu;
          fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
          if (note >= 1 && note <= 12) { int nn = oct * 12 + note + 12; o->note = (uint8_t)(nn > 120 ? 120 : nn); }
          if (ins) o->ins = ins;
          if (fx) { o->eff = (char)(fx < 10 ? ('0' + fx) : ('A' + fx - 10)); o->par = b0; }
          r++;
        }
      }
    }
    return rows;
  }

  if (A_fmt == ADLIB_SA2 || A_fmt == ADLIB_SAT) {
    uint8_t pat = (uint8_t)(A_pattern & 63);
    for (int ch = 0; ch < 9; ch++) {
      if (ch < ch_off || ch >= ch_off + max_ch) continue;
      for (int r = 0; r < rows; r++) {
        uint8_t note = 0, ins = 0, fx = 0, p1 = 0, p2 = 0;
        if (!sa2_read_cell(pat, r, ch, &note, &ins, &fx, &p1, &p2)) continue;
        fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
        if (note == 127u) o->note = 254;
        else if (note >= 1 && note <= 96) { int nn = note + 12; o->note = (uint8_t)(nn > 120 ? 120 : nn); }
        if (ins) o->ins = ins;
        if (fx != 255u && (fx || p1 || p2)) {
          o->eff = (char)(fx < 10 ? ('0' + fx) : ('A' + fx - 10));
          o->par = (uint8_t)((p1 << 4) | p2);
        }
      }
    }
    return rows;
  }

  if (A_fmt == ADLIB_A2M) {
    return a2m_pattern_dump(dst, max_rows, ch_off, max_ch);
  }

  if (A_fmt == ADLIB_LDS) {
    uint32_t po = D_lds.pos_off + (uint32_t)D_lds.pos_idx * 18u;
    if (po + 18u <= A_len) {
      for (int ch = 0; ch < 9; ch++) {
        if (ch < ch_off || ch >= ch_off + max_ch) continue;
        uint16_t cp = le16(A_buf + po + ch * 2), cpos = 0;
        uint8_t ins = (uint8_t)(ch + 1);
        for (int r = 0; r < rows; ) {
          uint32_t off = D_lds.pat_off + ((uint32_t)cp + cpos) * 2u;
          if (off + 2u > A_len) break;
          uint8_t lo = A_buf[off], hi = A_buf[off + 1]; cpos++;
          if (hi == 0xFFu) { ins = (uint8_t)((lo & 127u) + 1); r++; }
          else if (hi == 0x80u) { dst[r * max_ch + (ch - ch_off)].note = 254; r++; }
          else if (hi > 0 && hi < 0x80u) {
            fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
            int nn = (int)hi + 12; o->note = (uint8_t)(nn > 120 ? 120 : nn);
            o->ins = ins;
            r += (int)lo + 1;
          } else {
            r++;
          }
        }
      }
    }
    return rows;
  }

  // Stream formats (DRO / RAW / IMF / WLF / CMF): quantize current 64-row window [t_lo .. t_hi)
  uint32_t cur_pat = (A_played_s48 / 4800u) >> 6;
  uint32_t t_lo = cur_pat * 64u * 4800u;
  uint32_t t_hi = t_lo + (uint32_t)rows * 4800u;
  uint8_t fl[18];
  memset(fl, 0, sizeof(fl));

  if (A_fmt == ADLIB_DRO) {
    uint32_t p = (D_dro.ver == 2) ? (26u + D_dro.cmap_len) :
                 (le16(A_buf + 8) == 0 && le16(A_buf + 10) == 1) ?
                   ((A_len >= 24 && A_buf[21] == 0 && A_buf[22] == 0 && A_buf[23] == 0) ? 24u : 21u) : 17u;
    uint32_t t = 0; uint8_t bk = 0;
    while (p < D_dro.end && t < t_hi) {
      uint16_t reg = 0; uint8_t val = 0; int wr = 0;
      if (D_dro.ver == 1) {
        uint8_t c = A_buf[p++];
        if (c == 0x00) { if (p < D_dro.end) t += ((uint32_t)A_buf[p++] + 1u) * 48u; }
        else if (c == 0x01) { if (p + 2 <= D_dro.end) { t += ((uint32_t)le16(A_buf + p) + 1u) * 48u; p += 2; } }
        else if (c == 0x02) bk = 0;
        else if (c == 0x03) bk = 1;
        else if (c == 0x04) { if (p + 2 <= D_dro.end) { reg = ((uint16_t)bk << 8) | A_buf[p++]; val = A_buf[p++]; wr = 1; } }
        else if (p < D_dro.end) { reg = ((uint16_t)bk << 8) | c; val = A_buf[p++]; wr = 1; }
      } else {
        if (p + 2 > D_dro.end) break;
        uint8_t c = A_buf[p], v = A_buf[p + 1]; p += 2;
        if (c == D_dro.sdelay) t += ((uint32_t)v + 1u) * 48u;
        else if (c == D_dro.ldelay) t += (((uint32_t)v + 1u) << 8) * 48u;
        else {
          uint8_t idx = c & 0x7Fu;
          if (idx < D_dro.cmap_len) { reg = ((c & 0x80u) ? 0x100u : 0u) | D_dro.cmap[idx]; val = v; wr = 1; }
        }
      }
      if (wr) {
        int c = ((reg >> 8) & 1) * 9 + (reg & 0x0F);
        if ((reg & 0xF0u) == 0xA0u && (reg & 0x0Fu) < 9u) fl[c] = val;
        else if ((reg & 0xF0u) == 0xB0u && (reg & 0xFFu) != 0xBDu && (reg & 0x0Fu) < 9u && (val & 0x20u) && t >= t_lo)
          pat_put_opl(dst, rows, ch_off, max_ch, (int)((t - t_lo) / 4800u), c, (uint16_t)(((val & 3u) << 8) | fl[c]), (val >> 2) & 7u, 0);
      }
    }
  } else if (A_fmt == ADLIB_IMF || A_fmt == ADLIB_WLF) {
    uint16_t hsz = le16(A_buf);
    uint32_t p = (hsz != 0 && (uint32_t)hsz + 2u <= A_len && (hsz & 3u) == 0u) ? 2u : 0u;
    uint32_t hz = (A_fmt == ADLIB_WLF) ? 700u : 560u;
    uint64_t ticks = 0;
    while (p + 4 <= D_imf.end) {
      uint32_t t = (uint32_t)((ticks * 48000ull) / hz);
      if (t >= t_hi) break;
      uint8_t reg = A_buf[p], val = A_buf[p + 1]; uint16_t dly = le16(A_buf + p + 2); p += 4;
      if ((reg & 0xF0u) == 0xA0u && (reg & 0x0Fu) < 9u) fl[reg & 0x0Fu] = val;
      else if ((reg & 0xF0u) == 0xB0u && reg != 0xBDu && (reg & 0x0Fu) < 9u && (val & 0x20u) && t >= t_lo)
        pat_put_opl(dst, rows, ch_off, max_ch, (int)((t - t_lo) / 4800u), reg & 0x0Fu, (uint16_t)(((val & 3u) << 8) | fl[reg & 0x0Fu]), (val >> 2) & 7u, 0);
      ticks += dly;
    }
  } else if (A_fmt == ADLIB_RAW) {
    uint32_t p = 10; uint16_t clk = le16(A_buf + 8); if (!clk) clk = 0xFFFFu;
    uint64_t t_num = 0; uint8_t bk = 0;
    while (p + 2 <= A_len) {
      uint32_t t = (uint32_t)(t_num / 1193180ull);
      if (t >= t_hi) break;
      uint8_t dat = A_buf[p], reg = A_buf[p + 1]; p += 2;
      if (reg == 0x00) t_num += (uint64_t)(dat ? dat : 1u) * 48000ull * clk;
      else if (reg == 0x02) {
        if (dat == 0 && p + 2 <= A_len) { clk = le16(A_buf + p); if (!clk) clk = 0xFFFFu; p += 2; }
        else if (dat == 1) bk = 0;
        else if (dat == 2) bk = 1;
      } else if (reg == 0xFF && dat == 0xFF) break;
      else {
        int c = bk * 9 + (reg & 0x0F);
        if ((reg & 0xF0u) == 0xA0u && (reg & 0x0Fu) < 9u) fl[c] = dat;
        else if ((reg & 0xF0u) == 0xB0u && reg != 0xBDu && (reg & 0x0Fu) < 9u && (dat & 0x20u) && t >= t_lo)
          pat_put_opl(dst, rows, ch_off, max_ch, (int)((t - t_lo) / 4800u), c, (uint16_t)(((dat & 3u) << 8) | fl[c]), (dat >> 2) & 7u, 0);
      }
    }
  } else if (A_fmt == ADLIB_CMF) {
    uint32_t p = D_cmf.start;
    uint32_t clk = A_tick_den ? A_tick_den : 96u;
    uint64_t ticks = 0;
    uint8_t rs = 0, prog[16];
    for (int i = 0; i < 16; i++) prog[i] = (uint8_t)i;
    while (p < A_len) {
      uint32_t v = 0;
      for (int i = 0; i < 4 && p < A_len; i++) { uint8_t b = A_buf[p++]; v = (v << 7) | (b & 0x7Fu); if (!(b & 0x80u)) break; }
      ticks += v;
      uint32_t t = (uint32_t)((ticks * 48000ull) / clk);
      if (t >= t_hi || p >= A_len) break;
      uint8_t st = A_buf[p];
      if (st & 0x80u) { p++; if (st < 0xF0u) rs = st; } else st = rs;
      uint8_t cmd = st & 0xF0u, ch = st & 0x0Fu;
      if (st == 0xFFu) {
        if (p >= A_len) break;
        uint8_t mt = A_buf[p++]; uint32_t ml = 0;
        for (int i = 0; i < 4 && p < A_len; i++) { uint8_t b = A_buf[p++]; ml = (ml << 7) | (b & 0x7Fu); if (!(b & 0x80u)) break; }
        if (mt == 0x2Fu) break;
        p += ml;
      } else if (st == 0xF0u || st == 0xF7u) {
        uint32_t sl = 0;
        for (int i = 0; i < 4 && p < A_len; i++) { uint8_t b = A_buf[p++]; sl = (sl << 7) | (b & 0x7Fu); if (!(b & 0x80u)) break; }
        p += sl;
      } else if (cmd == 0x80u || cmd == 0x90u) {
        if (p + 2 > A_len) break;
        uint8_t note = A_buf[p++], vel = A_buf[p++];
        if (cmd == 0x90u && vel > 0 && t >= t_lo) {
          int vc = (ch >= 11u) ? (6 + (int)(ch - 11u) % 3) : (int)(ch % 9u);
          if (vc >= ch_off && vc < ch_off + max_ch) {
            int r = (int)((t - t_lo) / 4800u);
            if (r >= 0 && r < rows) {
              fmt_pat_cell_t *o = &dst[r * max_ch + (vc - ch_off)];
              o->note = (uint8_t)(note < 120 ? note + 1 : 120);
              o->ins  = (uint8_t)(prog[ch] + 1);
              o->vol  = (uint8_t)((vel >> 1) + 1);
            }
          }
        }
      } else if (cmd == 0xC0u) { if (p < A_len) prog[ch] = A_buf[p++]; }
      else if (cmd == 0xD0u) p++;
      else if (cmd == 0xA0u || cmd == 0xB0u || cmd == 0xE0u) p += 2;
    }
  }
  return rows;
}

int adlib_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!A_active || A_paused || ch < 0 || ch >= A_nch || !dst || n <= 0) return 0;
  uint8_t vu = A_vu[ch];
  if (vu <= 4) return 0;
  uint32_t ph = A_scope_ph[ch];
  uint32_t step = 0x05000000u + (uint32_t)ch * 0x00800000u;
  int16_t amp = (int16_t)((int32_t)vu * 96);
  for (int i = 0; i < n; i++) {
    ph += step;
    int32_t t = (int32_t)(ph >> 16) - 32768;
    if (t < 0) t = -t;
    dst[i] = (int16_t)(((t - 16384) * amp) >> 14);
  }
  A_scope_ph[ch] = ph;
  return n;
}
