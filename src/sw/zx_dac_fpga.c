// Unified ZX Spectrum Digital Tracker engine for Cubic Player (Karabas Edition).
// Supports all 7 ZXTune DAC formats: CHI, DMM, DST, PDT, SQD, STR, ET1.
// Exact header layouts, sample decoding (U8 / U4 AY-log / U4-packed), note frequencies & effects.
#include <string.h>
#include <stdint.h>
#include "zx_dac_fpga.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "analysis.h"
#include "mmio.h"

#define ZXD_SR              24000u
#define ZXD_FRAME_SAMPLES   480u    // 50 Hz at 24 kHz
#define ZXD_BLK             32
#define ZXD_MAX_CALL_PAIRS  256     // 512 48kHz samples (~10.6 ms/call)
#define ZXD_FILE_MAX        262144u
#define ZXD_PCM_ARENA       (SDRAM_BASE + 0x01C00000u)
#define ZXD_PCM_CAP         (4u * 1024u * 1024u)

#define ZXD_MAX_CH          4
#define ZXD_MAX_SMP         16
#define ZXD_MAX_PAT         32
#define ZXD_MAX_ROWS        64
#define ZXD_MAX_POS         256
#define ZXD_MAX_ORN         12

// Exact ZXTune AYVolumeTab (16-level logarithmic AY DAC, signed -16384..+16383)
static const int16_t zxd_ay_u4[16] = {
  -16384, -15968, -15776, -15495, -15070, -14454, -13688, -11969,
  -11184,  -8025,  -4719,  -1748,   2095,   6824,  11216,  16383
};

// 2^(st/12) in Q16 (st = 0..11)
static const uint32_t zxd_semi_q16[12] = {
  65536u, 69433u, 73562u, 77936u, 82570u, 87480u,
  92682u, 98193u, 104032u, 110218u, 116772u, 123715u
};

// Pattern cell (normalized across all 7 formats)
typedef struct {
  int8_t   note;       // -1=none, -2=rest, 0..95=note
  int8_t   smp;        // -1=none, 0..15=sample
  int8_t   vol;        // -1=none, 0..16=vol (16=max)
  uint8_t  fx;         // ZXD_FX_*
  int16_t  fx_p1;
  int16_t  fx_p2;
} zxd_cell_t;

enum {
  ZXD_FX_NONE = 0,
  ZXD_FX_TEMPO,        // p1 = new tempo
  ZXD_FX_SOFFSET,      // p1 = sample byte offset
  ZXD_FX_SLIDE_HZ,     // p1 = step-to-Hz per tick (CHI/ET1)
  ZXD_FX_ORN,          // p1 = ornament index (PDT)
  ZXD_FX_VOLSL_PER,    // p1 = period (SQD)
  ZXD_FX_VOLSL_DIR,    // p1 = -1/0/+1 (SQD)
  ZXD_FX_DMM_FLOAT,    // p1 = dir (-1/+1)
  ZXD_FX_DMM_FLTP,     // p1 = step
  ZXD_FX_DMM_VIB,      // apply vibrato
  ZXD_FX_DMM_VIBP,     // p1 = step, p2 = period
  ZXD_FX_DMM_ARP,      // apply arp
  ZXD_FX_DMM_ARPP,     // p1 = step, p2 = period
  ZXD_FX_DMM_SLIDE,    // p1 = dir (-1/+1)
  ZXD_FX_DMM_SLIDEP,   // p1 = step, p2 = period
  ZXD_FX_DMM_DBL,      // double note
  ZXD_FX_DMM_DBLP,     // p1 = period
  ZXD_FX_DMM_ATK,      // vol attack
  ZXD_FX_DMM_ATKP,     // p1 = limit, p2 = period
  ZXD_FX_DMM_DEC,      // vol decay
  ZXD_FX_DMM_DECP,     // p1 = limit, p2 = period
  ZXD_FX_DMM_CLR       // disable effects
};

typedef struct {
  int16_t *pcm;        // signed 16-bit PCM in SDRAM
  uint32_t len;        // in samples
  uint32_t loop;       // loop start in samples (>= len means no loop)
} zxd_smp_t;

typedef struct {
  int8_t   val[16];
  uint8_t  len;
  uint8_t  loop;
} zxd_orn_t;

typedef struct {
  uint8_t  active;
  uint8_t  smp_idx;
  int16_t  note;
  int32_t  vol;        // 0..16
  uint32_t pos_q12;
  uint32_t inc_q12;
  int32_t  slide_acc;  // Hz*256 or step acc
  int32_t  slide_step;
  int32_t  hz_scale_q8; // StepToHz multiplier
  // PDT ornament
  uint8_t  orn_idx;
  uint8_t  orn_pos;
  // SQD volume slide
  int8_t   vsl_dir;
  uint8_t  vsl_per;
  uint8_t  vsl_cnt;
  // DMM effects
  int8_t   dmm_flt_dir;
  uint8_t  dmm_flt_step;
  uint8_t  dmm_vib_on, dmm_vib_step, dmm_vib_per, dmm_vib_cnt;
  int8_t   dmm_vib_sign;
  uint8_t  dmm_arp_on, dmm_arp_step, dmm_arp_per, dmm_arp_cnt, dmm_arp_st;
  int8_t   dmm_sld_dir;
  uint8_t  dmm_sld_step, dmm_sld_per, dmm_sld_cnt;
  int16_t  dmm_sld_note;
  uint8_t  dmm_dbl_on, dmm_dbl_per, dmm_dbl_cnt;
  uint8_t  dmm_atk_on, dmm_atk_lim, dmm_atk_per, dmm_atk_cnt;
  uint8_t  dmm_dec_on, dmm_dec_lim, dmm_dec_per, dmm_dec_cnt;
  // Live telemetry
  uint8_t  vu;
  int16_t  scope[64];
  uint8_t  scope_pos;
} zxd_ch_t;

static zxd_smp_t   D_smp[ZXD_MAX_SMP];
static zxd_orn_t   D_orn[ZXD_MAX_ORN];
extern uint8_t con_ram[];
#define D_pats ((zxd_cell_t (*)[ZXD_MAX_ROWS][ZXD_MAX_CH])(void *)con_ram)
static uint8_t     D_pat_len[ZXD_MAX_PAT];
static uint8_t     D_orders[ZXD_MAX_POS];
static uint16_t    D_order_len, D_order_loop;
static uint8_t     D_nch, D_nsmp, D_init_tempo, D_cur_tempo;
static uint32_t    D_base_freq;    // Hz at note 0 (C-1)
static int32_t     D_c1_step;      // for StepToHz (CHI/ET1/DMM)

static zxd_ch_t    D_ch[ZXD_MAX_CH];
static uint32_t    D_arena_pos;

static int         D_active, D_ended, D_paused, D_vol = 64;
static uint32_t    D_file_size;
static char        D_title[64], D_err[48];
static uint16_t    D_cur_ord, D_cur_row;
static uint8_t     D_tick_cnt, D_loops_done;
static uint32_t    D_samp_in_frame;
static uint32_t    D_played_frames, D_est_frames;
static int16_t     D_prev_l, D_prev_r;
static int32_t     D_last_l, D_last_r, D_peak_l, D_peak_r;

static uint16_t rd_le16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

static void d_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(D_err) - 1; i++) D_err[i] = s[i];
  D_err[i] = 0;
}

static void d_copy_title(const uint8_t *src, int n) {
  int o = 0;
  for (int i = 0; i < n && o < (int)sizeof(D_title) - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20 && c < 0x7F) D_title[o++] = (char)c;
  }
  while (o > 0 && D_title[o - 1] == ' ') o--;
  D_title[o] = 0;
}

static int16_t *d_alloc_pcm(uint32_t nsamp) {
  uint32_t bytes = (nsamp + 2u) * sizeof(int16_t);
  bytes = (bytes + 7u) & ~7u;
  if (D_arena_pos + bytes > ZXD_PCM_CAP) return NULL;
  int16_t *p = (int16_t *)(uintptr_t)(ZXD_PCM_ARENA + D_arena_pos);
  D_arena_pos += bytes;
  return p;
}

static void d_store_u8(int idx, const uint8_t *src, uint32_t len, uint32_t loop) {
  if (idx < 0 || idx >= ZXD_MAX_SMP || !src || len == 0) return;
  int16_t *p = d_alloc_pcm(len);
  if (!p) return;
  for (uint32_t i = 0; i < len; i++) p[i] = (int16_t)(((int32_t)src[i] - 128) << 8);
  p[len] = p[len - 1];
  D_smp[idx].pcm = p;
  D_smp[idx].len = len;
  D_smp[idx].loop = (loop < len) ? loop : len;
}

static void d_store_u4_packed(int idx, const uint8_t *src, uint32_t bytes, uint32_t loop_samp) {
  if (idx < 0 || idx >= ZXD_MAX_SMP || !src || bytes == 0) return;
  uint32_t len = bytes * 2u;
  int16_t *p = d_alloc_pcm(len);
  if (!p) return;
  for (uint32_t i = 0; i < bytes; i++) {
    p[i * 2u]      = zxd_ay_u4[src[i] & 0x0Fu];
    p[i * 2u + 1u] = zxd_ay_u4[src[i] >> 4];
  }
  p[len] = p[len - 1];
  D_smp[idx].pcm = p;
  D_smp[idx].len = len;
  D_smp[idx].loop = (loop_samp < len) ? loop_samp : len;
}

static void d_clear_pats(void) {
  for (int p = 0; p < ZXD_MAX_PAT; p++) {
    D_pat_len[p] = 64;
    for (int r = 0; r < ZXD_MAX_ROWS; r++) {
      for (int c = 0; c < ZXD_MAX_CH; c++) {
        D_pats[p][r][c].note = -1;
        D_pats[p][r][c].smp  = -1;
        D_pats[p][r][c].vol  = -1;
        D_pats[p][r][c].fx   = ZXD_FX_NONE;
        D_pats[p][r][c].fx_p1 = 0;
        D_pats[p][r][c].fx_p2 = 0;
      }
    }
  }
}

// ---- Compute playback increment in Q12 samples per 24 kHz output sample ----
static uint32_t d_note_inc_q12(int note, int32_t slide_hz_q8) {
  if (note < 0) note = 0;
  if (note > 95) note = 95;
  int oct = note / 12;
  int st  = note % 12;
  // freq_q8 = (D_base_freq * 2^(note/12)) << 8
  uint64_t f_q8 = (((uint64_t)D_base_freq * (uint64_t)zxd_semi_q16[st]) >> 8) << oct;
  int64_t fq = (int64_t)f_q8 + (int64_t)slide_hz_q8;
  if (fq < (100ll << 8)) fq = (100ll << 8);
  if (fq > (96000ll << 8)) fq = (96000ll << 8);
  // inc_q12 = (fq / 256) * 4096 / 24000 = (fq * 16) / 24000
  return (uint32_t)(((uint64_t)fq << 4) / ZXD_SR);
}

// ============================================================================
// 1. ChipTracker (.chi) — 4 ch, U8, SAMPLES_FREQ = 4424 Hz
// ============================================================================
static int parse_chi(const uint8_t *raw, uint32_t size) {
  if (size < 512u + 512u || memcmp(raw, "CHIPv", 5) != 0) return -1;
  D_nch = 4; D_nsmp = 16;
  D_base_freq = 4424u;
  D_c1_step = 72;
  d_copy_title(raw + 8, 32);
  D_init_tempo = raw[40] ? raw[40] : 6;
  D_order_len = (uint16_t)raw[41] + 1u;
  if (D_order_len > 256u) D_order_len = 256u;
  D_order_loop = raw[42];
  if (D_order_loop >= D_order_len) D_order_loop = 0;
  uint8_t max_pat = 0;
  for (uint16_t i = 0; i < D_order_len; i++) {
    D_orders[i] = raw[256 + i] < ZXD_MAX_PAT ? raw[256 + i] : 0;
    if (D_orders[i] > max_pat) max_pat = D_orders[i];
  }
  uint32_t pat_cnt = (uint32_t)max_pat + 1u;
  if (512u + pat_cnt * 512u > size) return -1;

  for (uint32_t pi = 0; pi < pat_cnt && pi < ZXD_MAX_PAT; pi++) {
    const uint8_t *p = raw + 512u + pi * 512u;
    uint8_t plen = 64;
    for (int r = 0; r < 64; r++) {
      int stop = 0;
      for (int c = 0; c < 4; c++) {
        uint8_t nc = p[r * 4 + c];
        uint8_t sp = p[256 + r * 4 + c];
        uint8_t rn = nc >> 2;
        uint8_t cmd = nc & 3u;
        uint8_t par = sp & 15u;
        uint8_t smp = sp >> 4;
        zxd_cell_t *cell = &D_pats[pi][r][c];
        if (rn == 63) { cell->note = -2; }
        else if (rn != 0) { cell->note = (int8_t)(rn - 1); cell->smp = (int8_t)smp; }
        if (cmd == 0 && par) { cell->fx = ZXD_FX_SOFFSET; cell->fx_p1 = (int16_t)(512 * par); }
        else if (cmd == 1 && par) { cell->fx = ZXD_FX_SLIDE_HZ; cell->fx_p1 = (int16_t)(-2 * (int)par); }
        else if (cmd == 2 && par) { cell->fx = ZXD_FX_SLIDE_HZ; cell->fx_p1 = (int16_t)(2 * (int)par); }
        else if (cmd == 3) {
          if (c == 0 && par) { cell->fx = ZXD_FX_TEMPO; cell->fx_p1 = par; }
          else if (c == 3) stop = 1;
        }
      }
      if (stop) { plen = (uint8_t)(r + 1); break; }
    }
    D_pat_len[pi] = plen;
  }

  uint32_t off = 512u + pat_cnt * 512u;
  for (int si = 0; si < 16 && off < size; si++) {
    uint16_t loop = rd_le16(raw + 43 + si * 4);
    uint16_t slen = rd_le16(raw + 43 + si * 4 + 2);
    if (slen == 0) continue;
    uint32_t avail = size - off;
    uint32_t take = (slen < avail) ? slen : avail;
    if (take > 0) d_store_u8(si, raw + off, take, loop);
    uint32_t aligned = (slen + 255u) & ~255u;
    if (aligned > avail) break;
    off += aligned;
  }
  return 0;
}

// ============================================================================
// 2. Sample Tracker v2.x (.str) — 3 ch, U8, SAMPLES_FREQ = 871 Hz
// ============================================================================
static int parse_str(const uint8_t *raw, uint32_t size) {
  if (size < 0x19A1u + 16u) return -1;
  uint8_t last2 = raw[0xCB];
  if (last2 < 2 || last2 > 128 || (last2 & 1)) return -1;
  D_nch = 3; D_nsmp = 16;
  D_base_freq = 871u;
  D_c1_step = 22;
  d_copy_title(raw + 0xC1, 10);
  D_init_tempo = raw[0] ? raw[0] : 6;
  D_order_len = last2 >> 1;
  D_order_loop = 0;
  for (uint16_t i = 0; i < D_order_len; i++) {
    uint8_t pv = raw[1 + i];
    D_orders[i] = (pv > 0 && pv <= 16) ? (uint8_t)(pv - 1) : 0;
  }
  // 16 patterns at 0xCC, each = 64 * 6 + 1 = 385 bytes
  for (int pi = 0; pi < 16; pi++) {
    const uint8_t *p = raw + 0xCCu + (uint32_t)pi * 385u;
    uint8_t plen = 64;
    for (int r = 0; r < 64; r++) {
      const uint8_t *ln = p + r * 6;
      if (ln[0] == 0xFF) { plen = (uint8_t)(r ? r : 1); break; }
      for (int c = 0; c < 3; c++) {
        zxd_cell_t *cell = &D_pats[pi][r][c];
        uint8_t nt = ln[c];
        uint8_t sm = ln[3 + c];
        if (nt != 0 && nt < 0x80) cell->note = (int8_t)(nt - 1);
        if (sm == 0x10) cell->note = -2;
        else if (sm >= 0x25 && sm < 0x25 + 16) cell->smp = (int8_t)(sm - 0x25);
      }
    }
    D_pat_len[pi] = plen;
  }
  // 16 samples described at 0x18DC (2 bytes each: AddrHi, SizeHiDoubled), data at 0x19A0 (Z80 addr 0x8C00)
  const uint32_t smp_base_addr = 0x7260u + 0x19A0u; // 0x8C00
  for (int si = 0; si < 16; si++) {
    uint32_t addr = (uint32_t)raw[0x18DCu + si * 2] * 256u;
    uint32_t max_sz = (uint32_t)raw[0x18DCu + si * 2 + 1] * 128u;
    if (addr < smp_base_addr || max_sz == 0) continue;
    uint32_t off = 0x19A0u + (addr - smp_base_addr);
    if (off >= size) continue;
    uint32_t avail = size - off;
    if (avail > max_sz) avail = max_sz;
    uint32_t len = 0;
    while (len < avail && raw[off + len] != 0) len++;
    if (len > 0) d_store_u8(si, raw + off, len, len);
  }
  return 0;
}

// ============================================================================
// 3. Digital Studio (.dst) — 3 ch, U4 AY or U8 Covox, 0x1B200 / 0x1C200
// ============================================================================
static int parse_dst(const uint8_t *raw, uint32_t size) {
  if (size < 0x1B200u) return -1;
  int is_comp = 0;
  for (int i = 0; i < 56; i++) if (raw[0xC8 + i] != 0) { is_comp = 1; break; }
  if (is_comp && size < 0x1C200u) is_comp = 0;

  D_nch = 3; D_nsmp = 16;
  D_order_loop = raw[0];
  D_init_tempo = raw[0x64] ? raw[0x64] : 6;
  D_order_len = raw[0x65];
  if (D_order_len == 0 || D_order_len > 99) return -1;
  if (D_order_loop >= D_order_len) D_order_loop = 0;
  d_copy_title(raw + 0x66, 28);
  for (uint16_t i = 0; i < D_order_len; i++) {
    D_orders[i] = raw[1 + i] < 32 ? raw[1 + i] : 0;
  }

  // 32 patterns at 0x4200, each 64 * 6 = 384 bytes
  for (int pi = 0; pi < 32; pi++) {
    const uint8_t *p = raw + 0x4200u + (uint32_t)pi * 384u;
    uint8_t plen = 64;
    for (int r = 0; r < 64; r++) {
      int endp = 0;
      for (int c = 0; c < 3; c++) {
        uint8_t nt = p[r * 6 + c * 2];
        uint8_t sm = p[r * 6 + c * 2 + 1];
        zxd_cell_t *cell = &D_pats[pi][r][c];
        if (nt == 0) continue;
        if (nt == 0x80) cell->note = -2;
        else if (nt == 0x81) { if (sm) { cell->fx = ZXD_FX_TEMPO; cell->fx_p1 = sm; } }
        else if (nt == 0x82) endp = 1;
        else if (nt < 0x80) { cell->note = (int8_t)(nt - 1); cell->smp = (int8_t)(sm & 15); }
      }
      if (endp) { plen = (uint8_t)(r + 1); break; }
    }
    D_pat_len[pi] = plen;
  }

  static const uint32_t p_off[8]      = { 0x200, 0x7200, 0, 0xB200, 0xF200, 0, 0x13200, 0x17200 };
  static const uint32_t p_off_comp[8] = { 0x200, 0x8200, 0, 0xC200, 0x10200, 0, 0x14200, 0x18200 };
  const uint32_t *offs = is_comp ? p_off_comp : p_off;

  // Detect 4-bit AY vs 8-bit Covox across valid samples
  uint32_t s_off1[16] = {0}, s_len1[16] = {0}, s_off2[16] = {0}, s_len2[16] = {0}, s_loop[16] = {0};
  int cnt_tot = 0, cnt_4bit = 0;
  for (int si = 0; si < 16; si++) {
    const uint8_t *sd = raw + 0x100u + (uint32_t)si * 16u;
    uint16_t start = rd_le16(sd + 0);
    uint16_t loop  = rd_le16(sd + 2);
    uint8_t  page  = sd[4];
    uint16_t slen  = rd_le16(sd + 6);
    uint32_t pn = page & 7u;
    if (slen == 0 || offs[pn] == 0) continue;
    int is_lo = (start < 0xC000u);
    uint32_t base = is_lo ? 0x8000u : 0xC000u;
    if (start < base) continue;
    uint32_t off_p = start - base;
    uint32_t lp = (loop >= start && loop <= start + slen) ? (uint32_t)(loop - start) : slen;
    if (is_lo) {
      if (off_p + slen > 0x4000u) {
        uint32_t o1 = offs[0] + off_p, l1 = 0x4000u - off_p;
        uint32_t o2 = offs[pn], l2 = off_p + slen - 0x4000u;
        if (o1 + l1 > size) continue;
        if (o2 + l2 > size) l2 = (o2 < size) ? (size - o2) : 0;
        uint32_t n2 = 0; while (n2 < l2 && raw[o2 + n2] != 0xFF) n2++;
        s_off1[si] = o1; s_len1[si] = l1; s_off2[si] = o2; s_len2[si] = n2; s_loop[si] = lp;
      } else {
        uint32_t o1 = offs[0] + off_p;
        if (o1 >= size) continue;
        uint32_t max1 = (o1 + slen <= size) ? slen : (size - o1);
        uint32_t n1 = 0; while (n1 < max1 && raw[o1 + n1] != 0xFF) n1++;
        s_off1[si] = o1; s_len1[si] = n1; s_loop[si] = lp;
      }
    } else {
      uint32_t o1 = offs[pn] + off_p;
      if (o1 >= size) continue;
      uint32_t max1 = (o1 + slen <= size) ? slen : (size - o1);
      uint32_t n1 = 0; while (n1 < max1 && raw[o1 + n1] != 0xFF) n1++;
      s_off1[si] = o1; s_len1[si] = n1; s_loop[si] = lp;
    }
    uint32_t tlen = s_len1[si] + s_len2[si];
    if (tlen > 0) {
      uint32_t a0 = 0;
      for (uint32_t k = 0; k < s_len1[si]; k++) if ((raw[s_off1[si] + k] & 0xF0u) == 0xA0u) a0++;
      for (uint32_t k = 0; k < s_len2[si]; k++) if ((raw[s_off2[si] + k] & 0xF0u) == 0xA0u) a0++;
      cnt_tot++;
      if (a0 >= tlen / 2u) cnt_4bit++;
    }
  }
  int is_4bit = (cnt_tot > 0 && cnt_4bit >= cnt_tot / 2);
  D_base_freq = is_4bit ? 3496u : 3378u;
  D_c1_step = 88;
  for (int si = 0; si < 16; si++) {
    uint32_t tlen = s_len1[si] + s_len2[si];
    if (tlen == 0) continue;
    int16_t *p = d_alloc_pcm(tlen);
    if (!p) continue;
    for (uint32_t k = 0; k < s_len1[si]; k++) {
      uint8_t b = raw[s_off1[si] + k];
      p[k] = is_4bit ? zxd_ay_u4[b & 0x0Fu] : (int16_t)(((int32_t)b - 128) << 8);
    }
    for (uint32_t k = 0; k < s_len2[si]; k++) {
      uint8_t b = raw[s_off2[si] + k];
      p[s_len1[si] + k] = is_4bit ? zxd_ay_u4[b & 0x0Fu] : (int16_t)(((int32_t)b - 128) << 8);
    }
    p[tlen] = p[tlen - 1];
    D_smp[si].pcm = p; D_smp[si].len = tlen;
    D_smp[si].loop = (s_loop[si] < tlen) ? s_loop[si] : tlen;
  }
  return 0;
}

// ============================================================================
// 4. ProDigi Tracker (.pdt) — 4 ch, U8, 11 ornaments, SAMPLES_FREQ = 1681 Hz
// ============================================================================
static int parse_pdt(const uint8_t *raw, uint32_t size) {
  if (size < 0x4300u + 0x4000u) return -1;
  D_nch = 4; D_nsmp = 16;
  D_base_freq = 1681u;
  D_c1_step = 46;
  // Ornaments: 11 * 16 bytes at 0x000, loops: 11 * 2 bytes at 0x0B0
  memset(D_orn, 0, sizeof(D_orn));
  D_orn[0].len = 1; D_orn[0].loop = 0;
  for (int i = 0; i < 11; i++) {
    uint8_t lb = raw[176 + i * 2];
    uint8_t le = raw[176 + i * 2 + 1];
    if (le > 16) le = 16;
    if (le == 0) le = 1;
    if (lb >= le) lb = 0;
    D_orn[i + 1].len = le;
    D_orn[i + 1].loop = lb;
    for (int k = 0; k < le; k++) D_orn[i + 1].val[k] = (int8_t)((int8_t)raw[i * 16 + k] / 2);
  }
  // Title at 176 + 22 + 6 = 204 (0xCC), len 32
  d_copy_title(raw + 0xCC, 32);
  D_init_tempo = raw[0xEC] ? raw[0xEC] : 6;
  D_order_loop = raw[0xEE];
  D_order_len  = raw[0xEF];
  if (D_order_len == 0 || D_order_len > 240) return -1;
  if (D_order_loop >= D_order_len) D_order_loop = 0;
  // Positions at 0x200 (240 bytes)
  for (uint16_t i = 0; i < D_order_len; i++) {
    D_orders[i] = raw[0x200 + i] < 32 ? raw[0x200 + i] : 0;
  }
  // 32 patterns at 0x300, each 64 * 8 = 512 bytes
  for (int pi = 0; pi < 32; pi++) {
    const uint8_t *p = raw + 0x300u + (uint32_t)pi * 512u;
    uint8_t plen = 64;
    for (int r = 0; r < 64; r++) {
      int endp = 0;
      for (int c = 0; c < 4; c++) {
        uint8_t nc = p[r * 8 + c * 2];
        uint8_t ps = p[r * 8 + c * 2 + 1];
        if ((nc >> 6) == 0 && (ps & 15) == 13) endp = 1;
      }
      if (endp) { plen = (uint8_t)(r ? r : 1); break; }
      for (int c = 0; c < 4; c++) {
        uint8_t nc = p[r * 8 + c * 2];
        uint8_t ps = p[r * 8 + c * 2 + 1];
        uint8_t nt = nc & 63u;
        uint8_t cmd = nc >> 6;
        uint8_t par = ps & 15u;
        uint8_t smp = ps >> 4;
        zxd_cell_t *cell = &D_pats[pi][r][c];
        int8_t set_smp = -1;
        if (nt != 0) { cell->note = (int8_t)(nt - 1); set_smp = (int8_t)smp; }
        if (cmd == 1 && par) { cell->fx = ZXD_FX_TEMPO; cell->fx_p1 = par; }
        else if (cmd == 0) {
          if (par == 14) cell->note = -2;
          else if (par == 12) set_smp = -1;
          else if (par == 15 || (par == 0 && nt != 0)) { cell->fx = ZXD_FX_ORN; cell->fx_p1 = 0; }
          else if (par >= 1 && par <= 11) { cell->fx = ZXD_FX_ORN; cell->fx_p1 = par; }
        }
        cell->smp = set_smp;
      }
    }
    D_pat_len[pi] = plen;
  }
  // 16 samples described at 0x100 (16 bytes each), page data starts at 0x4300 (pages 1,3,4,6,7)
  for (int si = 0; si < 16; si++) {
    const uint8_t *sd = raw + 0x100u + (uint32_t)si * 16u;
    uint16_t start = rd_le16(sd + 8);
    uint16_t slen  = rd_le16(sd + 10);
    uint16_t loop  = rd_le16(sd + 12);
    uint8_t  page  = sd[14];
    int pord = (page == 1) ? 0 : (page == 3) ? 1 : (page == 4) ? 2 : (page == 6) ? 3 : (page == 7) ? 4 : -1;
    if (pord < 0 || start < 0xC000u || slen == 0) continue;
    uint32_t off = 0x4300u + (uint32_t)pord * 0x4000u + (start - 0xC000u);
    if (off >= size) continue;
    uint32_t take = (off + slen <= size) ? slen : (size - off);
    while (take > 1 && raw[off + take - 1] == 0) take--;
    uint32_t lp = (loop >= start) ? (uint32_t)(loop - start) : take;
    if (take > 0) d_store_u8(si, raw + off, take, lp);
  }
  return 0;
}

// ============================================================================
// 5. SQ Digital Tracker (.sqd) — 4 ch, U8, vol+slide, SAMPLES_FREQ = 1738 Hz
// ============================================================================
static int parse_sqd(const uint8_t *raw, uint32_t size) {
  if (size < 0x4400u) return -1;
  D_nch = 4; D_nsmp = 16;
  D_base_freq = 1738u;
  D_c1_step = 44;
  // Title at 0x100 (32 bytes, optional '|' borders)
  if (raw[0x100] == '|' && raw[0x11F] == '|') d_copy_title(raw + 0x101, 30);
  else d_copy_title(raw + 0x100, 32);
  D_init_tempo = raw[0x210] ? raw[0x210] : 6;
  D_order_loop = raw[0x211];
  D_order_len  = (uint16_t)raw[0x212] + 1u;
  if (D_order_len > 100) D_order_len = 100;
  if (D_order_loop >= D_order_len) D_order_loop = 0;
  for (uint16_t i = 0; i < D_order_len; i++) {
    D_orders[i] = raw[0x1A0 + i] < 32 ? raw[0x1A0 + i] : 0;
  }
  // 32 patterns at 0x400, each 64 * 8 = 512 bytes
  for (int pi = 0; pi < 32; pi++) {
    const uint8_t *p = raw + 0x400u + (uint32_t)pi * 512u;
    uint8_t plen = 64;
    for (int r = 0; r < 64; r++) {
      int endp = 0;
      for (int c = 0; c < 4; c++) {
        uint8_t nc = p[r * 8 + c * 2];
        uint8_t se = p[r * 8 + c * 2 + 1];
        zxd_cell_t *cell = &D_pats[pi][r][c];
        if (nc == 0) continue;
        if (nc == 63) { endp = 1; break; }
        else if (nc == 62) { if (se) { cell->fx = ZXD_FX_TEMPO; cell->fx_p1 = se; } }
        else if (nc == 61) cell->note = -2;
        else if (nc == 64) { cell->fx = ZXD_FX_VOLSL_PER; cell->fx_p1 = se; }
        else {
          uint8_t nt = nc & 63u;
          if (nt > 0) cell->note = (int8_t)(nt - 1);
          cell->smp = (int8_t)(se & 15u);
          cell->vol = (int8_t)(se >> 4);
          uint8_t dir = nc >> 6;
          if (dir) { cell->fx = ZXD_FX_VOLSL_DIR; cell->fx_p1 = (dir == 1) ? -1 : 1; }
        }
      }
      if (endp) { plen = (uint8_t)(r + 1); break; }
    }
    D_pat_len[pi] = plen;
  }
  // Bank layouts at 0xC0 (8 * 4 bytes: addr16, bank, sectors), data starts at 0x4400
  uint32_t reg_off[8] = {0}, reg_sz[8] = {0};
  uint32_t cur = 0x4400u;
  for (int li = 0; li < 8; li++) {
    uint16_t addr = rd_le16(raw + 0xC0 + li * 4);
    uint8_t  bank = raw[0xC0 + li * 4 + 2] & 7u;
    uint32_t sz   = (uint32_t)raw[0xC0 + li * 4 + 3] * 256u;
    if (addr >= 0x8000u && addr + sz <= 0x10000u && cur < size) {
      reg_off[bank] = cur;
      reg_sz[bank]  = (cur + sz <= size) ? sz : (size - cur);
    }
    cur += sz;
  }
  // 16 samples at 0x120 (8 bytes each: start16, loop16, isLooped, bank, pad2)
  for (int si = 0; si < 16; si++) {
    const uint8_t *sd = raw + 0x120u + (uint32_t)si * 8u;
    uint16_t start = rd_le16(sd + 0);
    uint16_t loop  = rd_le16(sd + 2);
    uint8_t  islp  = sd[4];
    uint8_t  bank  = sd[5] & 7u;
    if (start < 0x8000u || loop < start || reg_off[bank] == 0) continue;
    uint32_t sbase = (start < 0xC000u) ? 0x8000u : 0xC000u;
    uint32_t off = reg_off[bank] + (start - sbase);
    if (off >= size) continue;
    uint32_t max_sz = 0x10000u - start;
    if (max_sz > reg_sz[bank]) max_sz = reg_sz[bank];
    if (off + max_sz > size) max_sz = size - off;
    uint32_t len = 0;
    while (len < max_sz && raw[off + len] != 0) len++;
    if (len > 0) {
      uint32_t lp = islp ? (uint32_t)(loop - sbase) : len;
      d_store_u8(si, raw + off, len, lp);
    }
  }
  return 0;
}

// ============================================================================
// 6. Extreme Tracker 1.x (.et1) — 4 ch, U8, v1.31/v1.32+, 0x1B800 bytes
// ============================================================================
static int parse_et1(const uint8_t *raw, uint32_t size) {
  if (size < 0x4200u + 0x3A00u) return -1;
  D_nch = 4; D_nsmp = 16;
  D_order_loop = raw[0];
  D_init_tempo = raw[1] ? raw[1] : 6;
  D_order_len  = raw[2] ? raw[2] : 1;
  if (D_order_len > 100) D_order_len = 100;
  if (D_order_loop >= D_order_len) D_order_loop = 0;
  d_copy_title(raw + 3, 30);
  for (uint16_t i = 0; i < D_order_len; i++) {
    D_orders[i] = raw[0x22 + i] < 32 ? raw[0x22 + i] : 0;
  }
  // Version auto-detection (v1.32+ has REST cmd == 3 anywhere in patterns)
  int is_new = 0;
  for (int pi = 0; pi < 32 && !is_new; pi++) {
    const uint8_t *p = raw + 0x200u + (uint32_t)pi * 512u;
    for (int i = 0; i < 64 * 4; i++) if ((p[i * 2] >> 6) == 3u) { is_new = 1; break; }
  }
  D_base_freq = is_new ? 2924u : 2886u;
  D_c1_step = 0x50;

  for (int pi = 0; pi < 32; pi++) {
    const uint8_t *p = raw + 0x200u + (uint32_t)pi * 512u;
    uint8_t plen = raw[0x86 + pi];
    if (plen == 0 || plen > 64) plen = 64;
    D_pat_len[pi] = plen;
    for (int r = 0; r < plen; r++) {
      for (int c = 0; c < 4; c++) {
        uint8_t nc = p[r * 8 + c * 2];
        uint8_t sp = p[r * 8 + c * 2 + 1];
        if ((nc | sp) == 0) continue;
        zxd_cell_t *cell = &D_pats[pi][r][c];
        uint8_t nt = nc & 0x3Fu;
        uint8_t cmd = nc >> 6;
        uint8_t par = sp >> 4;
        if (nt > 0 && nt <= 48) { cell->note = (int8_t)(nt - 1); cell->smp = (int8_t)(sp & 0x0Fu); }
        if (cmd == 2 && par) { cell->fx = ZXD_FX_TEMPO; cell->fx_p1 = par; }
        else if (cmd == 3) cell->note = -2;
        else if (cmd == 1) {
          if (is_new) {
            int g = 2 * ((par > 8) ? (8 - (int)par) : (int)par);
            cell->fx = ZXD_FX_SLIDE_HZ; cell->fx_p1 = (int16_t)g;
          } else {
            cell->vol = (int8_t)par;
          }
        }
      }
    }
  }
  // 16 samples at 0x100 (16 bytes each)
  static const struct { uint32_t foff, addr, end; } lay[8] = {
    {0,0,0}, {0x4200,0xC000,0xFA00}, {0,0,0}, {0x7C00,0xC000,0x10000},
    {0xBC00,0xC000,0x10000}, {0,0,0}, {0xFC00,0xC000,0x10000}, {0x13C00,0x8400,0x10000}
  };
  for (int si = 0; si < 16; si++) {
    const uint8_t *sd = raw + 0x100u + (uint32_t)si * 16u;
    uint16_t start = rd_le16(sd + 0);
    uint16_t loop  = rd_le16(sd + 2);
    uint8_t  page  = sd[4] & 7u;
    uint8_t  blks  = sd[6];
    uint32_t rend  = (uint32_t)start + (uint32_t)blks * 256u;
    if (lay[page].foff == 0 || blks == 0 || start < lay[page].addr || rend > lay[page].end) continue;
    uint32_t off = lay[page].foff + (start - lay[page].addr);
    if (off >= size) continue;
    uint32_t max_sz = rend - start;
    if (off + max_sz > size) max_sz = size - off;
    uint32_t len = 0;
    while (len < max_sz && raw[off + len] != 0) len++;
    if (len > 0) {
      uint32_t lp = (loop >= lay[page].addr) ? (uint32_t)(loop - lay[page].addr) : len;
      d_store_u8(si, raw + off, len, lp);
    }
  }
  return 0;
}

// ============================================================================
// 7. Digital Music Maker (.dmm) — 3 ch, U4-packed AY-log, SAMPLES_FREQ = 1689 Hz
// ============================================================================
static int parse_dmm(const uint8_t *raw, uint32_t size) {
  if (size < 0x15Eu + 216u) return -1;
  uint8_t psize = raw[0x0C];
  if (psize != 64 && psize != 48 && psize != 32 && psize != 24) return -1;
  D_nch = 3; D_nsmp = 16;
  D_base_freq = 1689u;
  D_c1_step = 44;
  D_title[0] = 0;
  D_init_tempo = raw[0x40] ? raw[0x40] : 6;
  D_order_loop = raw[0x41];
  D_order_len  = (uint16_t)raw[0x43] + 1u;
  if (D_order_len > 50) D_order_len = 50;
  if (D_order_loop >= D_order_len) D_order_loop = 0;
  uint8_t max_pat = 0;
  for (uint16_t i = 0; i < D_order_len; i++) {
    D_orders[i] = raw[0x0E + i] < 24 ? raw[0x0E + i] : 0;
    if (D_orders[i] > max_pat) max_pat = D_orders[i];
  }
  for (int pi = 0; pi <= max_pat && pi < 24; pi++) {
    uint32_t poff = 0x15Eu + (uint32_t)pi * (uint32_t)psize * 9u;
    if (poff >= size) break;
    uint32_t avail_r = (size - poff) / 9u;
    uint8_t rows = (avail_r < psize) ? (uint8_t)avail_r : psize;
    D_pat_len[pi] = rows ? rows : 1;
    for (int r = 0; r < rows; r++) {
      for (int c = 0; c < 3; c++) {
        const uint8_t *sc = raw + poff + (uint32_t)r * 9u + (uint32_t)c * 3u;
        uint8_t nc = sc[0], sp = sc[1], ef = sc[2];
        if (nc == 70) continue; // NO_DATA
        zxd_cell_t *cell = &D_pats[pi][r][c];
        if (nc < 62) {
          if (nc == 61) cell->note = -2;
          else if (nc > 0) cell->note = (int8_t)(nc - 1);
          if (sp >> 4) cell->smp = (int8_t)(sp >> 4);
          if (sp & 15) cell->vol = (int8_t)(sp & 15);
          switch (ef) {
            case 1:  cell->fx = ZXD_FX_DMM_FLOAT; cell->fx_p1 = 1; break;
            case 2:  cell->fx = ZXD_FX_DMM_FLOAT; cell->fx_p1 = -1; break;
            case 3:  cell->fx = ZXD_FX_DMM_VIB; break;
            case 4:  cell->fx = ZXD_FX_DMM_ARP; break;
            case 5:  cell->fx = ZXD_FX_DMM_SLIDE; cell->fx_p1 = 1; break;
            case 6:  cell->fx = ZXD_FX_DMM_SLIDE; cell->fx_p1 = -1; break;
            case 7:  cell->fx = ZXD_FX_DMM_DBL; break;
            case 8:  cell->fx = ZXD_FX_DMM_ATK; break;
            case 9:  cell->fx = ZXD_FX_DMM_DEC; break;
            case 15: cell->fx = ZXD_FX_DMM_CLR; break;
            default: break;
          }
        } else {
          switch (nc) {
            case 62: if (sp) { cell->fx = ZXD_FX_TEMPO; cell->fx_p1 = sp; } break;
            case 63: cell->fx = ZXD_FX_DMM_FLTP; cell->fx_p1 = sp; break;
            case 64: cell->fx = ZXD_FX_DMM_VIBP; cell->fx_p1 = sp; cell->fx_p2 = ef; break;
            case 65: cell->fx = ZXD_FX_DMM_ARPP; cell->fx_p1 = sp; cell->fx_p2 = ef; break;
            case 66: cell->fx = ZXD_FX_DMM_SLIDEP; cell->fx_p1 = sp; cell->fx_p2 = ef; break;
            case 67: cell->fx = ZXD_FX_DMM_DBLP; cell->fx_p1 = sp; break;
            case 68: cell->fx = ZXD_FX_DMM_ATKP; cell->fx_p1 = sp & 15; cell->fx_p2 = ef; break;
            case 69: cell->fx = ZXD_FX_DMM_DECP; cell->fx_p1 = sp & 15; cell->fx_p2 = ef; break;
          }
        }
      }
    }
  }
  // Banks: EndOfBanks[6] at 0x00, HeaderSizeSectors at 0x44, SampleDescriptions[16] at 0x5A
  static const uint8_t bmap[6] = { 0, 1, 3, 4, 6, 7 };
  uint32_t boff[8] = {0};
  uint32_t cur = (uint32_t)raw[0x44] * 256u;
  for (int li = 0; li < 6; li++) {
    uint16_t bend = rd_le16(raw + li * 2);
    if (bend <= 0xC000u) continue;
    uint32_t bsize = (uint32_t)(bend - 0xC000u);
    uint32_t aligned = (bsize + 255u) & ~255u;
    uint32_t rsz = 256u * (1u + aligned / 512u);
    if (cur + rsz > size) rsz = (cur < size) ? (size - cur) : 0;
    boff[bmap[li]] = cur;
    cur += rsz;
  }
  for (int si = 1; si < 16; si++) {
    const uint8_t *sd = raw + 0x5Au + (uint32_t)(si - 1) * 16u;
    if (sd[0] == '.') continue;
    uint16_t start = rd_le16(sd + 9);
    uint8_t  bank  = sd[11];
    uint16_t limit = rd_le16(sd + 12);
    uint16_t loop  = rd_le16(sd + 14);
    if (start < 0xC000u || start >= limit || (bank & 0xF8u) != 0x50u) continue;
    uint8_t bi = bank & 7u;
    if (boff[bi] == 0) continue;
    uint32_t off_in = start - 0xC000u;
    uint32_t ssz = limit - start;
    uint32_t real_ssz = (ssz >= 12u) ? (ssz - 12u) : ssz;
    uint32_t byte_off = boff[bi] + (off_in >> 1);
    uint32_t byte_len = real_ssz >> 1;
    if (byte_off >= size || byte_len == 0) continue;
    if (byte_off + byte_len > size) byte_len = size - byte_off;
    uint32_t lp = (loop >= start && loop < limit) ? (uint32_t)(loop - start) : (byte_len * 2u);
    d_store_u4_packed(si, raw + byte_off, byte_len, lp);
  }
  return 0;
}

// ---- Sequencer tick (50 Hz) ----
static void d_update_ch_inc(zxd_ch_t *ch) {
  int eff_note = ch->note;
  if (ch->orn_idx > 0 && ch->orn_idx < ZXD_MAX_ORN && D_orn[ch->orn_idx].len > 0) {
    eff_note += D_orn[ch->orn_idx].val[ch->orn_pos % D_orn[ch->orn_idx].len];
  }
  if (ch->dmm_arp_on && ch->dmm_arp_st) eff_note += ch->dmm_arp_step;
  eff_note += ch->dmm_sld_note;
  int32_t slide_hz_q8 = 0;
  if (ch->slide_acc != 0 && D_c1_step > 0) {
    // StepToHz in Q8: (slide_acc * 32.7 * 256) / C_1_STEP
    slide_hz_q8 = (int32_t)((ch->slide_acc * 8371) / D_c1_step);
  }
  if (ch->dmm_vib_on && ch->dmm_vib_sign) {
    slide_hz_q8 += (int32_t)(((int32_t)ch->dmm_vib_sign * (int32_t)ch->dmm_vib_step * 8371) / D_c1_step);
  }
  ch->inc_q12 = d_note_inc_q12(eff_note, slide_hz_q8);
}

static void d_tick(void) {
  // Per-tick effect updates (ornaments, slides, vibrato, vol slides)
  for (int c = 0; c < D_nch; c++) {
    zxd_ch_t *ch = &D_ch[c];
    if (ch->orn_idx > 0 && ch->orn_idx < ZXD_MAX_ORN) {
      if (++ch->orn_pos >= D_orn[ch->orn_idx].len) ch->orn_pos = D_orn[ch->orn_idx].loop;
    }
    if (ch->slide_step != 0) ch->slide_acc += ch->slide_step;
    if (ch->vsl_dir && ch->vsl_per) {
      if (ch->vsl_cnt == 0 || --ch->vsl_cnt == 0) {
        ch->vsl_cnt = ch->vsl_per;
        ch->vol += ch->vsl_dir;
        if (ch->vol < 0) ch->vol = 0;
        if (ch->vol > 16) ch->vol = 16;
      }
    }
    if (ch->dmm_flt_dir) ch->slide_acc += (int32_t)ch->dmm_flt_dir * (int32_t)ch->dmm_flt_step;
    if (ch->dmm_vib_on && ch->dmm_vib_per) {
      if (++ch->dmm_vib_cnt >= ch->dmm_vib_per) { ch->dmm_vib_cnt = 0; ch->dmm_vib_sign = (int8_t)-ch->dmm_vib_sign; }
    }
    if (ch->dmm_arp_on && ch->dmm_arp_per) {
      if (++ch->dmm_arp_cnt >= ch->dmm_arp_per) { ch->dmm_arp_cnt = 0; ch->dmm_arp_st ^= 1; }
    }
    if (ch->dmm_sld_dir && ch->dmm_sld_per) {
      if (++ch->dmm_sld_cnt >= ch->dmm_sld_per) { ch->dmm_sld_cnt = 0; ch->dmm_sld_note += (int16_t)(ch->dmm_sld_dir * (int)ch->dmm_sld_step); }
    }
    if (ch->dmm_dbl_on && ch->dmm_dbl_per) {
      if (++ch->dmm_dbl_cnt >= ch->dmm_dbl_per) { ch->dmm_dbl_cnt = 0; ch->pos_q12 = 0; }
    }
    if (ch->dmm_atk_on && ch->dmm_atk_per) {
      if (++ch->dmm_atk_cnt >= ch->dmm_atk_per) { ch->dmm_atk_cnt = 0; if (ch->vol < ch->dmm_atk_lim) ch->vol++; }
    }
    if (ch->dmm_dec_on && ch->dmm_dec_per) {
      if (++ch->dmm_dec_cnt >= ch->dmm_dec_per) { ch->dmm_dec_cnt = 0; if (ch->vol > ch->dmm_dec_lim) ch->vol--; }
    }
  }

  if (D_tick_cnt == 0) {
    uint8_t pi = D_orders[D_cur_ord];
    if (pi >= ZXD_MAX_PAT) pi = 0;
    for (int c = 0; c < D_nch; c++) {
      zxd_ch_t *ch = &D_ch[c];
      const zxd_cell_t *cell = &D_pats[pi][D_cur_row][c];
      ch->slide_step = 0;
      if (cell->note == -2) {
        ch->active = 0;
        ch->pos_q12 = 0;
      } else if (cell->note >= 0) {
        ch->active = 1;
        ch->note = cell->note;
        ch->pos_q12 = 0;
        ch->slide_acc = 0;
        ch->dmm_sld_note = 0;
        ch->orn_pos = 0;
      }
      if (cell->smp >= 0 && cell->smp < ZXD_MAX_SMP) {
        ch->smp_idx = (uint8_t)cell->smp;
        ch->pos_q12 = 0;
      }
      if (cell->vol >= 0) ch->vol = cell->vol;
      switch (cell->fx) {
        case ZXD_FX_TEMPO:     if (cell->fx_p1 > 0) D_cur_tempo = (uint8_t)cell->fx_p1; break;
        case ZXD_FX_SOFFSET:   ch->pos_q12 = (uint32_t)cell->fx_p1 << 12; break;
        case ZXD_FX_SLIDE_HZ:  ch->slide_step = cell->fx_p1; break;
        case ZXD_FX_ORN:       ch->orn_idx = (uint8_t)cell->fx_p1; ch->orn_pos = 0; break;
        case ZXD_FX_VOLSL_PER: ch->vsl_per = ch->vsl_cnt = (uint8_t)cell->fx_p1; break;
        case ZXD_FX_VOLSL_DIR: ch->vsl_dir = (int8_t)cell->fx_p1; break;
        case ZXD_FX_DMM_FLOAT: ch->dmm_flt_dir = (int8_t)cell->fx_p1; break;
        case ZXD_FX_DMM_FLTP:  ch->dmm_flt_step = (uint8_t)cell->fx_p1; break;
        case ZXD_FX_DMM_VIB:   ch->dmm_vib_on = 1; ch->dmm_vib_sign = 1; ch->dmm_vib_cnt = 0; break;
        case ZXD_FX_DMM_VIBP:  ch->dmm_vib_step = (uint8_t)cell->fx_p1; ch->dmm_vib_per = (uint8_t)cell->fx_p2; break;
        case ZXD_FX_DMM_ARP:   ch->dmm_arp_on = 1; ch->dmm_arp_st = 0; ch->dmm_arp_cnt = 0; break;
        case ZXD_FX_DMM_ARPP:  ch->dmm_arp_step = (uint8_t)cell->fx_p1; ch->dmm_arp_per = (uint8_t)cell->fx_p2; break;
        case ZXD_FX_DMM_SLIDE: ch->dmm_sld_dir = (int8_t)cell->fx_p1; ch->dmm_sld_cnt = 0; break;
        case ZXD_FX_DMM_SLIDEP:ch->dmm_sld_step = (uint8_t)cell->fx_p1; ch->dmm_sld_per = (uint8_t)cell->fx_p2; break;
        case ZXD_FX_DMM_DBL:   ch->dmm_dbl_on = 1; ch->dmm_dbl_cnt = 0; break;
        case ZXD_FX_DMM_DBLP:  ch->dmm_dbl_per = (uint8_t)cell->fx_p1; break;
        case ZXD_FX_DMM_ATK:   ch->dmm_atk_on = 1; ch->dmm_atk_cnt = 0; break;
        case ZXD_FX_DMM_ATKP:  ch->dmm_atk_lim = (uint8_t)cell->fx_p1; ch->dmm_atk_per = (uint8_t)cell->fx_p2; break;
        case ZXD_FX_DMM_DEC:   ch->dmm_dec_on = 1; ch->dmm_dec_cnt = 0; break;
        case ZXD_FX_DMM_DECP:  ch->dmm_dec_lim = (uint8_t)cell->fx_p1; ch->dmm_dec_per = (uint8_t)cell->fx_p2; break;
        case ZXD_FX_DMM_CLR:
          ch->dmm_flt_dir = 0; ch->dmm_vib_on = 0; ch->dmm_arp_on = 0; ch->dmm_sld_dir = 0;
          ch->dmm_dbl_on = 0; ch->dmm_atk_on = 0; ch->dmm_dec_on = 0; ch->slide_acc = 0;
          break;
        default: break;
      }
    }

    uint8_t plen = D_pat_len[pi] ? D_pat_len[pi] : 64;
    if (++D_cur_row >= plen) {
      D_cur_row = 0;
      if (++D_cur_ord >= D_order_len) {
        D_cur_ord = D_order_loop;
        if (++D_loops_done >= 2) { D_active = 0; D_ended = 1; }
      }
    }
  }

  for (int c = 0; c < D_nch; c++) {
    if (D_ch[c].active) d_update_ch_inc(&D_ch[c]);
  }
  D_played_frames++;
  if (++D_tick_cnt >= D_cur_tempo) D_tick_cnt = 0;
}

void zx_dac_stop(void) {
  D_active = 0; D_ended = 0; D_paused = 0;
  D_prev_l = D_prev_r = 0;
  D_last_l = D_last_r = D_peak_l = D_peak_r = 0;
}

int zx_dac_start(int fmt_kind, const play_src_t *src, uint32_t size, play_progress_t progress) {
  zx_dac_stop();
  D_err[0] = 0;
  D_title[0] = 0;
  D_file_size = size;
  if (!src || size < 256u) { d_set_err("DAC: file too small"); return -1; }
  if (size > ZXD_FILE_MAX) { d_set_err("DAC: file over 256 KB"); return -1; }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { d_set_err("DAC: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)(uintptr_t)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096u) n = 4096u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        d_set_err("DAC: read error");
        return -1;
      }
      off += got;
      if (progress) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  memset(D_smp, 0, sizeof(D_smp));
  memset(D_orn, 0, sizeof(D_orn));
  memset(D_ch, 0, sizeof(D_ch));
  D_arena_pos = 0;
  d_clear_pats();

  int rc = -1;
  switch (fmt_kind) {
    case ZXDAC_FMT_CHI: rc = parse_chi(raw, size); break;
    case ZXDAC_FMT_STR: rc = parse_str(raw, size); break;
    case ZXDAC_FMT_DST: rc = parse_dst(raw, size); break;
    case ZXDAC_FMT_PDT: rc = parse_pdt(raw, size); break;
    case ZXDAC_FMT_SQD: rc = parse_sqd(raw, size); break;
    case ZXDAC_FMT_ET1: rc = parse_et1(raw, size); break;
    case ZXDAC_FMT_DMM: rc = parse_dmm(raw, size); break;
    default: break;
  }
  if (rc != 0) { d_set_err("DAC: parse error"); return -1; }

  int has_smp = 0;
  for (int i = 0; i < ZXD_MAX_SMP; i++) if (D_smp[i].pcm && D_smp[i].len > 0) has_smp = 1;
  if (!has_smp) { d_set_err("DAC: no samples"); return -1; }

  for (int c = 0; c < D_nch; c++) D_ch[c].vol = 16;
  D_cur_tempo = D_init_tempo ? D_init_tempo : 6;
  D_cur_ord = 0; D_cur_row = 0; D_tick_cnt = 0; D_loops_done = 0;
  D_samp_in_frame = 0; D_played_frames = 0;
  uint32_t est_rows = 0;
  for (uint16_t i = 0; i < D_order_len; i++) est_rows += D_pat_len[D_orders[i]];
  D_est_frames = est_rows * (uint32_t)D_cur_tempo;
  if (D_est_frames < 50u) D_est_frames = 50u;

  D_active = 1; D_ended = 0; D_paused = 0;
  return 0;
}

void zx_dac_service(void) {
  if (!D_active || D_paused) return;
  int free_sp = audio_free();
  int pairs_left = free_sp >> 1;
  if (pairs_left <= 0) return;
  if (pairs_left > ZXD_MAX_CALL_PAIRS) pairs_left = ZXD_MAX_CALL_PAIRS;

  // Mild stereo pan per channel (3-ch ABC / 4-ch Amiga-like)
  static const int32_t pan_l3[3] = { 224, 180,  96 };
  static const int32_t pan_r3[3] = {  96, 180, 224 };
  static const int32_t pan_l4[4] = { 224,  96,  96, 224 };
  static const int32_t pan_r4[4] = {  96, 224, 224,  96 };
  const int32_t *pl_tab = (D_nch == 3) ? pan_l3 : pan_l4;
  const int32_t *pr_tab = (D_nch == 3) ? pan_r3 : pan_r4;

  int32_t bl[ZXD_BLK], br[ZXD_BLK];
  int32_t vol = D_vol;
  int16_t pl = D_prev_l, pr = D_prev_r;
  int32_t pk_l = D_peak_l, pk_r = D_peak_r;
  int32_t last_l = D_last_l, last_r = D_last_r;
  int total_out = 0;

  while (pairs_left > 0 && D_active) {
    if (D_samp_in_frame == 0) {
      d_tick();
      if (!D_active) break;
    }
    int rem = (int)(ZXD_FRAME_SAMPLES - D_samp_in_frame);
    int n = pairs_left < ZXD_BLK ? pairs_left : ZXD_BLK;
    if (n > rem) n = rem;

    memset(bl, 0, (size_t)n * sizeof(int32_t));
    memset(br, 0, (size_t)n * sizeof(int32_t));

    for (int c = 0; c < D_nch; c++) {
      zxd_ch_t *ch = &D_ch[c];
      if (!ch->active || ch->vol <= 0) { ch->vu = (uint8_t)((ch->vu * 7u) >> 3); continue; }
      const zxd_smp_t *s = &D_smp[ch->smp_idx];
      if (!s->pcm || s->len == 0) { ch->active = 0; ch->vu = 0; continue; }

      uint32_t pos = ch->pos_q12;
      uint32_t inc = ch->inc_q12;
      uint32_t slen = s->len;
      uint32_t end_q12 = slen << 12;
      uint32_t lp_q12 = s->loop << 12;
      int has_loop = (s->loop < slen);
      int32_t vl = (ch->vol * pl_tab[c]) >> 6; // 0..56
      int32_t vr = (ch->vol * pr_tab[c]) >> 6;
      int32_t cpk = 0;

      for (int i = 0; i < n; i++) {
        if (pos >= end_q12) {
          if (has_loop) pos = lp_q12 + ((pos - end_q12) % ((slen - s->loop) << 12));
          else { ch->active = 0; break; }
        }
        uint32_t idx = pos >> 12;
        int32_t frac = (int32_t)((pos >> 4) & 255u);
        int32_t s0 = s->pcm[idx];
        int32_t s1 = s->pcm[idx + 1u];
        int32_t sv = s0 + (((s1 - s0) * frac) >> 8);
        bl[i] += (sv * vl) >> 7;
        br[i] += (sv * vr) >> 7;
        if ((i & 1) == 0) ch->scope[ch->scope_pos++ & 63u] = (int16_t)((sv * ch->vol) >> 4);
        int32_t av = sv < 0 ? -sv : sv;
        if (av > cpk) cpk = av;
        pos += inc;
      }
      ch->pos_q12 = pos;
      uint8_t cv = (uint8_t)(((uint32_t)cpk * (uint32_t)ch->vol) >> 11);
      ch->vu = (cv > ch->vu) ? cv : (uint8_t)((ch->vu * 7u) >> 3);
    }

    for (int i = 0; i < n; i++) {
      int32_t sl = (bl[i] * vol) >> 6;
      int32_t sr = (br[i] * vol) >> 6;
      if (sl > 28000) sl = 28000 + ((sl - 28000) >> 2);
      else if (sl < -28000) sl = -28000 + ((sl + 28000) >> 2);
      if (sr > 28000) sr = 28000 + ((sr - 28000) >> 2);
      else if (sr < -28000) sr = -28000 + ((sr + 28000) >> 2);
      if (sl > 32767) sl = 32767; else if (sl < -32768) sl = -32768;
      if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;

      int16_t cl = (int16_t)sl, cr = (int16_t)sr;
      int16_t ml = (int16_t)(((int32_t)pl + cl) >> 1);
      int16_t mr = (int16_t)(((int32_t)pr + cr) >> 1);
      pl = cl; pr = cr;

#ifndef HOST
      MMIO(0x70) = ((uint32_t)(uint16_t)ml << 16) | (uint32_t)(uint16_t)mr;
      MMIO(0x70) = ((uint32_t)(uint16_t)cl << 16) | (uint32_t)(uint16_t)cr;
#else
      mixer_write(ml, mr);
      mixer_write(cl, cr);
#endif

      int32_t al = cl < 0 ? -cl : cl;
      int32_t ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }

    total_out += n << 1;
    D_samp_in_frame += (uint32_t)n;
    if (D_samp_in_frame >= ZXD_FRAME_SAMPLES) D_samp_in_frame = 0;
    pairs_left -= n;
  }

  D_prev_l = pl; D_prev_r = pr;
  D_peak_l = pk_l; D_peak_r = pk_r;
  D_last_l = last_l; D_last_r = last_r;
#ifndef HOST
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
#endif
}

int zx_dac_active(void) { return D_active; }
int zx_dac_finished(void) { return D_ended; }
int zx_dac_pause(int on) {
  if (on < 0) D_paused = !D_paused;
  else D_paused = on ? 1 : 0;
  return D_paused;
}
int zx_dac_volume(void) { return D_vol; }
int zx_dac_set_volume(int v) { if (v < 0) v = 0; if (v > 64) v = 64; D_vol = v; return D_vol; }
const char *zx_dac_title(void) { return D_title; }
const char *zx_dac_error(void) { return D_err; }

int zx_dac_position(uint32_t *cur, uint32_t *total) {
  if (!D_active) return 0;
  if (cur) *cur = D_played_frames / 50u;
  if (total) *total = D_est_frames / 50u;
  return 2;
}

void zx_dac_info(fmt_info_t *o) {
  memset(o, 0, sizeof(*o));
  o->channels = D_nch;
  o->samples = D_nsmp;
  o->order = D_cur_ord;
  o->pattern = D_orders[D_cur_ord];
  o->row = D_cur_row;
  o->song_len = D_order_len;
  o->speed = D_cur_tempo;
  o->bpm = 125;
  o->size = D_file_size;
}

void zx_dac_audio(fmt_audio_t *o) {
  memset(o, 0, sizeof(*o));
  o->level_l = D_last_l; o->level_r = D_last_r;
  o->peak_l = D_peak_l;  o->peak_r = D_peak_r;
  D_peak_l = 0; D_peak_r = 0;
  o->volume = D_vol;
  o->paused = D_paused;
  for (int c = 0; c < D_nch; c++) o->vu[c] = D_ch[c].vu;
}

int zx_dac_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!D_active || !dst || max_rows <= 0 || max_ch <= 0) return 0;
  uint8_t pi = D_orders[D_cur_ord];
  int plen = D_pat_len[pi] ? D_pat_len[pi] : 64;
  if (plen > max_rows) plen = max_rows;
  memset(dst, 0, (size_t)plen * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  for (int r = 0; r < plen; r++) {
    for (int i = 0; i < max_ch; i++) {
      int c = ch_off + i;
      if (c < 0 || c >= D_nch) continue;
      const zxd_cell_t *cell = &D_pats[pi][r][c];
      fmt_pat_cell_t *out = &dst[r * max_ch + i];
      if (cell->note == -2) out->note = 254;
      else if (cell->note >= 0) out->note = (uint8_t)(cell->note + 13);
      if (cell->smp >= 0) out->ins = (uint8_t)(cell->smp + 1);
      if (cell->vol >= 0) out->vol = (uint8_t)(cell->vol * 4 + 1);
      if (cell->fx != ZXD_FX_NONE) {
        out->eff = (cell->fx == ZXD_FX_TEMPO) ? 'F' :
                   (cell->fx == ZXD_FX_SOFFSET) ? '9' :
                   (cell->fx == ZXD_FX_SLIDE_HZ) ? (cell->fx_p1 < 0 ? '2' : '1') :
                   (cell->fx == ZXD_FX_ORN) ? '0' : 'E';
        out->par = (uint8_t)(cell->fx_p1 < 0 ? -cell->fx_p1 : cell->fx_p1);
      }
    }
  }
  return plen;
}

int zx_dac_chan_scope(int ch, int16_t *out, int n) {
  if (!D_active || !out || n <= 0 || ch < 0 || ch >= D_nch) return 0;
  const zxd_ch_t *c = &D_ch[ch];
  for (int i = 0; i < n; i++) out[i] = c->scope[(c->scope_pos - (uint8_t)n + (uint8_t)i) & 63u];
  return 1;
}
