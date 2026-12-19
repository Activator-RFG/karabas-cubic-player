// Multi-chip VGM / VGZ player for Karabas Go Open Cubic Player!
// Supports raw .vgm and gzip-compressed .vgz (inflated via miniz tinfl into upper SDRAM),
// GD3 metadata, PCM data banks (0x67 / 0x80..0x8F / 0xE0), and pure-integer synthesis for:
//   - SN76489 / Sega PSG (+ Game Gear stereo, dual-chip)
//   - AY-3-8910 / YM2149 (dual-chip)
//   - YM3812 (OPL2), YM3526 (OPL), Y8950, YMF262 (OPL3) via bit-exact Nuked OPL3
//   - YM2413 (OPLL) via authentic 15-patch Nuked OPL3 mapper
//   - YM2612 / OPN2 (Sega Mega Drive 6-ch 4-op FM + stereo + 8-bit DAC)
//   - Game Boy DMG (4-ch stereo) & NES APU RP2A03 (5-ch)
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include "vgm_fpga.h"
#include "vgm_chips.h"
#include "opl4_wave.h"
#include "opl3/fast_opl.h"
#include "saa1099.h"
#include "fs.h"
#include "mmio.h"
#include "audio.h"
#include "player_info.h"
#include "analysis.h"

// Linked from libxmp/src/miniz_tinfl.c
extern size_t libxmp_tinfl_decompress_mem_to_mem(void *pOut_buf, size_t out_buf_len,
                                                 const void *pSrc_buf, size_t src_buf_len, int flags);
#define TINFL_FAILED ((size_t)(-1))

#define VGM_RAW_MAX   (8u * 1024u * 1024u)
#define VGM_UNP_BASE  (SDRAM_BASE + 0x00800000u) // 18 MB SDRAM for inflated .vgz (leaves 2 MB ROM cache + 4 MB OPL4 mem)
#define VGM_UNP_CAP   (18u * 1024u * 1024u)
#define VGM_VGM_RATE  44100u
#define VGM_MAX_UI_CH 32

enum {
  VCH_YM2612 = 1,
  VCH_SN0,
  VCH_SN1,
  VCH_AY0,
  VCH_AY1,
  VCH_OPL3,
  VCH_OPLL,
  VCH_GB,
  VCH_NES,
  VCH_SCC,
  VCH_HUC,
  VCH_OPL4,
  VCH_SAA0,
  VCH_SAA1
};

typedef struct {
  uint8_t kind;
  uint8_t sub;
  uint8_t ins;
  uint8_t pan;
} vgm_uich_t;

static int V_active = 0;
static int V_ended = 0;
static int V_paused = 0;
static int V_vol = 64;
static int V_hw_opl = 0;
static int V_hw_opl_mix = 0;       // HW OPL3 stepped per 24 kHz sample when mixing with OPL4 wave / other chips
static int V_opl4_rom_loaded = 0;  // 1 once yrw801.rom (2 MB) is cached in SDRAM @ OPL4_ROM_CACHE
static char V_opl4_rom_path[192];
static uint8_t V_fm_used = 0;      // 1 once any OPL3 FM channel/rhythm has been keyed on in this track
static uint32_t V_hw_kon_on = 0;   // bits 0..17: channels currently keyed on in HW OPL3
static uint32_t V_hw_kon_off = 0;  // bits 0..17: keyoff written since last HW sample tick
static uint8_t  V_hw_rhy_on = 0;   // bits 0..4: rhythm instruments currently on
static uint8_t  V_hw_rhy_off = 0;  // bits 0..4: rhythm keyoff written since last HW tick
static char V_err[48];
static char V_title[64];
static uint32_t V_file_size = 0;

static const uint8_t *V_buf = NULL;
static uint32_t V_len = 0;
static uint32_t V_pos = 0;
static uint32_t V_data_off = 0x40;
static uint32_t V_loop_off = 0;
static uint32_t V_total_samples = 0;
static uint32_t V_played_samples = 0;
static uint32_t V_wait = 0;
static uint32_t V_wait_acc = 0;
static int V_loops_done = 0;

// YM2612 PCM data bank (0x67 type 0x00)
static const uint8_t *V_pcm = NULL;
static uint32_t V_pcm_len = 0;
static uint32_t V_pcm_pos = 0;

// Active chip flags & instances (BSS)
static uint8_t has_sn0, has_sn1, has_ay0, has_ay1, has_opl3, has_opl3_2, has_opll, has_ym2612, has_gb, has_nes, has_scc, has_huc, has_opl4, has_saa0, has_saa1;
static uint8_t V_saa_48k = 0;
static vgm_sn_t     V_sn[2];
static vgm_ay_t     V_ay[2];
static fast_opl_t   V_opl3;
static fast_opl_t   V_opll_chip;
static vgm_opll_map_t V_opll;
static vgm_ym2612_t V_ym2612;
static vgm_gb_t     V_gb;
static vgm_nes_t    V_nes;
static vgm_scc_t    V_scc;
static vgm_huc_t    V_huc;
static opl4_wave_t  V_opl4;
static saa1099_t    V_saa[2];

static uint8_t  V_opl3_vu[18];

static int16_t  V_prev_l = 0, V_prev_r = 0;
static int32_t  V_last_l = 0, V_last_r = 0, V_peak_l = 0, V_peak_r = 0;

static vgm_uich_t V_uich[VGM_MAX_UI_CH];
static int V_nch = 0;
static uint8_t V_vu[FMT_CHANNELS];
static uint32_t V_scope_ph[VGM_MAX_UI_CH];

static void vgm_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(V_err) - 1; i++) V_err[i] = s[i];
  V_err[i] = 0;
}

static uint32_t le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint16_t le16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

// Parse UTF-16LE GD3 string into ASCII buffer
static const uint8_t *gd3_read_str(const uint8_t *p, const uint8_t *end, char *dst, int cap) {
  int out = 0;
  while (p + 2 <= end) {
    uint16_t ch = le16(p);
    p += 2;
    if (ch == 0) break;
    if (dst && out < cap - 1) {
      dst[out++] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : ' ';
    }
  }
  if (dst) {
    while (out > 0 && dst[out - 1] == ' ') out--;
    dst[out] = 0;
  }
  return p;
}

static void vgm_parse_gd3(const uint8_t *buf, uint32_t len, uint32_t off) {
  if (!off || off + 12 > len) return;
  if (memcmp(buf + off, "Gd3 ", 4) != 0) return;
  uint32_t gsz = le32(buf + off + 8);
  const uint8_t *p = buf + off + 12;
  const uint8_t *end = (off + 12 + gsz <= len) ? (buf + off + 12 + gsz) : (buf + len);
  char track_en[48] = {0}, game_en[48] = {0};
  p = gd3_read_str(p, end, track_en, (int)sizeof(track_en)); // Track name (EN)
  p = gd3_read_str(p, end, NULL, 0);                         // Track name (JP)
  p = gd3_read_str(p, end, game_en, (int)sizeof(game_en));   // Game name (EN)

  int o = 0;
  if (track_en[0]) {
    for (int i = 0; track_en[i] && o < (int)sizeof(V_title) - 1; i++) V_title[o++] = track_en[i];
  }
  if (game_en[0] && o + 4 < (int)sizeof(V_title)) {
    if (o > 0) { V_title[o++] = ' '; V_title[o++] = '-'; V_title[o++] = ' '; }
    for (int i = 0; game_en[i] && o < (int)sizeof(V_title) - 1; i++) V_title[o++] = game_en[i];
  }
  V_title[o] = 0;
}

// Inflate RFC 1952 gzip (.vgz) into dst (returns inflated length or 0)
static uint32_t vgm_inflate_vgz(const uint8_t *src, uint32_t slen, uint8_t *dst, uint32_t dcap) {
  if (slen < 18 || src[0] != 0x1Fu || src[1] != 0x8Bu || src[2] != 0x08u) return 0;
  uint8_t flg = src[3];
  uint32_t pos = 10;
  if (flg & 0x04u) { // FEXTRA
    if (pos + 2 > slen) return 0;
    uint16_t xlen = le16(src + pos);
    pos += 2u + xlen;
  }
  if (flg & 0x08u) { // FNAME
    while (pos < slen && src[pos] != 0) pos++;
    pos++;
  }
  if (flg & 0x10u) { // FCOMMENT
    while (pos < slen && src[pos] != 0) pos++;
    pos++;
  }
  if (flg & 0x02u) { // FHCRC
    pos += 2;
  }
  if (pos >= slen) return 0;
  size_t r = libxmp_tinfl_decompress_mem_to_mem(dst, dcap, src + pos, slen - pos, 0);
  if (r == TINFL_FAILED || r < 0x40) return 0;
  return (uint32_t)r;
}

static void vgm_add_uich(uint8_t kind, uint8_t sub, uint8_t ins, uint8_t pan) {
  if (V_nch >= VGM_MAX_UI_CH) return;
  V_uich[V_nch].kind = kind;
  V_uich[V_nch].sub = sub;
  V_uich[V_nch].ins = ins;
  V_uich[V_nch].pan = pan;
  V_nch++;
}

static void vgm_build_uich_map(void) {
  V_nch = 0;
  if (has_ym2612) {
    for (int i = 0; i < 6; i++) vgm_add_uich(VCH_YM2612, (uint8_t)i, (uint8_t)(i == 5 ? 2 : 1), 128);
  }
  if (has_sn0) {
    for (int i = 0; i < 4; i++) vgm_add_uich(VCH_SN0, (uint8_t)i, (uint8_t)(i == 3 ? 4 : 3), 128);
  }
  if (has_sn1) {
    for (int i = 0; i < 4; i++) vgm_add_uich(VCH_SN1, (uint8_t)i, (uint8_t)(i == 3 ? 4 : 3), 128);
  }
  if (has_ay0) {
    static const uint8_t p[3] = { 48, 128, 208 };
    for (int i = 0; i < 3; i++) vgm_add_uich(VCH_AY0, (uint8_t)i, 5, p[i]);
  }
  if (has_ay1) {
    static const uint8_t p[3] = { 48, 128, 208 };
    for (int i = 0; i < 3; i++) vgm_add_uich(VCH_AY1, (uint8_t)i, 5, p[i]);
  }
  if (has_opl3) {
    int n = has_opl4 ? 8 : (V_opl3.newm ? 18 : 9);
    if (n > 18) n = 18;
    for (int i = 0; i < n; i++) vgm_add_uich(VCH_OPL3, (uint8_t)i, 6, 128);
  }
  if (has_opl4) {
    for (int i = 0; i < 24; i++) vgm_add_uich(VCH_OPL4, (uint8_t)i, 12, 128);
  }
  if (has_opll) {
    for (int i = 0; i < 9; i++) vgm_add_uich(VCH_OPLL, (uint8_t)i, 7, 128);
  }
  if (has_gb) {
    for (int i = 0; i < 4; i++) vgm_add_uich(VCH_GB, (uint8_t)i, 8, 128);
  }
  if (has_nes) {
    for (int i = 0; i < 5; i++) vgm_add_uich(VCH_NES, (uint8_t)i, 9, 128);
  }
  if (has_scc) {
    static const uint8_t sp[5] = { 80, 160, 128, 176, 96 };
    for (int i = 0; i < 5; i++) vgm_add_uich(VCH_SCC, (uint8_t)i, 10, sp[i]);
  }
  if (has_huc) {
    for (int i = 0; i < 6; i++) vgm_add_uich(VCH_HUC, (uint8_t)i, 11, 128);
  }
  if (has_saa0) {
    for (int i = 0; i < 6; i++) vgm_add_uich(VCH_SAA0, (uint8_t)i, 13, 128);
  }
  if (has_saa1) {
    for (int i = 0; i < 6; i++) vgm_add_uich(VCH_SAA1, (uint8_t)i, 13, 128);
  }
  if (V_nch == 0) vgm_add_uich(VCH_AY0, 0, 5, 128);
}

static inline void hw_opl_wait_idle(void) {
  (void)R_OPL_STAT;
  (void)R_OPL_STAT;
  uint32_t t0 = R_US;
  while ((R_OPL_STAT & 0x10000u) && (uint32_t)(R_US - t0) < 50000u) {}
}

static inline void hw_opl_reset(void) {
  R_OPL_RUN = 0;
  R_OPL_REG = 0x80000000u;
  V_hw_kon_on = 0;
  V_hw_kon_off = 0;
  V_hw_rhy_on = 0;
  V_hw_rhy_off = 0;
  uint32_t t0 = R_US;
  while (!(R_OPL_STAT & 0x20000u) && (uint32_t)(R_US - t0) < 2000u) {}
}

// Step 1 silent OPL3 sample (no_fifo=1) so EG latches pending keyoff before a zero-wait retrigger
static inline void hw_opl_latch_keyoff(void) {
  hw_opl_wait_idle();
  R_OPL_RUN = 0x10001u;
  hw_opl_wait_idle();
  V_hw_kon_off = 0;
  V_hw_rhy_off = 0;
}

// Track OPL3 register writes for channel VU telemetry (routes to HW OPL3 when active)
static void vgm_opl3_write(uint16_t reg, uint8_t val) {
  uint8_t hi = (uint8_t)((reg >> 8) & 1u);
  uint8_t lo = (uint8_t)(reg & 0xFFu);
  if (V_hw_opl || V_hw_opl_mix) {
    if ((lo & 0xF0u) == 0xB0u && lo != 0xBDu && (lo & 0x0Fu) < 9u) {
      uint32_t bit = 1u << (hi * 9 + (lo & 0x0Fu));
      if (val & 0x20u) {
        if (V_hw_kon_off & bit) hw_opl_latch_keyoff();
        V_hw_kon_on |= bit;
      } else {
        if (V_hw_kon_on & bit) V_hw_kon_off |= bit;
        V_hw_kon_on &= ~bit;
      }
    } else if (!hi && lo == 0xBDu) {
      uint8_t r = (val & 0x20u) ? (val & 0x1Fu) : 0u;
      if (r & V_hw_rhy_off) hw_opl_latch_keyoff();
      V_hw_rhy_off |= (uint8_t)(V_hw_rhy_on & ~r);
      V_hw_rhy_on = r;
    }
    R_OPL_REG = (((uint32_t)(reg & 0x1FFu)) << 8) | (uint32_t)val;
  } else {
    fast_opl_write(&V_opl3, reg, val);
  }
  if ((lo & 0xF0u) == 0xB0u && lo != 0xBDu && (lo & 0x0Fu) < 9u) {
    int c = hi * 9 + (lo & 0x0Fu);
    if (val & 0x20u) { V_opl3_vu[c] = 220; V_fm_used = 1; }
    else if (V_opl3_vu[c] > 60) V_opl3_vu[c] = 60;
  } else if (!hi && lo == 0xBDu && (val & 0x3Fu) > 0x20u) {
    V_fm_used = 1;
  } else if (lo == 0x05u && hi && (val & 1u)) {
    // OPL3 mode enabled mid-stream -> expand UI channel list if needed
    V_opl3.newm = 1;
    if (V_nch < 18) vgm_build_uich_map();
  }
}

// Process VGM commands until a non-zero sample wait or EOF
__attribute__((noinline))
static void vgm_step_commands(void) {
  int safety = 0;
  while (V_wait == 0 && V_active && safety++ < 4096) {
    if (V_pos >= V_len) {
      if (V_loop_off && V_loop_off < V_len && V_loops_done < 1) {
        V_pos = V_loop_off;
        V_loops_done++;
        continue;
      }
      V_saa_48k = 0;
  V_active = 0;
      V_ended = 1;
      break;
    }

    uint8_t cmd = V_buf[V_pos++];
    switch (cmd) {
      case 0x4F: // Game Gear PSG stereo
        if (V_pos < V_len) { uint8_t d = V_buf[V_pos++]; if (has_sn0) vgm_sn_stereo(&V_sn[0], d); }
        break;
      case 0x50: // SN76489 chip 0
        if (V_pos < V_len) { uint8_t d = V_buf[V_pos++]; if (has_sn0) vgm_sn_write(&V_sn[0], d); }
        break;
      case 0x3F: // Game Gear PSG stereo chip 1
        if (V_pos < V_len) { uint8_t d = V_buf[V_pos++]; if (has_sn1) vgm_sn_stereo(&V_sn[1], d); }
        break;
      case 0x30: // SN76489 chip 1
        if (V_pos < V_len) { uint8_t d = V_buf[V_pos++]; if (has_sn1) vgm_sn_write(&V_sn[1], d); }
        break;
      case 0x51: // YM2413 (OPLL)
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_opll) vgm_opll_write(&V_opll, V_hw_opl ? NULL : &V_opll_chip, a, d);
        } else V_pos = V_len;
        break;
      case 0x52: // YM2612 port 0
      case 0x53: // YM2612 port 1
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_ym2612) vgm_ym2612_write(&V_ym2612, cmd - 0x52, a, d);
        } else V_pos = V_len;
        break;
      case 0x55: // YM2203 (OPN: SSG 0x00..0x0F + 3-ch OPN FM 0x28..0xB6)
      case 0x56: // YM2608 port 0 (OPNA: SSG + FM ch 0..2)
      case 0x57: // YM2608 port 1 (OPNA: FM ch 3..5)
      case 0x58: // YM2610 port 0 (OPNB: SSG + FM)
      case 0x59: // YM2610 port 1 (OPNB: FM)
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          int port = (cmd == 0x57 || cmd == 0x59) ? 1 : 0;
          if (port == 0 && a < 0x10u) {
            if (has_ay0) vgm_ay_write(&V_ay[0], a, d);
          } else if (has_ym2612) {
            vgm_ym2612_write(&V_ym2612, port, a, d);
          }
        } else V_pos = V_len;
        break;
      case 0x5A: // YM3812 (OPL2)
      case 0x5B: // YM3526 (OPL)
      case 0x5C: // Y8950
      case 0x5E: // YMF262 (OPL3) port 0
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_opl3) vgm_opl3_write(a, d);
        } else V_pos = V_len;
        break;
      case 0x5F: // YMF262 (OPL3) port 1
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_opl3) vgm_opl3_write((uint16_t)(0x100u | a), d);
        } else V_pos = V_len;
        break;
      case 0xA0: // AY8910 / YM2149
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (a & 0x80u) { if (has_ay1) vgm_ay_write(&V_ay[1], a & 0x7Fu, d); }
          else           { if (has_ay0) vgm_ay_write(&V_ay[0], a & 0x7Fu, d); }
        } else V_pos = V_len;
        break;
      case 0xA5: // 2nd YM2203 (dual OPN: SSG -> V_ay[1], 3-ch FM -> V_ym2612 port 1 ch 3..5)
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (a < 0x10u) {
            if (has_ay1) vgm_ay_write(&V_ay[1], a, d);
          } else if (has_ym2612) {
            if (a == 0x28u) {
              int ch = d & 3;
              if (ch < 3) vgm_ym2612_write(&V_ym2612, 0, 0x28u, (uint8_t)((d & 0xF0u) | (ch + 4)));
            } else {
              vgm_ym2612_write(&V_ym2612, 1, a, d);
            }
          }
        } else V_pos = V_len;
        break;
      case 0xAA: // 2nd YM3812 (OPL2)
      case 0xAB: // 2nd YM3526 (OPL)
      case 0xAC: // 2nd Y8950
      case 0xAE: // 2nd YMF262 (OPL3) port 0
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_opl3_2) fast_opl_write(&V_opll_chip, a, d);
        } else V_pos = V_len;
        break;
      case 0xAF: // 2nd YMF262 (OPL3) port 1
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_opl3_2) fast_opl_write(&V_opll_chip, (uint16_t)(0x100u | a), d);
        } else V_pos = V_len;
        break;
      case 0xB3: // Game Boy DMG
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_gb) vgm_gb_write(&V_gb, a, d);
        } else V_pos = V_len;
        break;
      case 0xB4: // NES APU
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_nes) vgm_nes_write(&V_nes, a, d);
        } else V_pos = V_len;
        break;
      case 0xB9: // HuC6280 (PC Engine)
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (has_huc) vgm_huc_write(&V_huc, a, d);
        } else V_pos = V_len;
        break;
      case 0xBD: // Philips SAA1099 (SAM Coupe / Game Blaster CMS, bit7 of reg = chip 1)
        if (V_pos + 2 <= V_len) {
          uint8_t a = V_buf[V_pos], d = V_buf[V_pos + 1]; V_pos += 2;
          if (a & 0x80u) { if (has_saa1) saa1099_write(&V_saa[1], a & 0x7Fu, d); }
          else           { if (has_saa0) saa1099_write(&V_saa[0], a & 0x7Fu, d); }
        } else V_pos = V_len;
        break;
      case 0xD0: // YMF278B (OPL4): ports 0 & 1 = OPL3 FM, port 2 = 24-ch wavetable
        if (V_pos + 3 <= V_len) {
          uint8_t pp = V_buf[V_pos], aa = V_buf[V_pos + 1], dd = V_buf[V_pos + 2];
          V_pos += 3;
          if (pp < 2u) {
            if (has_opl3) vgm_opl3_write((uint16_t)(((uint16_t)pp << 8) | aa), dd);
          } else if (pp == 2u) {
            if (has_opl4) opl4_wave_write(&V_opl4, aa, dd);
          }
        } else V_pos = V_len;
        break;
      case 0xD2: // Konami K051649 / SCC & SCC+
        if (V_pos + 3 <= V_len) {
          uint8_t pp = V_buf[V_pos], aa = V_buf[V_pos + 1], dd = V_buf[V_pos + 2];
          V_pos += 3;
          if (has_scc) vgm_scc_write(&V_scc, pp, aa, dd);
        } else V_pos = V_len;
        break;

      case 0x61: // Wait n samples
        if (V_pos + 2 <= V_len) { V_wait = le16(V_buf + V_pos); V_pos += 2; }
        else V_pos = V_len;
        break;
      case 0x62: V_wait = 735; break; // 1/60 s
      case 0x63: V_wait = 882; break; // 1/50 s
      case 0x66: // End of sound data
        if (V_loop_off && V_loop_off < V_len && V_loops_done < 1) {
          V_pos = V_loop_off;
          V_loops_done++;
        } else {
          V_saa_48k = 0;
  V_active = 0;
          V_ended = 1;
        }
        break;
      case 0x67: // Data block: 0x67 0x66 tt ss ss ss ss <data>
        if (V_pos + 6 <= V_len && V_buf[V_pos] == 0x66u) {
          uint8_t dtype = V_buf[V_pos + 1];
          uint32_t dlen = le32(V_buf + V_pos + 2);
          V_pos += 6;
          if (V_pos + dlen <= V_len) {
            if (dtype == 0x00u && !V_pcm) {
              V_pcm = V_buf + V_pos;
              V_pcm_len = dlen;
              V_pcm_pos = 0;
            } else if ((dtype == 0x84u || dtype == 0x87u) && has_opl4 && dlen > 8u) {
              // YMF278B ROM (0x84, up to 4 MB) or RAM (0x87, up to 2 MB) wave bank patch: [4B rom_sz][4B start_off][data...]
              uint32_t copy = dlen - 8u;
              if (dtype == 0x84u) {
                uint32_t start = le32(V_buf + V_pos + 4u) & 0x3FFFFFu;
                if (start + copy > 0x400000u) copy = 0x400000u - start;
                memcpy((uint8_t *)OPL4_MEM_BASE + start, V_buf + V_pos + 8u, copy);
                V_opl4.rom_ok = 1;
              } else {
                uint32_t start = le32(V_buf + V_pos + 4u) & 0x1FFFFFu;
                if (start + copy > 0x200000u) copy = 0x200000u - start;
                memcpy((uint8_t *)OPL4_RAM_BASE + start, V_buf + V_pos + 8u, copy);
              }
            }
            V_pos += dlen;
          } else {
            V_pos = V_len;
          }
        } else {
          V_pos = V_len;
        }
        break;
      case 0x68: // PCM RAM write (11 bytes after opcode)
        V_pos += (V_pos + 11 <= V_len) ? 11u : (V_len - V_pos);
        break;
      case 0xE0: // Seek YM2612 PCM data bank
        if (V_pos + 4 <= V_len) { V_pcm_pos = le32(V_buf + V_pos); V_pos += 4; }
        else V_pos = V_len;
        break;

      default:
        if (cmd >= 0x70 && cmd <= 0x7F) {
          V_wait = (uint32_t)(cmd - 0x70) + 1u;
        } else if (cmd >= 0x80 && cmd <= 0x8F) {
          if (has_ym2612 && V_pcm && V_pcm_pos < V_pcm_len) {
            vgm_ym2612_dac(&V_ym2612, V_pcm[V_pcm_pos++]);
          }
          V_wait = (uint32_t)(cmd - 0x80);
        } else if (cmd >= 0x31 && cmd <= 0x3E) {
          V_pos += 1;
        } else if ((cmd >= 0x40 && cmd <= 0x4E) || (cmd >= 0x54 && cmd <= 0x5D) ||
                   (cmd >= 0xA1 && cmd <= 0xBF)) {
          V_pos += 2;
        } else if (cmd >= 0xC0 && cmd <= 0xDF) {
          V_pos += 3;
        } else if (cmd >= 0xE1) {
          V_pos += 4;
        } else if (cmd == 0x90 || cmd == 0x91 || cmd == 0x95) {
          V_pos += 4;
        } else if (cmd == 0x92) {
          V_pos += 5;
        } else if (cmd == 0x93) {
          V_pos += 10;
        } else if (cmd == 0x94) {
          V_pos += 1;
        }
        if (V_pos > V_len) V_pos = V_len;
        break;
    }
  }
}

// Lazily load 2 MB yrw801.rom into immutable cache @ OPL4_ROM_CACHE (never overwritten by 0x67 0x84!)
static int vgm_load_opl4_from_path(const char *path, play_progress_t progress) {
  if (!path || !path[0]) return 0;
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1)) {
    if ((uint32_t)(R_US - t0) > 200000u) return 0;
  }
  static FIL rf;
  if (fs_open(path, &rf) != 0) return 0;
  uint8_t *dst = (uint8_t *)OPL4_ROM_CACHE;
  uint32_t total = (uint32_t)f_size(&rf);
  if (total > OPL4_ROM_SIZE) total = OPL4_ROM_SIZE;
  uint32_t off = 0;
  while (off < total) {
    uint32_t n = total - off;
    if (n > 8192u) n = 8192u;
    UINT got = 0;
    if (f_read(&rf, dst + off, n, &got) != FR_OK || got == 0) break;
    off += got;
    if (progress && ((off >> 15) != ((off - got) >> 15) || off == total)) progress(off, total);
  }
  f_close(&rf);
  if (off < 4608u) return 0;
  if (off < OPL4_ROM_SIZE) memset(dst + off, 0, OPL4_ROM_SIZE - off);
  {
    int i = 0;
    for (; path[i] && i < (int)sizeof(V_opl4_rom_path) - 1; i++) V_opl4_rom_path[i] = path[i];
    V_opl4_rom_path[i] = 0;
  }
  V_opl4_rom_loaded = 1;
  return 1;
}

static int vgm_load_opl4_rom(play_progress_t progress) {
  if (V_opl4_rom_loaded) return 1;
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1)) {
    if ((uint32_t)(R_US - t0) > 200000u) return 0;
  }
  uint8_t *dst = (uint8_t *)OPL4_ROM_CACHE;
  // Detect already-resident YRW801 ROM in cache (e.g. warm boot or preloaded test image)
  if (dst[0] == 0x40u && dst[1] == 0x18u && dst[2] == 0x00u && dst[5] == 0xFFu && dst[6] == 0xD6u) {
    V_opl4_rom_loaded = 1;
    return 1;
  }
  if (V_opl4_rom_path[0] && vgm_load_opl4_from_path(V_opl4_rom_path, progress)) return 1;
  static const char *const paths[] = {
    "/yrw801.rom",
    "/tsconf/yrw801.rom",
    "/roms/yrw801.rom",
    "/vgm/yrw801.rom"
  };
  for (unsigned k = 0; k < sizeof(paths) / sizeof(paths[0]); k++) {
    if (vgm_load_opl4_from_path(paths[k], progress)) return 1;
  }
  return 0;
}

void vgm_fpga_set_opl4_rom_path(const char *path) {
  int i = 0;
  for (; path && path[i] && i < (int)sizeof(V_opl4_rom_path) - 1; i++) V_opl4_rom_path[i] = path[i];
  V_opl4_rom_path[i] = 0;
}

int vgm_fpga_load_opl4_rom_file(const char *path, play_progress_t progress) {
  V_opl4_rom_loaded = 0;
  return vgm_load_opl4_from_path(path, progress) ? 0 : -1;
}

int vgm_fpga_opl4_rom_loaded(void) { return V_opl4_rom_loaded; }
const char *vgm_fpga_opl4_rom_path(void) { return V_opl4_rom_path; }

void vgm_fpga_stop(void) {
  if (V_hw_opl || V_hw_opl_mix) {
    R_OPL_RUN = 0;
    R_OPL_REG = 0x80000000u;
    V_hw_opl = 0;
    V_hw_opl_mix = 0;
  }
  V_saa_48k = 0;
  V_active = 0;
  V_ended = 0;
  V_paused = 0;
  V_buf = NULL;
  V_len = 0;
  V_pcm = NULL;
  V_pcm_len = 0;
  V_nch = 0;
  has_sn0 = has_sn1 = has_ay0 = has_ay1 = has_opl3 = has_opl3_2 = has_opll = has_ym2612 = has_gb = has_nes = has_scc = has_huc = has_opl4 = has_saa0 = has_saa1 = 0;
  memset(V_vu, 0, sizeof(V_vu));
  memset(V_opl3_vu, 0, sizeof(V_opl3_vu));
  V_last_l = V_last_r = V_peak_l = V_peak_r = 0;
}

int vgm_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  vgm_fpga_stop();
  if (!src || size < 18) { vgm_set_err("VGM: file too small"); return -1; }
  if (size > VGM_RAW_MAX) { vgm_set_err("VGM: over 8 MB"); return -1; }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { vgm_set_err("VGM: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        vgm_set_err("VGM: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  const uint8_t *d = raw;
  uint32_t dlen = size;
  // Transparently inflate gzip-compressed .vgz into upper SDRAM
  if (size >= 18 && raw[0] == 0x1Fu && raw[1] == 0x8Bu) {
    uint8_t *unp = (uint8_t *)VGM_UNP_BASE;
    uint32_t ulen = vgm_inflate_vgz(raw, size, unp, VGM_UNP_CAP);
    if (ulen == 0) { vgm_set_err("VGZ: gzip unpack failed"); return -1; }
    d = unp;
    dlen = ulen;
  }

  if (dlen < 0x40 || memcmp(d, "Vgm ", 4) != 0) {
    vgm_set_err("VGM: bad header");
    return -1;
  }

  uint32_t eof_rel = le32(d + 0x04);
  if (eof_rel && 4u + eof_rel <= dlen) dlen = 4u + eof_rel;
  uint32_t ver = le32(d + 0x08);
  uint32_t gd3_rel = le32(d + 0x14);
  V_total_samples = le32(d + 0x18);
  uint32_t loop_rel = le32(d + 0x1C);
  V_loop_off = (loop_rel && 0x1Cu + loop_rel < dlen) ? (0x1Cu + loop_rel) : 0;

  uint32_t doff = 0x40u;
  if (ver >= 0x150u) {
    uint32_t r = le32(d + 0x34);
    if (r) doff = 0x34u + r;
  }
  if (doff >= dlen) { vgm_set_err("VGM: bad data offset"); return -1; }

  V_title[0] = 0;
  if (gd3_rel) vgm_parse_gd3(d, dlen, 0x14u + gd3_rel);

  // Detect and initialize all sound chips declared in the VGM header
  uint32_t sn_clk = le32(d + 0x0C);
  if (sn_clk) {
    uint16_t tap = (ver >= 0x110u) ? le16(d + 0x28) : 0x0009u;
    uint8_t bits = (ver >= 0x110u) ? d[0x2A] : 16u;
    has_sn0 = 1;
    vgm_sn_init(&V_sn[0], sn_clk & 0x3FFFFFFFu, tap, bits);
    if (sn_clk & 0x40000000u) {
      has_sn1 = 1;
      vgm_sn_init(&V_sn[1], sn_clk & 0x3FFFFFFFu, tap, bits);
    }
  }

  uint32_t opll_clk = le32(d + 0x10);
  if (opll_clk) {
    has_opll = 1;
    vgm_opll_init(&V_opll, &V_opll_chip);
  }

  uint32_t ym2612_clk = (ver >= 0x110u) ? le32(d + 0x2C) : 0;
  if (ym2612_clk) {
    has_ym2612 = 1;
    vgm_ym2612_init(&V_ym2612, ym2612_clk & 0x3FFFFFFFu);
  }

  // YM2203 (OPN, single or dual), YM2608 (OPNA), YM2610 (OPNB): OPN 4-op FM + built-in AY8910 SSG
  if (ver >= 0x151u && !has_ym2612) {
    uint32_t opn_clk = 0;
    uint32_t ssg_clk = 0;
    int dual_opn = 0;
    if (doff >= 0x48u && le32(d + 0x44)) {
      uint32_t raw_clk = le32(d + 0x44);
      dual_opn = (raw_clk & 0x40000000u) != 0;
      opn_clk = raw_clk & 0x3FFFFFFFu;
      ssg_clk = opn_clk >> 1; // YM2203 SSG runs at clk/2
      opn_clk <<= 1;          // scale 3-ch OPN to OPN2 reference
    } else if (doff >= 0x4Cu && le32(d + 0x48)) {
      opn_clk = le32(d + 0x48) & 0x3FFFFFFFu;
      ssg_clk = opn_clk >> 2; // YM2608 SSG runs at clk/4
    } else if (doff >= 0x50u && le32(d + 0x4C)) {
      opn_clk = le32(d + 0x4C) & 0x3FFFFFFFu;
      ssg_clk = opn_clk >> 2; // YM2610 SSG runs at clk/4
    }
    if (opn_clk) {
      has_ym2612 = 1;
      vgm_ym2612_init(&V_ym2612, opn_clk);
      if (!has_ay0 && ssg_clk) {
        has_ay0 = 1;
        vgm_ay_init(&V_ay[0], ssg_clk);
      }
      if (dual_opn && !has_ay1 && ssg_clk) {
        has_ay1 = 1;
        vgm_ay_init(&V_ay[1], ssg_clk);
      }
    }
  }

  // OPL family (YM3812 @0x50, YM3526 @0x54, Y8950 @0x58, YMF262 @0x5C, YMF278B OPL4 @0x60)
  if (ver >= 0x151u) {
    uint32_t opl_clk = 0;
    uint32_t opl4_clk = 0;
    if (doff >= 0x54u) opl_clk |= le32(d + 0x50);
    if (doff >= 0x58u) opl_clk |= le32(d + 0x54);
    if (doff >= 0x5Cu) opl_clk |= le32(d + 0x58);
    if (doff >= 0x60u) opl_clk |= le32(d + 0x5C);
    if (doff >= 0x64u) { opl4_clk = le32(d + 0x60); opl_clk |= opl4_clk; }
    if (opl_clk) {
      has_opl3 = 1;
      fast_opl_reset(&V_opl3);
      if ((opl_clk & 0x40000000u) && !has_opll) {
        has_opl3_2 = 1;
        fast_opl_reset(&V_opll_chip);
      }
    }
    if (opl4_clk) {
      has_opl4 = 1;
      int rom_ok = vgm_load_opl4_rom(progress);
      // Always restore fresh yrw801.rom from immutable cache (previous track's 0x84 blocks may have patched OPL4_ROM_BASE!)
      if (rom_ok) memcpy((void *)OPL4_ROM_BASE, (const void *)OPL4_ROM_CACHE, OPL4_ROM_SIZE);
      else        memset((void *)OPL4_ROM_BASE, 0, OPL4_ROM_SIZE);
      // Always clear full 2 MB Wave RAM so previous track's 0x87 / reg 0x06 data never leaks
      memset((void *)OPL4_RAM_BASE, 0, OPL4_RAM_SIZE);
      opl4_wave_init(&V_opl4, (uint8_t *)OPL4_MEM_BASE, rom_ok);
    }
  }

  if (ver >= 0x151u && doff >= 0x78u) {
    uint32_t ay_clk = le32(d + 0x74);
    if (ay_clk) {
      has_ay0 = 1;
      vgm_ay_init(&V_ay[0], ay_clk & 0x3FFFFFFFu);
      if (ay_clk & 0x40000000u) {
        has_ay1 = 1;
        vgm_ay_init(&V_ay[1], ay_clk & 0x3FFFFFFFu);
      }
    }
  }

  if (ver >= 0x161u && doff >= 0x84u && le32(d + 0x80)) {
    has_gb = 1;
    vgm_gb_init(&V_gb);
  }

  if (ver >= 0x161u && doff >= 0x88u) {
    uint32_t nes_clk = le32(d + 0x84);
    if (nes_clk) {
      has_nes = 1;
      vgm_nes_init(&V_nes, nes_clk & 0x3FFFFFFFu);
    }
  }

  if (ver >= 0x161u && doff >= 0xA0u) {
    uint32_t scc_clk = le32(d + 0x9C);
    if (scc_clk) {
      has_scc = 1;
      vgm_scc_init(&V_scc, scc_clk & 0x3FFFFFFFu);
    }
  }

  if (ver >= 0x161u && doff >= 0xA8u) {
    uint32_t huc_clk = le32(d + 0xA4);
    if (huc_clk) {
      has_huc = 1;
      vgm_huc_init(&V_huc, huc_clk & 0x3FFFFFFFu);
    }
  }

  if (ver >= 0x171u && doff >= 0xCCu) {
    uint32_t saa_clk = le32(d + 0xC8);
    if (saa_clk) {
      has_saa0 = 1;
      saa1099_init(&V_saa[0], saa_clk & 0x3FFFFFFFu, VGM_SR, 2);
      saa1099_clear(&V_saa[0]);
      if (saa_clk & 0x40000000u) {
        has_saa1 = 1;
        saa1099_init(&V_saa[1], saa_clk & 0x3FFFFFFFu, VGM_SR, 2);
        saa1099_clear(&V_saa[1]);
      }
    }
  }

  if (!(has_sn0 || has_ay0 || has_opl3 || has_opll || has_ym2612 || has_gb || has_nes || has_scc || has_huc || has_saa0)) {
    // Identify which unsupported chip is present so the user sees an exact reason
    static const struct { uint8_t off; const char *name; } unsup[] = {
      { 0x30, "VGM: no YM2151" },  { 0x38, "VGM: no SegaPCM" }, { 0x40, "VGM: no RF5C68" },
      { 0x64, "VGM: no YMF271" },  { 0x68, "VGM: no YMZ280B" },
      { 0x6C, "VGM: no RF5C164" }, { 0x70, "VGM: no PWM" },     { 0x88, "VGM: no MultiPCM" },
      { 0x90, "VGM: no OKI6258" }, { 0x98, "VGM: no OKI6295" }, { 0xA0, "VGM: no K054539" },
      { 0xA8, "VGM: no C140" },    { 0xAC, "VGM: no K053260" }, { 0xB0, "VGM: no Pokey" },
      { 0xB4, "VGM: no QSound" },  { 0xC0, "VGM: no WonderSwan" }
    };
    const char *why = "VGM: unsupported chip";
    for (unsigned k = 0; k < sizeof(unsup) / sizeof(unsup[0]); k++) {
      if ((uint32_t)unsup[k].off + 4u <= doff && le32(d + unsup[k].off)) {
        why = unsup[k].name;
        break;
      }
    }
    vgm_set_err(why);
    return -1;
  }

  V_buf = d;
  V_len = dlen;
  V_data_off = doff;
  V_pos = doff;
  V_file_size = size;
  V_played_samples = 0;
  V_wait = 0;
  V_wait_acc = 0;
  V_loops_done = 0;
  V_pcm = NULL;
  V_pcm_len = 0;
  V_pcm_pos = 0;
  V_prev_l = V_prev_r = 0;
  memset(V_scope_ph, 0, sizeof(V_scope_ph));
  memset(V_opl3_vu, 0, sizeof(V_opl3_vu));

  vgm_build_uich_map();
  info_begin();

  V_active = 1;
  V_ended = 0;
  V_paused = 0;
  V_err[0] = 0;

  // Use hardware OPL3 in FPGA:
  //   - V_hw_opl     = pure HW burst mode (0.01 MIPS) for single OPL/OPL2/OPL3/OPLL VGMs
  //   - V_hw_opl_mix = hybrid HW OPL3 FM + SW OPL4 wavetable / other chips
  V_hw_opl = 0;
  V_hw_opl_mix = 0;
  V_fm_used = 0;
  V_saa_48k = 0;
  if (has_saa0 && !(has_sn0 | has_sn1 | has_ay0 | has_ay1 | has_opl3 | has_opl3_2 |
                    has_opll | has_ym2612 | has_gb | has_nes | has_scc | has_huc | has_opl4)) {
    // Pure SAA1099 VGM: render natively at 48 kHz (oversample=1 -> 96 kHz internal, ~17 MIPS)
    // to eliminate 24 kHz aliasing and linear-interpolation artifacts!
    uint32_t saa_clk = le32(d + 0xC8) & 0x3FFFFFFFu;
    V_saa_48k = 1;
    saa1099_init(&V_saa[0], saa_clk, 48000u, 1);
    saa1099_clear(&V_saa[0]);
    if (has_saa1) {
      saa1099_init(&V_saa[1], saa_clk, 48000u, 1);
      saa1099_clear(&V_saa[1]);
    }
  }
  if (R_OPL_MAGIC == OPL3_HW_MAGIC) {
    int other = has_sn0 | has_sn1 | has_ay0 | has_ay1 | has_ym2612 |
                has_gb | has_nes | has_scc | has_huc | has_opl3_2 | has_saa0 | has_saa1;
    if (!other && !has_opl4 && ((has_opl3 && !has_opll) || (has_opll && !has_opl3))) {
      V_hw_opl = 1;
      hw_opl_reset();
      R_OPL_CTL = (uint32_t)V_vol;
      if (has_opll) vgm_opll_init(&V_opll, NULL);
    } else if (has_opl3 && !has_opll) {
      V_hw_opl_mix = 1;
      hw_opl_reset();
      R_OPL_CTL = 64u;
    }
  }

  // Prefill ~42 ms (2048 48kHz samples) so the initial OCP draw never underruns
  for (int b = 0; b < 4 && V_active; b++) {
    if (V_hw_opl) hw_opl_wait_idle();
    vgm_fpga_service();
  }
  return 0;
}

#define VGM_BLK 32

void vgm_fpga_service(void) {
  if (!V_active || V_paused) return;

  if (V_hw_opl) {
    // Capture latest hardware OPL3 sample for OCP meters
    uint32_t smp = R_OPL_SAMPLE;
    int16_t sl = (int16_t)(smp >> 16), sr = (int16_t)(smp & 0xFFFFu);
    V_last_l = sl; V_last_r = sr;
    int32_t al = sl < 0 ? -sl : sl;
    int32_t ar = sr < 0 ? -sr : sr;
    if (al > V_peak_l) V_peak_l = al;
    if (ar > V_peak_r) V_peak_r = ar;

    // Non-blocking: if FPGA is still rendering the previous burst into DAC FIFO, return now!
    if (R_OPL_STAT & 0x10000u) return;

    int free = audio_free();
    if (free < 512) return;
    int budget = (free > 4096) ? 2048 : 1024;
    if (budget > free - 64) budget = free - 64;
    if (budget <= 0) return;

    int guard = 0;
    while (budget > 0 && V_active && guard++ < 512) {
      if (V_wait == 0) {
        hw_opl_wait_idle();
        vgm_step_commands();
        if (!V_active) break;
      }
      if (V_wait == 0) continue;

      // Exact 44,100 Hz VGM -> 48,000 Hz DAC FIFO rational conversion (160 / 147)
      uint32_t max_vgm = ((uint32_t)budget * 60211u) >> 16;
      if (max_vgm < 1u) max_vgm = 1u;
      if (max_vgm > 2048u) max_vgm = 2048u;
      uint32_t take = (V_wait < max_vgm) ? V_wait : max_vgm;
      uint32_t num = V_wait_acc + take * 160u;
      uint32_t n48 = num / 147u;
      V_wait_acc = num - n48 * 147u;
      V_wait -= take;
      V_played_samples += take;

      if (n48 > 0u) {
        hw_opl_wait_idle();
        R_OPL_RUN = n48;
        V_hw_kon_off = 0;
        V_hw_rhy_off = 0;
        audio_note_written((int)n48);
        budget -= (int)n48;
        // Let CPU return to OCP UI while FPGA renders bursts >= 256 samples (~5.3 ms) in parallel
        if (n48 >= 256u) break;
      }
    }
    return;
  }

  if (V_saa_48k) {
    int free = audio_free();
    if (free < 256) return;
    int rem = (free > 4096) ? 1024 : 512;
    if (rem > free - 32) rem = free - 32;
    if (rem <= 0) return;

    int vol = V_vol;
    int32_t pk_l = V_peak_l, pk_r = V_peak_r;
    int16_t last_l = (int16_t)V_last_l, last_r = (int16_t)V_last_r;
    int total_out = 0;
    int32_t bl[VGM_BLK], br[VGM_BLK];

    while (rem > 0 && V_active) {
      if (V_wait == 0) {
        vgm_step_commands();
        if (!V_active) break;
        if (V_wait == 0) continue;
      }
      // Exact 44,100 Hz -> 48,000 Hz rational conversion (160 / 147)
      uint32_t max_n = (uint32_t)(rem < VGM_BLK ? rem : VGM_BLK);
      uint32_t avail48 = (V_wait_acc + V_wait * 160u) / 147u;
      int n;
      if (avail48 == 0u) {
        // Sub-sample wait: consume all remaining VGM ticks into accumulator and step next command
        V_wait_acc += V_wait * 160u;
        V_played_samples += V_wait;
        V_wait = 0;
        continue;
      }
      if (avail48 <= max_n) {
        n = (int)avail48;
        uint32_t num = V_wait_acc + V_wait * 160u;
        V_wait_acc = num - (uint32_t)n * 147u;
        V_played_samples += V_wait;
        V_wait = 0;
      } else {
        n = (int)max_n;
        uint32_t need = (uint32_t)n * 147u;
        uint32_t take = (need > V_wait_acc) ? ((need - V_wait_acc + 159u) / 160u) : 0u;
        if (take > V_wait) take = V_wait;
        V_wait_acc = V_wait_acc + take * 160u - need;
        V_wait -= take;
        V_played_samples += take;
      }

      for (int i = 0; i < n; i++) { bl[i] = 0; br[i] = 0; }
      saa1099_render(&V_saa[0], bl, br, n);
      if (has_saa1) saa1099_render(&V_saa[1], bl, br, n);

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
      rem -= n;
      total_out += n;
    }

    V_peak_l = pk_l; V_peak_r = pk_r;
    V_last_l = last_l; V_last_r = last_r;
    if (total_out > 0) {
      audio_note_written(total_out);
      info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
    }
    return;
  }

  int free = audio_free();
  if (free < 256) return;

  // Fill up to 256 (or 512 when FIFO is half-empty) native 24 kHz frames = 512..1024 48 kHz samples
  int rem = (free > 4096) ? 512 : 256;
  int max_f = (free - 16) >> 1;
  if (rem > max_f) rem = max_f;
  if (rem <= 0) return;

  int vol = V_vol;
  int16_t pl = V_prev_l, pr = V_prev_r;
  int32_t pk_l = V_peak_l, pk_r = V_peak_r;
  int16_t last_l = (int16_t)V_last_l, last_r = (int16_t)V_last_r;
  int total_out = 0;

  int32_t bl[VGM_BLK], br[VGM_BLK];

  while (rem > 0 && V_active) {
    if (V_wait == 0) {
      vgm_step_commands();
      if (!V_active) break;
    }

    int max_n = rem < VGM_BLK ? rem : VGM_BLK;
    int n;
    uint32_t lim_ticks = V_wait;
    uint32_t acc = V_wait_acc;

    // Exact 44100/24000 = 147/80 rational timing across an entire block with ZERO divisions!
    if (lim_ticks >= 60u) {
      n = max_n;
      uint32_t tot = acc + (uint32_t)n * 147u;
      uint32_t adv = (tot * 820u) >> 16;
      if (adv * 80u > tot) adv--;
      V_wait_acc = tot - adv * 80u;
      V_wait -= adv;
      V_played_samples += adv;
    } else {
      uint32_t budget = (lim_ticks + 1u) * 80u - 1u - acc;
      if (budget >= 147u) {
        int fit = (int)((budget * 446u) >> 16);
        if ((uint32_t)fit * 147u > budget) fit--;
        if (fit > max_n) fit = max_n;
        if (fit < 1) fit = 1;
        n = fit;
        uint32_t tot = acc + (uint32_t)n * 147u;
        uint32_t adv = (tot * 820u) >> 16;
        if (adv * 80u > tot) adv--;
        V_wait_acc = tot - adv * 80u;
        V_wait -= adv;
        V_played_samples += adv;
      } else {
        // Command boundary falls inside this single sample (e.g. DAC streaming 0x80..0x8F)
        n = 1;
        acc += 147u;
        uint32_t adv = 0;
        while (acc >= 80u) { acc -= 80u; adv++; }
        V_wait_acc = acc;
        while (adv > 0 && V_active) {
          if (V_wait == 0) {
            vgm_step_commands();
            if (!V_active) break;
          }
          if (V_wait > 0) {
            uint32_t take = V_wait < adv ? V_wait : adv;
            V_wait -= take;
            V_played_samples += take;
            adv -= take;
          }
        }
        if (!V_active) break;
      }
    }

    for (int i = 0; i < n; i++) { bl[i] = 0; br[i] = 0; }

    if (has_opl3) {
      int32_t fm_ml = 256, fm_mr = 256;
      if (has_opl4) opl4_wave_fm_scale(&V_opl4, &fm_ml, &fm_mr);
      if (V_hw_opl_mix) {
        if (V_fm_used && (fm_ml || fm_mr)) {
          hw_opl_wait_idle();
          R_OPL_RUN = 0x10002u; // kick sample 0 (2x 48 kHz = 1x 24 kHz, no_fifo=1)
          for (int i = 0; i < n; i++) {
            (void)R_OPL_STAT;
            (void)R_OPL_STAT;
            for (int w = 0; w < 512 && (R_OPL_STAT & 0x10000u); w++) {}
            uint32_t s = R_OPL_SAMPLE;
            if (i + 1 < n) R_OPL_RUN = 0x10002u; // overlap next HW OPL3 step with CPU mix
            int32_t fl = (int16_t)(s >> 16);
            int32_t fr = (int16_t)(s & 0xFFFFu);
            bl[i] += (fl * fm_ml) >> 8;
            br[i] += (fr * fm_mr) >> 8;
          }
          V_hw_kon_off = 0;
          V_hw_rhy_off = 0;
        } else if (V_fm_used) {
          hw_opl_wait_idle();
          R_OPL_RUN = 0x10000u | (uint32_t)(n << 1);
          V_hw_kon_off = 0;
          V_hw_rhy_off = 0;
        }
      } else {
        fast_opl_render(&V_opl3, bl, br, n);
        if (has_opl4 && (fm_ml != 256 || fm_mr != 256)) {
          for (int i = 0; i < n; i++) {
            bl[i] = (bl[i] * fm_ml) >> 8;
            br[i] = (br[i] * fm_mr) >> 8;
          }
        }
      }
    }
    if (has_opl4)   opl4_wave_render(&V_opl4, bl, br, n);
    if (has_opl3_2) fast_opl_render(&V_opll_chip, bl, br, n);
    if (has_opll)   fast_opl_render(&V_opll_chip, bl, br, n);
    if (has_ay0)    vgm_ay_render(&V_ay[0], bl, br, n);
    if (has_ay1)    vgm_ay_render(&V_ay[1], bl, br, n);
    if (has_scc)    vgm_scc_render(&V_scc, bl, br, n);
    if (has_ym2612) vgm_ym2612_render(&V_ym2612, bl, br, n);
    if (has_sn0)    vgm_sn_render(&V_sn[0], bl, br, n);
    if (has_sn1)    vgm_sn_render(&V_sn[1], bl, br, n);
    if (has_gb)     vgm_gb_render(&V_gb, bl, br, n);
    if (has_nes)    vgm_nes_render(&V_nes, bl, br, n);
    if (has_huc)    vgm_huc_render(&V_huc, bl, br, n);
    if (has_saa0)   saa1099_render(&V_saa[0], bl, br, n);
    if (has_saa1)   saa1099_render(&V_saa[1], bl, br, n);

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

      int32_t al = cl < 0 ? -cl : cl;
      int32_t ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }

    total_out += n << 1;
    rem -= n;
  }

  V_prev_l = pl; V_prev_r = pr;
  V_peak_l = pk_l; V_peak_r = pk_r;
  V_last_l = last_l; V_last_r = last_r;
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
}

int vgm_fpga_active(void) { return V_active; }
int vgm_fpga_finished(void) { return V_ended; }
const char *vgm_fpga_error(void) { return V_err; }
const char *vgm_fpga_title(void) { return V_title; }

int vgm_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!V_active) return 0;
  if (cur) *cur = V_played_samples / VGM_VGM_RATE;
  if (total) *total = V_total_samples ? (V_total_samples / VGM_VGM_RATE) : 0;
  return 2;
}

void vgm_fpga_info(fmt_info_t *o) {
  uint32_t tick60 = V_played_samples / 735u;
  uint32_t tot60 = V_total_samples ? (V_total_samples / 735u) : 64u;
  o->channels = V_nch;
  o->samples = 13;
  o->order = (int)((tick60 >> 6) > 255u ? 255u : (tick60 >> 6));
  o->pattern = (int)((tick60 >> 6) & 0xFFu);
  o->row = (int)(tick60 & 63u);
  o->song_len = (int)(((tot60 + 63u) >> 6) > 255u ? 255u : ((tot60 + 63u) >> 6));
  o->speed = 1;
  o->bpm = 60;
  o->size = V_file_size;
}

static uint8_t vgm_ch_vu(const vgm_uich_t *u) {
  switch (u->kind) {
    case VCH_YM2612: return V_ym2612.ch[u->sub].vu;
    case VCH_SN0:    return V_sn[0].vu[u->sub];
    case VCH_SN1:    return V_sn[1].vu[u->sub];
    case VCH_AY0:    return V_ay[0].vu[u->sub];
    case VCH_AY1:    return V_ay[1].vu[u->sub];
    case VCH_OPL3:   return V_opl3_vu[u->sub];
    case VCH_OPLL:   return V_opll.vu[u->sub];
    case VCH_GB:     return V_gb.vu[u->sub];
    case VCH_NES:    return V_nes.vu[u->sub];
    case VCH_SCC:    return V_scc.vu[u->sub];
    case VCH_HUC:    return V_huc.vu[u->sub];
    case VCH_OPL4:   return V_opl4.ch[u->sub].vu;
    case VCH_SAA0:   return V_saa[0].vu[u->sub];
    case VCH_SAA1:   return V_saa[1].vu[u->sub];
    default:         return 0;
  }
}

void vgm_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  memset(o->vu, 0, sizeof(o->vu));
  for (int i = 0; i < V_nch && i < FMT_CHANNELS; i++) {
    uint8_t v = vgm_ch_vu(&V_uich[i]);
    V_vu[i] = v;
    o->vu[i] = v;
    info_channel(i, v);
  }
  // Gentle decay on OPL3 trigger VU
  for (int c = 0; c < 18; c++) {
    if (V_opl3_vu[c] > 6) V_opl3_vu[c] -= 6;
    else V_opl3_vu[c] = 0;
  }
  o->level_l = V_last_l;
  o->level_r = V_last_r;
  o->peak_l = V_peak_l;
  o->peak_r = V_peak_r;
  o->volume = V_vol;
  o->paused = V_paused;
  V_peak_l = V_peak_r = 0;
}

int vgm_fpga_get_volume(void) { return V_vol; }
int vgm_fpga_set_volume(int v) {
  if (v < 0) v = 0; else if (v > 64) v = 64;
  V_vol = v;
  if (V_hw_opl) R_OPL_CTL = (uint32_t)V_vol;
  return V_vol;
}
int vgm_fpga_pause(int on) {
  if (on < 0) V_paused = !V_paused; else V_paused = on ? 1 : 0;
  if (V_paused) { V_prev_l = V_prev_r = 0; }
  return V_paused;
}

int vgm_fpga_inst_name(int idx1, char *dst, int cap) {
  static const char *const nm[13] = {
    "YM2612 / OPN 4-Op FM",
    "YM2612 FM6 / 8-bit DAC",
    "SN76489 Sega Square",
    "SN76489 Sega Noise",
    "AY-3-8910 / YM2149 PSG",
    "YMF262 OPL3 / OPL2 FM",
    "YM2413 OPLL FM Synth",
    "Game Boy DMG APU",
    "NES RP2A03 APU",
    "Konami K051649 SCC Wave",
    "HuC6280 PC Engine Wave",
    "YMF278B OPL4 Wavetable",
    "Philips SAA1099 (SAASound)"
  };
  if (!dst || cap <= 0 || idx1 < 1 || idx1 > 13) return 0;
  const char *s = nm[idx1 - 1];
  int i = 0;
  for (; s[i] && i < cap - 1; i++) dst[i] = s[i];
  dst[i] = 0;
  return i;
}

int vgm_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!V_active) return 0;
  int n = V_nch < max_ch ? V_nch : max_ch;
  for (int i = 0; i < n; i++) {
    const vgm_uich_t *u = &V_uich[i];
    uint8_t vu = vgm_ch_vu(u);
    uint8_t pan = u->pan;
    if (u->kind == VCH_YM2612) {
      uint8_t p = V_ym2612.ch[u->sub].pan;
      pan = (p == 0x80u) ? 24 : (p == 0x40u) ? 232 : 128;
    } else if (u->kind == VCH_OPL4) {
      uint16_t pl = V_opl4.ch[u->sub].panl, pr = V_opl4.ch[u->sub].panr;
      if (pl > pr) pan = (pl >= 1023u) ? 240 : (uint8_t)(128 + (pl >> 2));
      else if (pr > pl) pan = (pr >= 1023u) ? 16 : (uint8_t)(128 - (pr >> 2));
      else pan = 128;
    } else if (u->kind == VCH_SAA0) {
      pan = V_saa[0].pan[u->sub];
    } else if (u->kind == VCH_SAA1) {
      pan = V_saa[1].pan[u->sub];
    }
    out[i].active = (uint8_t)(vu > 4);
    out[i].pan = pan;
    out[i].vol = (uint8_t)(vu >> 2);
    out[i].ins = u->ins;
    out[i].fx_kind = FMT_FX_NONE;
    out[i].eff = 0;
    out[i].par = 0;
    out[i].pad = 0;
  }
  return n;
}

int vgm_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!V_active || V_paused || ch < 0 || ch >= V_nch || !dst || n <= 0) return 0;
  uint8_t vu = vgm_ch_vu(&V_uich[ch]);
  if (vu <= 4) return 0;
  uint32_t ph = V_scope_ph[ch];
  uint32_t step = 0x05000000u + (uint32_t)ch * 0x00800000u;
  int16_t amp = (int16_t)((int32_t)vu * 96);
  for (int i = 0; i < n; i++) {
    ph += step;
    int32_t t = (int32_t)(ph >> 16) - 32768;
    if (t < 0) t = -t;
    dst[i] = (int16_t)(((t - 16384) * amp) >> 14);
  }
  V_scope_ph[ch] = ph;
  return n;
}
