// DefleMask (.dmf) binary parser -> Furnace fur_song_t (SDRAM-backed, zero-float).
// Supports DefleMask v9..v27 (0x09..0x1B): Genesis, Genesis Ext3, SMS, SMS+OPLL,
// Game Boy, PC Engine, NES, NES+VRC7, NES+FDS, Arcade (YM2151+SegaPCM), Neo Geo, MSX2.
#pragma once
#include <stdint.h>
#include <string.h>
#include "fur_parse.h"

static void dmf_rstr(fur_rd_t *r, char *dst, int cap) {
  uint8_t n = fur_rc(r);
  int o = 0;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t c = fur_rc(r);
    if (dst && o < cap - 1) dst[o++] = (c >= 0x20u && c < 0x7Fu) ? (char)c : ' ';
  }
  if (dst) {
    while (o > 0 && dst[o - 1] == ' ') o--;
    dst[o] = 0;
  }
}

static void dmf_add_chip(fur_song_t *s, uint16_t sys_id, uint8_t kind, uint8_t nch,
                         uint32_t clk, uint8_t is_ext, uint8_t chip_sub) {
  if (s->nchips >= FUR_MAX_CHIPS) return;
  fur_chip_t *c = &s->chips[s->nchips];
  memset(c, 0, sizeof(*c));
  c->sys_id = sys_id;
  c->kind = kind;
  c->nch = nch;
  c->ch_base = s->nch;
  c->clock = clk;
  c->is_ext = is_ext;
  c->chip_sub = chip_sub;
  for (uint8_t k = 0; k < nch && s->nch < FUR_MAX_CH; k++) {
    s->ch_chip[s->nch] = s->nchips;
    s->ch_sub[s->nch] = k;
    s->nch++;
  }
  s->nchips++;
}

static void dmf_read_macro(fur_rd_t *r, uint8_t ver, fur_macro_t *m, fur_arena_t *a) {
  uint8_t len = fur_rc(r);
  m->len = len;
  m->loop = 0xFF;
  m->rel = 0xFF;
  m->mode = 0;
  m->type = 0;
  m->delay = 0;
  m->speed = 1;
  m->val = NULL;
  if (len == 0) return;
  int32_t *vals = (int32_t *)fur_arena_alloc(a, (uint32_t)(len + 1u) * sizeof(int32_t));
  for (uint8_t j = 0; j < len; j++) {
    int32_t v = (ver < 0x0Eu) ? (int32_t)(int8_t)fur_rc(r) : (int32_t)fur_ri(r);
    if (vals) vals[j] = v;
  }
  uint8_t loop = fur_rc(r);
  m->loop = loop;
  m->val = vals;
}

static uint8_t dmf_note_to_fur(int16_t note, int16_t oct) {
  if (note == 100) return FUR_NOTE_OFF;
  if (note == 101) return FUR_NOTE_REL;
  if (note == 102) return FUR_NOTE_MACRO_REL;
  if (note == 0 && oct == 0) return FUR_NOTE_NONE;
  if (note == 0 && oct != 0) { note = 12; oct--; }
  int seek = (int)note + (int)(int8_t)oct * 12 + 60;
  if (seek < 0 || seek >= 180) return FUR_NOTE_NONE;
  return (uint8_t)seek;
}

static int dmf_parse_song(const uint8_t *buf, uint32_t len, fur_song_t *s, fur_arena_t *a) {
  static const uint32_t dmf_sr_tab[6] = { 4000u, 8000u, 11025u, 16000u, 22050u, 32000u };
  static const uint8_t  dmf_pitch_num[11] = { 1, 1, 1, 1, 1, 1, 2, 3, 4, 5, 6 };
  static const uint8_t  dmf_pitch_den[11] = { 6, 5, 4, 3, 2, 1, 1, 1, 1, 1, 1 };

  memset(s, 0, sizeof(*s));
  if (!buf || len < 24u || memcmp(buf, ".DelekDefleMask.", 16) != 0) return -1;

  fur_rd_t r = { buf, len, 16u };
  uint8_t ver = fur_rc(&r);
  if (ver < 0x09u || ver > 0x1Bu) return -2;
  uint8_t sys = fur_rc(&r);
  s->version = ver;
  s->tuning_x100 = 44000u;
  s->vtempo_n = 150u;
  s->vtempo_d = 150u;
  s->linear_pitch = 1u;

  // Map DefleMask system byte to Furnace chip definitions
  int file_nch = 0;
  const char *sname = "DefleMask";
  switch (sys) {
    case 0x02u: // Sega Genesis (YM2612 + SN76489)
      dmf_add_chip(s, 0x83, FCHIP_YM2612, 6, 7670454u, 0, 0);
      dmf_add_chip(s, 0x03, FCHIP_SN,     4, 3579545u, 0, 0);
      file_nch = 10; sname = "Genesis DMF"; break;
    case 0x42u: // Sega Genesis Ext Ch3
      dmf_add_chip(s, 0xA0, FCHIP_YM2612, 9, 7670454u, 1, 0);
      dmf_add_chip(s, 0x03, FCHIP_SN,     4, 3579545u, 0, 0);
      file_nch = 13; sname = "Genesis Ext DMF"; break;
    case 0x03u: // Sega Master System (SN76489)
      dmf_add_chip(s, 0x03, FCHIP_SN,     4, 3579545u, 0, 0);
      file_nch = 4; sname = "SMS DMF"; break;
    case 0x43u: // SMS + OPLL FM
      dmf_add_chip(s, 0x03, FCHIP_SN,     4, 3579545u, 0, 0);
      dmf_add_chip(s, 0x89, FCHIP_OPLL,   9, 3579545u, 0, 0);
      file_nch = 13; sname = "SMS+OPLL DMF"; break;
    case 0x04u: // Game Boy DMG
      dmf_add_chip(s, 0x04, FCHIP_GB,     4, 4194304u, 0, 0);
      file_nch = 4; sname = "Game Boy DMF"; break;
    case 0x05u: // PC Engine HuC6280
      dmf_add_chip(s, 0x05, FCHIP_PCE,    6, 3579545u, 0, 0);
      file_nch = 6; sname = "PC Engine DMF"; break;
    case 0x06u: // NES RP2A03
      dmf_add_chip(s, 0x06, FCHIP_NES,    5, 1789773u, 0, 0);
      file_nch = 5; sname = "NES DMF"; break;
    case 0x46u: // NES + VRC7
      dmf_add_chip(s, 0x06, FCHIP_NES,    5, 1789773u, 0, 0);
      dmf_add_chip(s, 0x9D, FCHIP_OPLL,   6, 3579545u, 0, 0);
      file_nch = 11; sname = "NES+VRC7 DMF"; break;
    case 0x86u: // NES + FDS
      dmf_add_chip(s, 0x06, FCHIP_NES,    5, 1789773u, 0, 0);
      dmf_add_chip(s, 0x05, FCHIP_PCE,    1, 3579545u, 0, 0);
      file_nch = 6; sname = "FDS DMF"; break;
    case 0x08u: // Arcade (YM2151 8ch -> 6+2 OPN2 + 5 SegaPCM)
      dmf_add_chip(s, 0x83, FCHIP_YM2612, 6, 7159090u, 0, 0);
      dmf_add_chip(s, 0x83, FCHIP_YM2612, 2, 7159090u, 0, 0);
      dmf_add_chip(s, 0xC0, FCHIP_PCM,    5, 31250u,   0, 0);
      file_nch = 13; sname = "Arcade DMF"; break;
    case 0x09u: // Neo Geo (YM2610 13ch)
      dmf_add_chip(s, 0xA5, FCHIP_YM2610, 13, 8000000u, 0, 0);
      file_nch = 13; sname = "Neo Geo DMF"; break;
    case 0x49u: // Neo Geo Ext Ch2 (16ch)
      dmf_add_chip(s, 0xA6, FCHIP_YM2610, 16, 8000000u, 1, 0);
      file_nch = 16; sname = "Neo Geo Ext DMF"; break;
    case 0x0Au: // MSX2 (AY + SCC)
      dmf_add_chip(s, 0x80, FCHIP_AY,     3, 1789773u, 0, 1);
      dmf_add_chip(s, 0xA1, FCHIP_SCC,    5, 1789773u, 0, 0);
      file_nch = 8; sname = "MSX2+SCC DMF"; break;
    case 0x07u:
    case 0x47u: // C64 SID (3ch fallback via AY)
      dmf_add_chip(s, 0x80, FCHIP_AY,     3, 1789773u, 0, 0);
      file_nch = 3; sname = "C64 DMF"; break;
    default:
      return -7; // unsupported system
  }
  s->file_nch = (uint8_t)file_nch;
  {
    int i = 0;
    for (; sname[i] && i < (int)sizeof(s->sys_name) - 1; i++) s->sys_name[i] = sname[i];
    s->sys_name[i] = 0;
  }

  // Metadata
  dmf_rstr(&r, s->title, (int)sizeof(s->title));
  dmf_rstr(&r, s->author, (int)sizeof(s->author));
  if (ver > 0x0Cu) { (void)fur_rc(&r); (void)fur_rc(&r); } // highlight A/B

  // Timing
  uint8_t time_base = fur_rc(&r);
  uint8_t spd1 = fur_rc(&r);
  uint8_t spd2 = fur_rc(&r);
  uint8_t ntsc = fur_rc(&r);
  uint8_t custom_hz_on = fur_rc(&r);
  uint32_t hz = ntsc ? 60u : 50u;
  if (ver > 0x0Au) {
    uint8_t c0 = fur_rc(&r), c1 = fur_rc(&r), c2 = fur_rc(&r);
    if (custom_hz_on) {
      uint32_t v = 0;
      if (c0 >= '0' && c0 <= '9') v = v * 10u + (uint32_t)(c0 - '0');
      if (c1 >= '0' && c1 <= '9') v = v * 10u + (uint32_t)(c1 - '0');
      if (c2 >= '0' && c2 <= '9') v = v * 10u + (uint32_t)(c2 - '0');
      if (v >= 10u && v <= 999u) hz = v;
    }
  }
  s->hz_x100 = hz * 100u;
  s->time_base = time_base;
  s->speed_len = 2;
  s->speeds[0] = (uint16_t)((spd1 ? spd1 : 1u) * (time_base + 1u));
  s->speeds[1] = (uint16_t)((spd2 ? spd2 : 1u) * (time_base + 1u));

  uint32_t pat_len = (ver > 0x17u) ? fur_ri(&r) : (uint32_t)fur_rc(&r);
  uint8_t ord_len = fur_rc(&r);
  if (ver < 20u) (void)fur_rc(&r); // arp_tick_speed
  if (pat_len == 0 || pat_len > FUR_MAX_ROWS || ord_len == 0 || ord_len > 128u) return -3;
  s->pat_len = (uint16_t)pat_len;
  s->orders_len = ord_len;

  // Pattern Matrix (channel-major)
  for (int ch = 0; ch < file_nch; ch++) {
    for (int j = 0; j < (int)ord_len; j++) {
      uint8_t pat_idx = fur_rc(&r);
      if (ch < FUR_MAX_CH && j < FUR_MAX_ORDERS) s->orders[ch][j] = pat_idx;
      if (ver > 0x18u) dmf_rstr(&r, NULL, 0); // DefleMask 1.1+ pattern name
    }
  }

  // Instruments
  uint8_t nins = fur_rc(&r);
  s->nins = nins;
  int is_opll_sys = (sys == 0x43u || sys == 0x46u);
  int is_c64_sys  = (sys == 0x07u || sys == 0x47u);
  int is_gb_sys   = (sys == 0x04u);
  int is_neo_sys  = (sys == 0x09u || sys == 0x49u);

  for (int i = 0; i < (int)nins; i++) {
    fur_inst_t *ins = (fur_inst_t *)fur_arena_zalloc(a, sizeof(fur_inst_t));
    if (!ins) return -4;
    ins->init_sample = -1;
    ins->init_wave = -1;
    dmf_rstr(&r, ins->name, (int)sizeof(ins->name));
    uint8_t mode = (ver < 0x0Bu) ? 1u : fur_rc(&r);
    ins->type = mode ? 1u : 0u;
    if (is_gb_sys) ins->type = 2u;
    else if (sys == 0x05u) ins->type = 5u; // PCE
    else if (is_opll_sys && mode) ins->type = 13u; // OPLL

    if (mode) { // FM instrument
      ins->fm.alg = fur_rc(&r);
      if (ver < 0x13u) (void)fur_rc(&r);
      ins->fm.fb = fur_rc(&r);
      if (ver < 0x13u) (void)fur_rc(&r);
      ins->fm.fms = fur_rc(&r);
      if (ver < 0x13u) { (void)fur_rc(&r); (void)fur_rc(&r); }
      ins->fm.ops = 4;
      ins->fm.ams = fur_rc(&r);

      for (int op = 0; op < 4; op++) {
        fur_fm_op_t *o = &ins->fm.op[op];
        o->enabled = 1;
        o->am = fur_rc(&r);
        o->ar = fur_rc(&r);
        if (is_opll_sys) o->ar &= 15u;
        if (ver < 0x13u) (void)fur_rc(&r); // dam
        o->dr = fur_rc(&r);
        if (is_opll_sys) o->dr &= 15u;
        if (ver < 0x13u) {
          (void)fur_rc(&r); // dvb
          o->egt = fur_rc(&r);
          o->ksl = fur_rc(&r);
          if (ver < 0x11u) o->ksr = fur_rc(&r);
        }
        o->mult = fur_rc(&r);
        o->rr   = fur_rc(&r);
        o->sl   = fur_rc(&r);
        if (ver < 0x13u) o->sus = fur_rc(&r);
        o->tl   = fur_rc(&r);
        if (ver < 0x13u) {
          o->vib = fur_rc(&r);
          o->ws  = fur_rc(&r);
        } else {
          uint8_t b = fur_rc(&r);
          if (is_opll_sys) { if (op == 0) ins->fm.opll_preset = b; }
          else o->dt2 = b;
        }
        if (is_opll_sys) {
          o->ksr = fur_rc(&r);
          o->vib = fur_rc(&r);
          o->ksl = fur_rc(&r);
          o->ssg = fur_rc(&r);
        } else {
          o->rs  = fur_rc(&r);
          o->dt  = fur_rc(&r);
          o->d2r = fur_rc(&r);
          o->ssg = fur_rc(&r);
        }
      }
    } else { // STD instrument (PSG / GB / PCE / NES / SCC / C64)
      if (!is_gb_sys || ver < 0x12u) {
        dmf_read_macro(&r, ver, &ins->mac[FMAC_VOL], a);
      }
      dmf_read_macro(&r, ver, &ins->mac[FMAC_ARP], a);
      uint8_t arp_mode = (ver > 0x0Fu) ? fur_rc(&r) : 0u;
      if (ins->mac[FMAC_ARP].val && ins->mac[FMAC_ARP].len > 0) {
        if (!arp_mode) {
          for (uint16_t j = 0; j < ins->mac[FMAC_ARP].len; j++) ins->mac[FMAC_ARP].val[j] -= 12;
        } else {
          for (uint16_t j = 0; j < ins->mac[FMAC_ARP].len; j++) ins->mac[FMAC_ARP].val[j] ^= 0x40000000;
          if (ins->mac[FMAC_ARP].loop == 0xFF && ins->mac[FMAC_ARP].len < 255) {
            ins->mac[FMAC_ARP].val[ins->mac[FMAC_ARP].len++] = 0;
          }
        }
      }
      dmf_read_macro(&r, ver, &ins->mac[FMAC_DUTY], a);
      dmf_read_macro(&r, ver, &ins->mac[FMAC_WAVE], a);
      if (is_neo_sys && ins->mac[FMAC_WAVE].val) {
        for (uint16_t j = 0; j < ins->mac[FMAC_WAVE].len; j++) ins->mac[FMAC_WAVE].val[j]++;
      }
      if (is_c64_sys) {
        // Skip C64 hardware parameters (19 bytes for v>=17, 22 bytes for v<17)
        fur_skip(&r, (ver < 0x11u) ? 22u : 19u);
      }
      if (is_gb_sys && ver >= 0x12u) {
        ins->gb_vol = fur_rc(&r);
        ins->gb_dir = fur_rc(&r);
        ins->gb_len = fur_rc(&r);
        uint8_t slen = fur_rc(&r);
        ins->gb_sound_len = (slen >= 64u) ? 255u : slen;
      } else if (is_gb_sys) {
        ins->gb_flags = 1u; // soft env
        ins->gb_vol = 15u;
        ins->gb_sound_len = 255u;
      }
    }
    if (i < FUR_MAX_INS) s->ins[i] = ins;
  }

  // Wavetables
  if (ver > 0x0Bu) {
    uint8_t nwaves = fur_rc(&r);
    s->nwaves = nwaves < FUR_MAX_WAVES ? nwaves : FUR_MAX_WAVES;
    uint16_t wmax = 31u;
    if (is_gb_sys) wmax = 15u;
    else if (sys == 0x86u) wmax = 63u;
    else if (sys == 0x0Au) wmax = 255u;
    for (int i = 0; i < (int)nwaves; i++) {
      uint32_t wlen = fur_ri(&r);
      if (wlen > 256u) return -5;
      fur_wave_t *w = (i < FUR_MAX_WAVES) ? (fur_wave_t *)fur_arena_zalloc(a, sizeof(fur_wave_t)) : NULL;
      uint8_t *wdat = (w && wlen > 0) ? (uint8_t *)fur_arena_alloc(a, wlen) : NULL;
      for (uint32_t j = 0; j < wlen; j++) {
        uint32_t v = (ver < 0x0Eu) ? (uint32_t)fur_rc(&r) : fur_ri(&r);
        v &= wmax;
        if (sys == 0x86u && ver < 0x1Au) v = (v * 4u) & 63u;
        if (wdat) wdat[j] = (uint8_t)v;
      }
      if (w) {
        w->width = (uint16_t)wlen;
        w->height = wmax;
        w->data = wdat;
        s->waves[i] = w;
      }
    }
  }

  // Patterns (channel-major, order-major)
  for (int ch = 0; ch < file_nch; ch++) {
    uint8_t ecols = (ver < 0x0Au) ? 1u : fur_rc(&r);
    if (ecols < 1u || ecols > 8u) return -6;
    if (ch < FUR_MAX_CH) s->eff_cols[ch] = (ecols <= FUR_MAX_FX) ? ecols : FUR_MAX_FX;

    for (int j = 0; j < (int)ord_len; j++) {
      uint8_t pid = (ch < FUR_MAX_CH && j < FUR_MAX_ORDERS) ? s->orders[ch][j] : 0u;
      fur_cell_t *pat = NULL;
      if (ch < FUR_MAX_CH) {
        if (!s->pats[ch][pid]) {
          pat = (fur_cell_t *)fur_arena_alloc(a, (uint32_t)pat_len * sizeof(fur_cell_t));
          s->pats[ch][pid] = pat;
        } else {
          pat = s->pats[ch][pid];
        }
      }
      for (uint32_t row = 0; row < pat_len; row++) {
        int16_t note = (int16_t)fur_rs(&r);
        int16_t oct  = (int16_t)fur_rs(&r);
        if (sys == 0x03u && ver < 0x0Eu && oct > 0) oct--;
        else if (sys == 0x02u && ver < 0x0Eu && oct > 0 && ch > 5) oct--;
        else if (sys == 0x0Au && oct > 0 && ch < 3) oct++;
        if (ver < 0x12u && is_gb_sys && ch == 3 && oct > 0) oct -= 2;

        int16_t vol = (int16_t)fur_rs(&r);
        if (ver < 0x0Au && vol >= 0) vol >>= (ch > 5 ? 4 : 1);
        if (ver < 0x12u && is_gb_sys && ch == 2 && vol > 0) vol = (int16_t)((vol & 3) * 5);

        fur_cell_t cell;
        cell.note = dmf_note_to_fur(note, oct);
        cell.vol  = (vol < 0) ? 255u : (uint8_t)(vol > 127 ? 127 : vol);
        cell.nfx  = 0;
        for (int e = 0; e < (int)ecols; e++) {
          int16_t fx = (int16_t)fur_rs(&r);
          int16_t fv = (int16_t)fur_rs(&r);
          if (fx >= 0 && cell.nfx < FUR_MAX_FX) {
            uint8_t fxb = (uint8_t)fx;
            uint8_t fvb = (fv < 0) ? 0u : (uint8_t)fv;
            if ((fxb == 0x09u || fxb == 0x0Fu) && fv >= 0) {
              uint32_t sv = (uint32_t)fvb * (uint32_t)(time_base + 1u);
              if (sv < 1u) sv = 1u; else if (sv > 255u) sv = 255u;
              fvb = (uint8_t)sv;
            }
            cell.fx[cell.nfx]  = fxb;
            cell.val[cell.nfx] = fvb;
            cell.nfx++;
          }
        }
        int16_t ins_v = (int16_t)fur_rs(&r);
        cell.ins = (ins_v < 0) ? 255u : (uint8_t)ins_v;

        // MSX2: instruments used on SCC channels (ch >= 3) are SCC type
        if (sys == 0x0Au && ch >= 3 && ins_v >= 0 && ins_v < (int16_t)s->nins && s->ins[ins_v]) {
          s->ins[ins_v]->type = 8u;
        }
        if (pat) pat[row] = cell;
      }
    }
  }

  // MSX2 AY instruments: move duty macro to wave (+1)
  if (sys == 0x0Au) {
    for (int i = 0; i < (int)s->nins; i++) {
      fur_inst_t *ins = s->ins[i];
      if (ins && ins->type == 0u && ins->mac[FMAC_DUTY].len > 0) {
        ins->mac[FMAC_WAVE] = ins->mac[FMAC_DUTY];
        if (ins->mac[FMAC_WAVE].val) {
          for (uint16_t j = 0; j < ins->mac[FMAC_WAVE].len; j++) ins->mac[FMAC_WAVE].val[j]++;
        }
        ins->mac[FMAC_DUTY].len = 0;
      }
    }
  }

  // Samples
  if (fur_avail(&r, 1)) {
    uint8_t nsmp = fur_rc(&r);
    if (ver < 0x0Bu && nsmp > 0) (void)fur_rc(&r);
    s->nsamples = nsmp < FUR_MAX_SAMPLES ? nsmp : FUR_MAX_SAMPLES;
    for (int i = 0; i < (int)nsmp; i++) {
      uint32_t slen = fur_ri(&r);
      if (slen > (1u << 22)) break;
      if (ver > 0x16u) dmf_rstr(&r, NULL, 0); // sample name
      uint32_t rate = 22050u;
      uint8_t pitch = 5u, svol = 50u;
      if (ver >= 0x0Bu) {
        uint8_t ri = fur_rc(&r);
        rate = dmf_sr_tab[ri <= 5u ? ri : 4u];
        pitch = fur_rc(&r); if (pitch > 10u) pitch = 5u;
        svol = fur_rc(&r);
      }
      uint8_t depth = (ver > 0x15u) ? fur_rc(&r) : 16u;
      if (depth != 8u && depth != 16u) depth = 16u;
      uint32_t cut_s = 0, cut_e = slen;
      if (ver >= 0x1Bu) {
        cut_s = fur_ri(&r);
        cut_e = fur_ri(&r);
      }
      uint32_t raw_bytes = (ver < 0x0Bu) ? slen : (slen * 2u);
      uint32_t src_pos = r.pos;
      if (!fur_avail(&r, raw_bytes)) break;
      fur_skip(&r, raw_bytes);

      if (i < FUR_MAX_SAMPLES) {
        fur_sample_t *sm = (fur_sample_t *)fur_arena_zalloc(a, sizeof(fur_sample_t));
        if (!sm) break;
        uint32_t count = (ver < 0x0Bu) ? (slen / 2u) : slen;
        uint32_t eff_rate = (rate * dmf_pitch_num[pitch]) / dmf_pitch_den[pitch];
        if (eff_rate < 2000u) eff_rate = 2000u;
        sm->c4_rate = eff_rate;
        sm->loop_start = -1;
        sm->loop_end = -1;
        sm->depth = 16u; // store normalized signed 16-bit PCM in arena

        // Apply cut range (scaled to un-resampled index)
        uint32_t cs = (cut_s * dmf_pitch_num[pitch]) / dmf_pitch_den[pitch];
        uint32_t ce = (cut_e * dmf_pitch_num[pitch]) / dmf_pitch_den[pitch];
        if (ver < 0x1Bu || ce > count || cs >= ce) { cs = 0; ce = count; }
        uint32_t out_n = ce - cs;
        if (out_n > 0) {
          int16_t *pcm = (int16_t *)fur_arena_alloc(a, out_n * sizeof(int16_t));
          if (pcm) {
            const uint8_t *sp = buf + src_pos;
            int32_t gain = (int32_t)svol; // 50 = 1.0x
            for (uint32_t k = 0; k < out_n; k++) {
              int16_t v = fur_s16(sp + (cs + k) * 2u);
              int32_t s32 = (depth == 8u) ? (((int32_t)(uint8_t)v - 128) << 8) : (int32_t)v;
              s32 = (s32 * gain) / 50;
              if (s32 > 32767) s32 = 32767; else if (s32 < -32768) s32 = -32768;
              pcm[k] = (int16_t)s32;
            }
            sm->len = out_n;
            sm->raw = (const uint8_t *)pcm;
          }
        }
        s->samples[i] = sm;
      }
    }
  }
  return 0;
}
