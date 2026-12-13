// Pure-integer block-rendered Yamaha YMF278B (OPL4) 24-channel wavetable synthesizer
// Bit-accurate header parsing, 8/12/16-bit PCM decoding, pitch, panning, and ADSR from opl4.v.
#include <string.h>
#include "opl4_wave.h"

#define OPL4_SR 24000u

// 64-entry exact 2^(-x/64) * 4096 table (0.375 dB per attenuation step, 6 dB per 16 steps -> shift by >> 6)
// Wait: on YMF278B (opl4.v line 982), sh = lenv[9:6] (64 steps = 1 octave = 6 dB, 0.09375 dB/step)!
static const uint16_t opl4_pow64[64] = {
  4096, 4052, 4008, 3965, 3922, 3880, 3838, 3797,
  3756, 3715, 3675, 3636, 3597, 3558, 3520, 3482,
  3444, 3407, 3370, 3334, 3298, 3263, 3228, 3193,
  3158, 3124, 3091, 3057, 3025, 2992, 2960, 2928,
  2896, 2865, 2834, 2804, 2774, 2744, 2714, 2685,
  2656, 2627, 2599, 2571, 2543, 2516, 2489, 2462,
  2435, 2409, 2383, 2358, 2332, 2307, 2282, 2258,
  2233, 2209, 2186, 2162, 2139, 2116, 2093, 2070
};

// YMF278B mix scale (regs 0xF8/0xF9: 0=0dB .. 6=-18dB, 7=mute) in Q8 (0..256)
static const uint16_t opl4_mix8[8] = { 256, 181, 128, 91, 64, 45, 32, 0 };

// Envelope Q16 attenuation increment per 24 kHz sample for effective rate 0..63
// (YMF278B EG runs on 10-bit 0..1023 scale at 44.1 kHz; scaled by 44100/24000 = 1.8375)
static const int32_t opl4_dec_24k[64] = {
       0,      0,      0,      0,
      58,     73,     87,    102,
     116,    146,    175,    204,
     233,    291,    350,    408,
     466,    583,    699,    816,
     932,   1166,   1399,   1632,
    1865,   2331,   2798,   3264,
    3730,   4663,   5595,   6528,
    7460,   9325,  11191,  13056,
   14921,  18651,  22382,  26112,
   29842,  37303,  44763,  52224,
   59684,  74605,  89526, 104448,
  119369, 149211, 179053, 208896,
  238738, 298422, 358107, 417792,
  477476, 596845, 716214, 835584,
  954953,1193691,1432429,2097152
};

// Attack Q16 multiplicative factor per 24 kHz sample for effective rate 0..63
static const int32_t opl4_atk_24k[64] = {
       0,      0,      0,      0,
      15,     19,     23,     27,
      30,     38,     46,     53,
      61,     76,     92,    107,
     122,    153,    183,    214,
     244,    305,    366,    427,
     488,    610,    732,    854,
     976,   1220,   1464,   1708,
    1952,   2440,   2928,   3416,
    3904,   4880,   5856,   6832,
    7808,   9760,  11712,  13664,
   15616,  19520,  23424,  27328,
   31232,  37000,  43000,  50000,
   58000,  65536,  65536,  65536,
   65536,  65536,  65536,  65536,
   65536,  65536,  65536,  65536
};

static inline int32_t opl4_att_lin(uint32_t att) {
  if (att >= 768u) return 0;
  uint32_t sh = att >> 6;
  return (sh >= 12u) ? 0 : (int32_t)(opl4_pow64[att & 63u] >> sh);
}

static inline int opl4_effrate(int raw, int corr) {
  if (raw == 0) return 0;
  if (raw == 15) return 63;
  int r = (raw << 2) + corr;
  if (r < 0) return 0;
  if (r > 63) return 63;
  return r;
}

static void opl4_update_ch(opl4_wave_t *w, int c) {
  opl4_ch_t *ch = &w->ch[c];
  uint8_t r20 = w->regs[0x20 + c];
  uint8_t r38 = w->regs[0x38 + c];
  uint8_t r50 = w->regs[0x50 + c];
  uint8_t r68 = w->regs[0x68 + c];
  uint8_t r98 = w->regs[0x98 + c];
  uint8_t rb0 = w->regs[0xB0 + c];
  uint8_t rc8 = w->regs[0xC8 + c];

  // Signed 4-bit octave (-8..+7) and 10-bit F-number
  int oct = (int)(r38 >> 4);
  if (oct >= 8) oct -= 16;
  uint32_t fnum = (((uint32_t)(r38 & 7u)) << 7) | (r20 >> 1);
  int sh = oct + 5; // ((1024 + fnum) << (oct + 7)) >> 2
  uint32_t step44 = (sh >= 0) ? ((1024u + fnum) << sh) : ((1024u + fnum) >> (-sh));
  // Convert Q16 step from 44,100 Hz to 24,000 Hz (* 147 / 80)
  ch->step = (uint32_t)(((uint64_t)step44 * 147ull) / 80ull);

  // Target total level (7-bit 0..127 -> Q10)
  ch->tl_tgt = (int32_t)(r50 >> 1) << 10;
  if (r50 & 1u) ch->tl_cur = ch->tl_tgt; // LD (level direct)

  // Stereo panpot (signed 4-bit -8..+7)
  int pan = (int)(r68 & 0x0Fu);
  if (pan >= 8) pan -= 16;
  if (pan == -8) {
    ch->panl = 1023; ch->panr = 1023;
  } else if (pan >= 0) {
    ch->panl = (pan == 7) ? 1023u : (uint16_t)(pan << 5);
    ch->panr = 0;
  } else {
    ch->panl = 0;
    ch->panr = (pan == -7) ? 1023u : (uint16_t)((-pan) << 5);
  }

  ch->damp = (r68 & 0x40u) != 0;
  ch->reverb = (r38 & 0x08u) != 0;

  // Rate correction
  int rc = (int)(rc8 >> 4);
  int corr = (rc == 15) ? 0 : (((oct + rc) << 1) + (int)((fnum >> 9) & 1u));

  int ar = opl4_effrate((int)(r98 >> 4), corr);
  ch->atk_step = opl4_atk_24k[ar];

  if (ch->damp) {
    ch->d1_step  = opl4_dec_24k[48];
    ch->d2_step  = opl4_dec_24k[63];
    ch->rel_step = opl4_dec_24k[63];
    ch->sl_eg    = 0x080 << 16;
  } else {
    int dr = opl4_effrate((int)(r98 & 15u), corr);
    int sr = opl4_effrate((int)(rb0 & 15u), corr);
    int rr = opl4_effrate((int)(rc8 & 15u), corr);
    int sl = (int)(rb0 >> 4);
    int sl5 = sl | ((sl + 1) & 16);
    ch->d1_step  = opl4_dec_24k[dr];
    ch->d2_step  = opl4_dec_24k[sr];
    ch->rel_step = opl4_dec_24k[rr];
    ch->sl_eg    = (sl5 << 5) << 16;
  }
}

static void opl4_load_header(opl4_wave_t *w, int c, uint16_t wav) {
  if (!w->mem) return;
  uint8_t r2 = w->regs[0x02];
  uint32_t tbl = (r2 >> 2) & 7u;
  uint32_t addr = (wav >= 384u && tbl != 0u)
                    ? ((tbl << 19) + (uint32_t)(wav - 384u) * 12u)
                    : ((uint32_t)wav * 12u);
  addr &= 0x3FFFFFu;
  if (addr + 12u > 0x400000u) return;

  const uint8_t *h = w->mem + addr;
  opl4_ch_t *ch = &w->ch[c];
  ch->fmt    = (h[0] >> 6) & 3u;
  ch->base   = (((uint32_t)h[0] & 0x3Fu) << 16) | ((uint32_t)h[1] << 8) | (uint32_t)h[2];
  uint32_t loop_n = ((uint32_t)h[3] << 8) | (uint32_t)h[4];
  uint16_t hdr_end = ((uint16_t)h[5] << 8) | (uint16_t)h[6];
  uint32_t end_n = (uint32_t)(uint16_t)(0u - hdr_end);
  if (end_n == 0u) end_n = 65535u;
  // Clamp end_n so PCM reads never exceed the 4 MB OPL4 memory window
  uint32_t avail = (ch->base < 0x400000u) ? (0x400000u - ch->base) : 0u;
  uint32_t max_n = (ch->fmt == 0u) ? avail : (ch->fmt == 2u) ? (avail >> 1) : ((avail / 3u) << 1);
  if (end_n > max_n) end_n = max_n;
  if (end_n > 65535u) end_n = 65535u;
  if (loop_n >= end_n) loop_n = (end_n > 0u) ? (end_n - 1u) : 0u;
  ch->loop_q16 = loop_n << 16;
  ch->end_q16  = end_n << 16;
  ch->span_q16 = (ch->end_q16 > ch->loop_q16) ? (ch->end_q16 - ch->loop_q16) : 0u;

  // Header bytes 7..11 populate channel EG/LFO registers (opl4.v lines 449-453)
  w->regs[0x80 + c] = h[7];
  w->regs[0x98 + c] = h[8];
  w->regs[0xB0 + c] = h[9];
  w->regs[0xC8 + c] = h[10];
  w->regs[0xE0 + c] = h[11];

  ch->eg = 1023 << 16;
  opl4_update_ch(w, c);
}

void opl4_wave_fm_scale(const opl4_wave_t *w, int32_t *ml, int32_t *mr) {
  *ml = (int32_t)opl4_mix8[w->mix_fm_l & 7u];
  *mr = (int32_t)opl4_mix8[w->mix_fm_r & 7u];
}

void opl4_wave_init(opl4_wave_t *w, uint8_t *mem4mb, int rom_ok) {
  memset(w, 0, sizeof(*w));
  w->mem = mem4mb;
  w->rom_ok = (uint8_t)(rom_ok ? 1 : 0);
  w->regs[0xF8] = 0x1Bu; // default FM mix = -9 dB / -9 dB (0x1B in opl4.v)
  w->regs[0xF9] = 0x00u; // default Wave mix = 0 dB / 0 dB
  w->mix_fm_l = 3; w->mix_fm_r = 3;
  w->mix_w_l  = 0; w->mix_w_r  = 0;
  for (int c = 0; c < 24; c++) {
    w->ch[c].eg = 1023 << 16;
    w->ch[c].tl_cur = 127 << 10;
    w->ch[c].tl_tgt = 127 << 10;
  }
}

void opl4_wave_write(opl4_wave_t *w, uint8_t reg, uint8_t val) {
  // Memory data write (port 2 reg 0x06 when mem access mode bit 0 of reg 0x02 is set)
  if (reg == 0x06u && (w->regs[0x02] & 1u)) {
    uint32_t a = w->mem_addr & 0x3FFFFFu;
    if (w->mem && (a & 0x200000u)) {
      w->mem[a] = val;
    }
    w->mem_addr = (a + 1u) & 0x3FFFFFu;
    w->regs[0x03] = (uint8_t)((w->mem_addr >> 16) & 0x3Fu);
    w->regs[0x04] = (uint8_t)((w->mem_addr >> 8) & 0xFFu);
    w->regs[0x05] = (uint8_t)(w->mem_addr & 0xFFu);
    return;
  }

  w->regs[reg] = val;

  if (reg == 0x03u || reg == 0x04u || reg == 0x05u) {
    w->mem_addr = (((uint32_t)w->regs[0x03] & 0x3Fu) << 16) |
                  ((uint32_t)w->regs[0x04] << 8) | (uint32_t)w->regs[0x05];
    return;
  }
  if (reg == 0xF8u) {
    w->mix_fm_l = val & 7u;
    w->mix_fm_r = (val >> 3) & 7u;
    return;
  }
  if (reg == 0xF9u) {
    w->mix_w_l = val & 7u;
    w->mix_w_r = (val >> 3) & 7u;
    return;
  }

  if (reg >= 0x08u && reg <= 0x1Fu) {
    int c = (int)(reg - 0x08u);
    uint16_t wav = (uint16_t)((((uint16_t)w->regs[0x20 + c] & 1u) << 8) | val);
    opl4_load_header(w, c, wav);
  } else if (reg >= 0x20u && reg <= 0x37u) {
    opl4_update_ch(w, (int)(reg - 0x20u));
  } else if (reg >= 0x38u && reg <= 0x4Fu) {
    opl4_update_ch(w, (int)(reg - 0x38u));
  } else if (reg >= 0x50u && reg <= 0x67u) {
    opl4_update_ch(w, (int)(reg - 0x50u));
  } else if (reg >= 0x68u && reg <= 0x7Fu) {
    int c = (int)(reg - 0x68u);
    opl4_ch_t *ch = &w->ch[c];
    uint8_t new_kon = (val >> 7) & 1u;
    opl4_update_ch(w, c);
    if (new_kon != ch->kon) {
      ch->kon = new_kon;
      if (new_kon) {
        ch->pos = 0;
        if (ch->atk_step >= 65536) {
          ch->eg = 0;
          ch->eg_state = 2;
        } else {
          ch->eg_state = 1;
        }
      } else {
        if (ch->eg_state != 0 && ch->eg_state < 4) ch->eg_state = 4;
      }
    }
  } else if (reg >= 0x98u && reg <= 0xAFu) {
    opl4_update_ch(w, (int)(reg - 0x98u));
  } else if (reg >= 0xB0u && reg <= 0xC7u) {
    opl4_update_ch(w, (int)(reg - 0xB0u));
  } else if (reg >= 0xC8u && reg <= 0xDFu) {
    opl4_update_ch(w, (int)(reg - 0xC8u));
  }
}

static void opl4_eg_adv(opl4_ch_t *ch, int n) {
  // Smooth TL ramping (exact opl4.v rates * 1.8375)
  if (ch->tl_cur < ch->tl_tgt) {
    ch->tl_cur += 35 * n;
    if (ch->tl_cur > ch->tl_tgt) ch->tl_cur = ch->tl_tgt;
  } else if (ch->tl_cur > ch->tl_tgt) {
    ch->tl_cur -= 70 * n;
    if (ch->tl_cur < ch->tl_tgt) ch->tl_cur = ch->tl_tgt;
  }

  switch (ch->eg_state) {
    case 1: { // Attack
      int32_t k = ch->atk_step * n;
      if (k <= 0) break;
      if (k >= 65536) {
        ch->eg = 0;
        ch->eg_state = 2;
      } else {
        int32_t dec = ((ch->eg >> 8) * (k >> 8)) + (512 * n);
        ch->eg -= dec;
        if (ch->eg <= 0) { ch->eg = 0; ch->eg_state = 2; }
      }
      break;
    }
    case 2: // Decay
      ch->eg += ch->d1_step * n;
      if (ch->eg >= ch->sl_eg) { ch->eg = ch->sl_eg; ch->eg_state = 3; }
      if (ch->reverb && ch->eg >= (0x0C0 << 16)) ch->eg_state = 5;
      break;
    case 3: // Sustain
      ch->eg += ch->d2_step * n;
      if (ch->reverb && ch->eg >= (0x0C0 << 16)) ch->eg_state = 5;
      if (ch->eg >= (1023 << 16)) { ch->eg = 1023 << 16; ch->eg_state = 0; }
      break;
    case 4: // Release
      ch->eg += ch->rel_step * n;
      if (ch->reverb && ch->eg >= (0x0C0 << 16)) ch->eg_state = 5;
      if (ch->eg >= (1023 << 16)) { ch->eg = 1023 << 16; ch->eg_state = 0; }
      break;
    case 5: // Pseudo-reverb (rate = 5)
      ch->eg += opl4_dec_24k[5] * n;
      if (ch->eg >= (1023 << 16)) { ch->eg = 1023 << 16; ch->eg_state = 0; }
      break;
  }
}

__attribute__((noinline))
void opl4_wave_render(opl4_wave_t *w, int32_t *bl, int32_t *br, int n) {
  if (n <= 0 || !w->mem) return;
  int32_t ml = (int32_t)opl4_mix8[w->mix_w_l & 7u];
  int32_t mr = (int32_t)opl4_mix8[w->mix_w_r & 7u];
  if (!ml && !mr) return;

  const uint8_t *mem = w->mem;
  int32_t wl[32], wr[32];
  for (int i = 0; i < n; i++) { wl[i] = 0; wr[i] = 0; }
  int any = 0;

  for (int c = 0; c < 24; c++) {
    opl4_ch_t *ch = &w->ch[c];
    if (!ch->eg_state) { ch->vu = 0; continue; }
    opl4_eg_adv(ch, n);
    if (!ch->eg_state) { ch->vu = 0; continue; }

    uint32_t env10 = (uint32_t)ch->eg >> 16;
    if (env10 > 512u) { ch->vu = 0; continue; }

    uint32_t base_att = env10 + ((uint32_t)ch->tl_cur >> 8);
    int32_t vl = opl4_att_lin(base_att + ch->panl);
    int32_t vr = opl4_att_lin(base_att + ch->panr);
    if (!vl && !vr) { ch->vu = 0; continue; }

    // Skip if wave lives in ROM (< 2 MB) and yrw801.rom was not loaded, or empty wave
    if ((!w->rom_ok && !(ch->base & 0x200000u)) || ch->end_q16 == 0u) { ch->vu = 0; continue; }

    any = 1;
    uint32_t pos = ch->pos;
    uint32_t step = ch->step;
    uint32_t end_q16 = ch->end_q16;
    uint32_t loop_q16 = ch->loop_q16;
    uint32_t span_q16 = ch->span_q16;
    const uint8_t *src = mem + (ch->base & 0x3FFFFFu);
    uint8_t fmt = ch->fmt;

    // 24-ch PCM sum scaled to match opl4.v (>> 14 with 4096 table = >> 15 with 8192 table)
    if (fmt == 0u) {
      // 8-bit signed PCM
      for (int i = 0; i < n; i++) {
        uint32_t idx = pos >> 16;
        int32_t s = (int32_t)(int8_t)src[idx] << 8;
        wl[i] += (s * vl) >> 14;
        wr[i] += (s * vr) >> 14;
        uint32_t npos = pos + step;
        if (npos >= end_q16 || npos < pos) {
          pos = span_q16 ? (npos - span_q16) : loop_q16;
          if (pos >= end_q16) pos = loop_q16;
        } else pos = npos;
      }
    } else if (fmt == 2u) {
      // 16-bit big-endian signed PCM
      for (int i = 0; i < n; i++) {
        uint32_t o = (pos >> 16) << 1;
        int32_t s = ((int32_t)(int8_t)src[o] << 8) | (int32_t)src[o + 1u];
        wl[i] += (s * vl) >> 14;
        wr[i] += (s * vr) >> 14;
        uint32_t npos = pos + step;
        if (npos >= end_q16 || npos < pos) {
          pos = span_q16 ? (npos - span_q16) : loop_q16;
          if (pos >= end_q16) pos = loop_q16;
        } else pos = npos;
      }
    } else {
      // 12-bit packed signed PCM (3 bytes per 2 samples, opl4.v lines 921-922 & 1085-1086)
      for (int i = 0; i < n; i++) {
        uint32_t idx = pos >> 16;
        uint32_t o = (idx >> 1) * 3u;
        int32_t s;
        if ((idx & 1u) == 0u) {
          s = ((int32_t)(int8_t)src[o] << 8) | (((int32_t)src[o + 1u] & 0x0F) << 4);
        } else {
          s = ((int32_t)(int8_t)src[o + 2u] << 8) | ((int32_t)src[o + 1u] & 0xF0);
        }
        wl[i] += (s * vl) >> 14;
        wr[i] += (s * vr) >> 14;
        uint32_t npos = pos + step;
        if (npos >= end_q16 || npos < pos) {
          pos = span_q16 ? (npos - span_q16) : loop_q16;
          if (pos >= end_q16) pos = loop_q16;
        } else pos = npos;
      }
    }

    ch->pos = pos;
    int32_t mv = vl > vr ? vl : vr;
    ch->vu = (uint8_t)(mv > 4080 ? 255 : (mv >> 4));
  }

  if (any) {
    for (int i = 0; i < n; i++) {
      bl[i] += (wl[i] * ml) >> 8;
      br[i] += (wr[i] * mr) >> 8;
    }
  }
}
