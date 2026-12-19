// Ultra-fast block-rendered pure-integer OPL / OPL2 / OPL3 synthesizer for 75 MHz RV32IM.
// Channel-outer, sample-inner loop with 4 KB D-cache-resident waveform tables (zero div, zero float).
#include <string.h>
#include "fast_opl.h"

// Exact Yamaha OPL2/OPL3 256-entry quarter-wave log-sine table (used once at init)
static const uint16_t opl_logsin[256] = {
  0x859, 0x6c3, 0x607, 0x58b, 0x52e, 0x4e4, 0x4a6, 0x471,
  0x443, 0x41a, 0x3f5, 0x3d3, 0x3b5, 0x398, 0x37e, 0x365,
  0x34e, 0x339, 0x324, 0x311, 0x2ff, 0x2ed, 0x2dc, 0x2cd,
  0x2bd, 0x2af, 0x2a0, 0x293, 0x286, 0x279, 0x26d, 0x261,
  0x256, 0x24b, 0x240, 0x236, 0x22c, 0x222, 0x218, 0x20f,
  0x206, 0x1fd, 0x1f5, 0x1ec, 0x1e4, 0x1dc, 0x1d4, 0x1cd,
  0x1c5, 0x1be, 0x1b7, 0x1b0, 0x1a9, 0x1a2, 0x19b, 0x195,
  0x18f, 0x188, 0x182, 0x17c, 0x177, 0x171, 0x16b, 0x166,
  0x160, 0x15b, 0x155, 0x150, 0x14b, 0x146, 0x141, 0x13c,
  0x137, 0x133, 0x12e, 0x129, 0x125, 0x121, 0x11c, 0x118,
  0x114, 0x10f, 0x10b, 0x107, 0x103, 0x0ff, 0x0fb, 0x0f8,
  0x0f4, 0x0f0, 0x0ec, 0x0e9, 0x0e5, 0x0e2, 0x0de, 0x0db,
  0x0d7, 0x0d4, 0x0d1, 0x0cd, 0x0ca, 0x0c7, 0x0c4, 0x0c1,
  0x0be, 0x0bb, 0x0b8, 0x0b5, 0x0b2, 0x0af, 0x0ac, 0x0a9,
  0x0a7, 0x0a4, 0x0a1, 0x09f, 0x09c, 0x099, 0x097, 0x094,
  0x092, 0x08f, 0x08d, 0x08a, 0x088, 0x086, 0x083, 0x081,
  0x07f, 0x07d, 0x07a, 0x078, 0x076, 0x074, 0x072, 0x070,
  0x06e, 0x06c, 0x06a, 0x068, 0x066, 0x064, 0x062, 0x060,
  0x05e, 0x05c, 0x05b, 0x059, 0x057, 0x055, 0x053, 0x052,
  0x050, 0x04e, 0x04d, 0x04b, 0x04a, 0x048, 0x046, 0x045,
  0x043, 0x042, 0x040, 0x03f, 0x03e, 0x03c, 0x03b, 0x039,
  0x038, 0x037, 0x035, 0x034, 0x033, 0x031, 0x030, 0x02f,
  0x02e, 0x02d, 0x02b, 0x02a, 0x029, 0x028, 0x027, 0x026,
  0x025, 0x024, 0x023, 0x022, 0x021, 0x020, 0x01f, 0x01e,
  0x01d, 0x01c, 0x01b, 0x01a, 0x019, 0x018, 0x017, 0x017,
  0x016, 0x015, 0x014, 0x014, 0x013, 0x012, 0x011, 0x011,
  0x010, 0x00f, 0x00f, 0x00e, 0x00d, 0x00d, 0x00c, 0x00c,
  0x00b, 0x00a, 0x00a, 0x009, 0x009, 0x008, 0x008, 0x007,
  0x007, 0x007, 0x006, 0x006, 0x005, 0x005, 0x005, 0x004,
  0x004, 0x004, 0x003, 0x003, 0x003, 0x002, 0x002, 0x002,
  0x002, 0x001, 0x001, 0x001, 0x001, 0x001, 0x001, 0x001,
  0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000, 0x000
};

// Exact Yamaha OPL2/OPL3 256-entry exp table (2048..4086)
static const uint16_t opl_exp[256] = {
  0xff6, 0xfec, 0xfe0, 0xfd6, 0xfca, 0xfc0, 0xfb4, 0xfaa,
  0xfa0, 0xf94, 0xf8a, 0xf7e, 0xf74, 0xf6a, 0xf5e, 0xf54,
  0xf4a, 0xf3e, 0xf34, 0xf2a, 0xf20, 0xf14, 0xf0a, 0xf00,
  0xef6, 0xeea, 0xee0, 0xed6, 0xecc, 0xec2, 0xeb8, 0xeae,
  0xea4, 0xe9a, 0xe90, 0xe86, 0xe7c, 0xe72, 0xe68, 0xe5e,
  0xe54, 0xe4a, 0xe40, 0xe36, 0xe2c, 0xe22, 0xe18, 0xe0e,
  0xe04, 0xdfa, 0xdf0, 0xde6, 0xddc, 0xdd4, 0xdca, 0xdc0,
  0xdb6, 0xdac, 0xda2, 0xd9a, 0xd90, 0xd86, 0xd7c, 0xd74,
  0xd6a, 0xd60, 0xd56, 0xd4e, 0xd44, 0xd3a, 0xd32, 0xd28,
  0xd1e, 0xd16, 0xd0c, 0xd04, 0xcfa, 0xcf0, 0xce8, 0xcde,
  0xcd6, 0xccc, 0xcc4, 0xcba, 0xcb2, 0xca8, 0xca0, 0xc96,
  0xc8e, 0xc84, 0xc7c, 0xc74, 0xc6a, 0xc62, 0xc5a, 0xc50,
  0xc48, 0xc40, 0xc36, 0xc2e, 0xc26, 0xc1e, 0xc14, 0xc0c,
  0xc04, 0xbfc, 0xbf4, 0xbec, 0xbe2, 0xbda, 0xbd2, 0xbca,
  0xbc2, 0xbba, 0xbb2, 0xbaa, 0xba2, 0xb9a, 0xb92, 0xb8a,
  0xb82, 0xb7a, 0xb72, 0xb6a, 0xb62, 0xb5a, 0xb52, 0xb4a,
  0xb42, 0xb3a, 0xb32, 0xb2a, 0xb22, 0xb1a, 0xb12, 0xb0c,
  0xb04, 0xafc, 0xaf4, 0xaec, 0xae4, 0xade, 0xad6, 0xace,
  0xac6, 0xac0, 0xab8, 0xab0, 0xaa8, 0xaa2, 0xa9a, 0xa92,
  0xa8a, 0xa84, 0xa7c, 0xa74, 0xa6e, 0xa66, 0xa5e, 0xa58,
  0xa50, 0xa48, 0xa42, 0xa3a, 0xa34, 0xa2c, 0xa26, 0xa1e,
  0xa18, 0xa10, 0xa0a, 0xa02, 0x9fc, 0x9f4, 0x9ee, 0x9e6,
  0x9e0, 0x9d8, 0x9d2, 0x9cc, 0x9c4, 0x9be, 0x9b8, 0x9b0,
  0x9aa, 0x9a4, 0x99c, 0x996, 0x990, 0x988, 0x982, 0x97c,
  0x976, 0x96e, 0x968, 0x962, 0x95c, 0x956, 0x94e, 0x948,
  0x942, 0x93c, 0x936, 0x930, 0x92a, 0x922, 0x91c, 0x916,
  0x910, 0x90a, 0x904, 0x8fe, 0x8f8, 0x8f2, 0x8ec, 0x8e6,
  0x8e0, 0x8da, 0x8d4, 0x8ce, 0x8c8, 0x8c2, 0x8bc, 0x8b6,
  0x8b0, 0x8aa, 0x8a4, 0x89e, 0x898, 0x892, 0x88c, 0x888,
  0x882, 0x87c, 0x876, 0x870, 0x86a, 0x864, 0x860, 0x85a,
  0x854, 0x84e, 0x848, 0x844, 0x83e, 0x838, 0x832, 0x82e,
  0x828, 0x822, 0x81c, 0x818, 0x812, 0x80c, 0x808, 0x802
};

// Precomputed 8 OPL3 waveforms x 256 samples (-4086..+4086) = 4 KB, fits in 8 KB D-cache!
static int16_t opl_wf[8][256];
static int opl_wf_ready = 0;

static void opl_init_wftables(void) {
  if (opl_wf_ready) return;
  for (int i = 0; i < 256; i++) {
    // 10-bit equivalent angle p = (i << 2) + 2
    uint32_t p = ((uint32_t)i << 2) + 2u;
    uint32_t q = (p & 256u) ? (~p & 255u) : (p & 255u);
    uint32_t ls = opl_logsin[q];
    int16_t s = (int16_t)(opl_exp[ls & 255u] >> (ls >> 8));
    if (p & 512u) s = (int16_t)-s;
    int16_t as = s < 0 ? (int16_t)-s : s;

    // 2x frequency sine for wf 4 & 5
    uint32_t p2 = ((p << 1) & 1023u);
    uint32_t q2 = (p2 & 256u) ? (~p2 & 255u) : (p2 & 255u);
    uint32_t ls2 = opl_logsin[q2];
    int16_t s2 = (int16_t)(opl_exp[ls2 & 255u] >> (ls2 >> 8));
    if (p2 & 512u) s2 = (int16_t)-s2;
    int16_t as2 = s2 < 0 ? (int16_t)-s2 : s2;

    opl_wf[0][i] = s;
    opl_wf[1][i] = (i < 128) ? s : 0;
    opl_wf[2][i] = as;
    opl_wf[3][i] = ((i & 64) == 0) ? as : 0;
    opl_wf[4][i] = (i < 128) ? s2 : 0;
    opl_wf[5][i] = (i < 128) ? as2 : 0;
    opl_wf[6][i] = (i < 128) ? 4086 : -4086;
    // wf 7: Yamaha derived exponential sawtooth
    uint32_t dls = (i < 128) ? ((uint32_t)i << 5) : ((uint32_t)(255 - i) << 5);
    uint32_t dsh = dls >> 8;
    int16_t ds = (dsh >= 13u) ? 0 : (int16_t)(opl_exp[dls & 255u] >> dsh);
    opl_wf[7][i] = (i < 128) ? ds : (int16_t)-ds;
  }
  opl_wf_ready = 1;
}

static inline int32_t opl_att_lin(uint32_t att) {
  if (att >= 504u) return 0;
  uint32_t lvl = att << 2;
  uint32_t sh = lvl >> 8;
  return (sh >= 13u) ? 0 : (int32_t)(opl_exp[lvl & 255u] >> sh);
}

static const int8_t ad_slot[32] = {
   0,  1,  2,  3,  4,  5, -1, -1,
   6,  7,  8,  9, 10, 11, -1, -1,
  12, 13, 14, 15, 16, 17, -1, -1,
  -1, -1, -1, -1, -1, -1, -1, -1
};

static const uint8_t ch_slot[18] = {
   0,  1,  2,  6,  7,  8, 12, 13, 14,
  18, 19, 20, 24, 25, 26, 30, 31, 32
};

static const uint8_t slot_ch[36] = {
   0,  1,  2,  0,  1,  2,  3,  4,  5,  3,  4,  5,  6,  7,  8,  6,  7,  8,
   9, 10, 11,  9, 10, 11, 12, 13, 14, 12, 13, 14, 15, 16, 17, 15, 16, 17
};

static const uint8_t mult_x2[16] = {
  1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 20, 24, 24, 30, 30
};

static const uint8_t kslrom[16] = {
  0, 32, 40, 45, 48, 51, 53, 55, 56, 58, 59, 60, 61, 62, 63, 64
};
static const uint8_t kslshift[4] = { 8, 1, 2, 0 };

// Decay/release Q16 step per 1 sample at 24 kHz (1/4 of 6 kHz table)
static const int32_t eg_dec_24k[64] = {
       0,      0,      0,      0,
      34,     42,     51,     60,
      68,     85,    102,    119,
     136,    170,    204,    238,
     272,    340,    408,    476,
     544,    680,    816,    952,
    1088,   1360,   1632,   1904,
    2176,   2720,   3264,   3808,
    4352,   5440,   6528,   7616,
    8704,  10880,  13056,  15232,
   17408,  21760,  26112,  30464,
   34816,  43520,  52224,  60928,
   69632,  87040, 104448, 121856,
  139264, 174080, 208896, 243712,
  278528, 348160, 417792, 487424,
  557056, 696320, 835584,1048576
};

// Attack Q16 rate per 1 sample at 24 kHz
static const int32_t eg_atk_24k[64] = {
       0,      0,      0,      0,
       9,     11,     14,     16,
      18,     23,     27,     32,
      36,     45,     54,     63,
      72,     90,    108,    126,
     144,    180,    216,    252,
     288,    360,    432,    504,
     576,    720,    864,   1008,
    1152,   1440,   1728,   2016,
    2304,   2880,   3456,   4032,
    4608,   5760,   6912,   8064,
    9216,  11520,  13824,  16128,
   18432,  22000,  26000,  31000,
   36000,  42000,  48000,  56000,
   65536,  65536,  65536,  65536,
   65536,  65536,  65536,  65536
};

static void opl_update_op(fast_opl_t *c, int si) {
  fast_opl_op_t *o = &c->op[si];
  const fast_opl_ch_t *ch = &c->ch[slot_ch[si]];

  uint32_t base = ((uint32_t)ch->fnum << ch->block) * (uint32_t)mult_x2[o->reg20 & 15u];
  o->inc = (base * 1061u) >> 10;

  int32_t ksl = (int32_t)kslrom[ch->fnum >> 6] - ((8 - (int32_t)ch->block) << 3);
  if (ksl < 0) ksl = 0;
  uint32_t ksl_att = (uint32_t)ksl >> kslshift[o->reg40 >> 6];
  uint32_t tl = (uint32_t)(o->reg40 & 0x3Fu) << 3;
  o->tl_ksl = (uint16_t)(tl + (ksl_att << 1));

  int ksr = (o->reg20 & 0x10u) ? (int)ch->ksv : (int)(ch->ksv >> 2);
  int ar = (o->reg60 >> 4) & 15;
  int dr = o->reg60 & 15;
  int rr = o->reg80 & 15;
  int r_ar = ar ? ((ar << 2) + ksr) : 0; if (r_ar > 63) r_ar = 63;
  int r_dr = dr ? ((dr << 2) + ksr) : 0; if (r_dr > 63) r_dr = 63;
  int r_rr = rr ? ((rr << 2) + ksr) : 0; if (r_rr > 63) r_rr = 63;

  o->atk_step = (ar == 15) ? 65536 : eg_atk_24k[r_ar];
  o->dec_step = eg_dec_24k[r_dr];
  o->rel_step = eg_dec_24k[r_rr];
  int sl = (o->reg80 >> 4) & 15;
  o->sl_eg = (sl == 15 ? 511 : (sl << 5)) << 16;
}

static void opl_update_ch(fast_opl_t *c, int ci) {
  fast_opl_ch_t *ch = &c->ch[ci];
  ch->ksv = (uint8_t)((ch->block << 1) | ((ch->fnum >> (c->nts ? 8 : 9)) & 1u));
  int s0 = ch_slot[ci];
  opl_update_op(c, s0);
  opl_update_op(c, s0 + 3);
  int hi = ci >= 9 ? 1 : 0;
  int cn = ci >= 9 ? (ci - 9) : ci;
  if (c->newm && cn < 3 && (c->conn4 & (1u << (hi * 3 + cn)))) {
    fast_opl_ch_t *ch2 = &c->ch[ci + 3];
    ch2->fnum = ch->fnum;
    ch2->block = ch->block;
    ch2->ksv = ch->ksv;
    int s2 = ch_slot[ci + 3];
    opl_update_op(c, s2);
    opl_update_op(c, s2 + 3);
  }
}

static void opl_key_on(fast_opl_op_t *o, uint8_t mask) {
  if (!o->key) {
    o->phase = 0;
    if (o->atk_step >= 65536) {
      o->eg = 0;
      o->eg_state = 2;
    } else {
      o->eg_state = 1;
    }
  }
  o->key |= mask;
}

static void opl_key_off(fast_opl_op_t *o, uint8_t mask) {
  if (o->key) {
    o->key &= (uint8_t)~mask;
    if (!o->key && o->eg_state != 0) o->eg_state = 4;
  }
}

void fast_opl_reset(fast_opl_t *c) {
  opl_init_wftables();
  memset(c, 0, sizeof(*c));
  c->lfsr = 1u;
  for (int i = 0; i < 36; i++) {
    c->op[i].eg = 511 << 16;
    c->op[i].eg_state = 0;
  }
  for (int i = 0; i < 18; i++) c->ch[i].pan = 3;
}

void fast_opl_write(fast_opl_t *c, uint16_t reg, uint8_t val) {
  int hi = (reg >> 8) & 1;
  uint8_t r = (uint8_t)(reg & 0xFFu);

  if (r < 0x20u) {
    if (hi) {
      if (r == 0x04u) {
        c->conn4 = val & 0x3Fu;
        for (int i = 0; i < 3; i++) { opl_update_ch(c, i); opl_update_ch(c, 9 + i); }
      } else if (r == 0x05u) {
        c->newm = val & 1u;
      }
    } else if (r == 0x08u) {
      c->nts = (val >> 6) & 1u;
      for (int i = 0; i < 18; i++) opl_update_ch(c, i);
    }
    return;
  }

  if (r < 0xA0u) {
    int sl = ad_slot[r & 0x1Fu];
    if (sl < 0) return;
    int si = hi * 18 + sl;
    fast_opl_op_t *o = &c->op[si];
    switch (r & 0xE0u) {
      case 0x20u: o->reg20 = val; break;
      case 0x40u: o->reg40 = val; break;
      case 0x60u: o->reg60 = val; break;
      case 0x80u: o->reg80 = val; break;
    }
    opl_update_op(c, si);
    return;
  }

  if (r >= 0xE0u) {
    int sl = ad_slot[r & 0x1Fu];
    if (sl < 0) return;
    int si = hi * 18 + sl;
    c->op[si].wf = c->newm ? (val & 7u) : (val & 3u);
    return;
  }

  if (r == 0xBDu && !hi) {
    uint8_t prev = c->rhy;
    c->rhy = val;
    if (val & 0x20u) {
      if ((val & 0x10u) && !(prev & 0x10u)) { opl_key_on(&c->op[12], 2); opl_key_on(&c->op[15], 2); c->ch[6].vu = 220; }
      else if (!(val & 0x10u))              { opl_key_off(&c->op[12], 2); opl_key_off(&c->op[15], 2); }
      if ((val & 0x08u) && !(prev & 0x08u)) { opl_key_on(&c->op[16], 2); c->ch[7].vu = 210; }
      else if (!(val & 0x08u))              { opl_key_off(&c->op[16], 2); }
      if ((val & 0x04u) && !(prev & 0x04u)) { opl_key_on(&c->op[14], 2); c->ch[8].vu = 200; }
      else if (!(val & 0x04u))              { opl_key_off(&c->op[14], 2); }
      if ((val & 0x02u) && !(prev & 0x02u)) { opl_key_on(&c->op[17], 2); c->ch[8].vu = 200; }
      else if (!(val & 0x02u))              { opl_key_off(&c->op[17], 2); }
      if ((val & 0x01u) && !(prev & 0x01u)) { opl_key_on(&c->op[13], 2); c->ch[7].vu = 190; }
      else if (!(val & 0x01u))              { opl_key_off(&c->op[13], 2); }
    } else if (prev & 0x20u) {
      for (int s = 12; s < 18; s++) opl_key_off(&c->op[s], 2);
    }
    return;
  }

  int cn = r & 0x0Fu;
  if (cn >= 9) return;
  int ci = hi * 9 + cn;
  fast_opl_ch_t *ch = &c->ch[ci];

  switch (r & 0xF0u) {
    case 0xA0u:
      ch->fnum = (uint16_t)((ch->fnum & 0x300u) | val);
      opl_update_ch(c, ci);
      break;
    case 0xB0u: {
      ch->fnum = (uint16_t)((ch->fnum & 0x0FFu) | ((uint16_t)(val & 3u) << 8));
      ch->block = (val >> 2) & 7u;
      opl_update_ch(c, ci);
      uint8_t kon = (val >> 5) & 1u;
      int s0 = ch_slot[ci];
      if (kon != ch->keyon) {
        ch->keyon = kon;
        int is4 = (c->newm && cn < 3 && (c->conn4 & (1u << (hi * 3 + cn))));
        if (kon) {
          opl_key_on(&c->op[s0], 1);
          opl_key_on(&c->op[s0 + 3], 1);
          if (is4) {
            int s2 = ch_slot[ci + 3];
            opl_key_on(&c->op[s2], 1);
            opl_key_on(&c->op[s2 + 3], 1);
          }
          ch->vu = 220;
        } else {
          opl_key_off(&c->op[s0], 1);
          opl_key_off(&c->op[s0 + 3], 1);
          if (is4) {
            int s2 = ch_slot[ci + 3];
            opl_key_off(&c->op[s2], 1);
            opl_key_off(&c->op[s2 + 3], 1);
          }
        }
      }
      break;
    }
    case 0xC0u:
      ch->con = val & 1u;
      ch->fb = (val >> 1) & 7u;
      ch->pan = c->newm ? ((val >> 4) & 3u) : 3u;
      break;
  }
}

static void opl_eg_adv(fast_opl_op_t *o, int n) {
  switch (o->eg_state) {
    case 1: { // Attack
      int32_t k = o->atk_step * n;
      if (k <= 0) break;
      if (k >= 65536) {
        o->eg = 0;
        o->eg_state = 2;
      } else {
        int32_t dec = ((o->eg >> 8) * (k >> 8)) + (512 * n);
        o->eg -= dec;
        if (o->eg <= 0) { o->eg = 0; o->eg_state = 2; }
      }
      break;
    }
    case 2: // Decay
      o->eg += o->dec_step * n;
      if (o->eg >= o->sl_eg) { o->eg = o->sl_eg; o->eg_state = 3; }
      break;
    case 3: // Sustain
      if (!(o->reg20 & 0x20u)) {
        o->eg += o->rel_step * n;
        if (o->eg >= (511 << 16)) { o->eg = 511 << 16; o->eg_state = 0; }
      }
      break;
    case 4: // Release
      o->eg += o->rel_step * n;
      if (o->eg >= (511 << 16)) { o->eg = 511 << 16; o->eg_state = 0; }
      break;
  }
}

static inline uint32_t opl_vib_inc(const fast_opl_op_t *o, int8_t vidx, uint8_t vib_d) {
  uint32_t inc = o->inc;
  if ((o->reg20 & 0x40u) && (vidx & 3)) {
    uint32_t dv = inc >> (vib_d ? 6 : 7);
    if (vidx & 1) dv >>= 1;
    inc = (vidx & 4) ? (inc - dv) : (inc + dv);
  }
  return inc;
}

__attribute__((noinline))
void fast_opl_render(fast_opl_t *c, int32_t *bl, int32_t *br, int n) {
  if (n <= 0) return;

  // Update global LFOs once per block
  uint32_t old_cnt = c->lfo_cnt;
  c->lfo_cnt += (uint32_t)n;
  if ((c->lfo_cnt >> 6) != (old_cnt >> 6)) {
    if (++c->trem_pos >= 210u) c->trem_pos = 0;
    uint32_t tv = c->trem_pos < 105u ? c->trem_pos : (210u - c->trem_pos);
    c->trem_val = (uint8_t)(tv >> ((c->rhy & 0x80u) ? 2 : 4));
  }
  c->vib_idx = (int8_t)((c->lfo_cnt >> 9) & 7u);

  uint8_t vib_d = (c->rhy & 0x40u) != 0;
  uint8_t trem = c->trem_val;
  int8_t vidx = c->vib_idx;
  int max_ch = c->newm ? 18 : 9;
  int rhy_on = (c->rhy & 0x20u) != 0;

  for (int ci = 0; ci < max_ch; ci++) {
    int cn = ci >= 9 ? (ci - 9) : ci;
    int hi = ci >= 9 ? 1 : 0;

    if (c->newm && cn >= 3 && cn < 6) {
      if (c->conn4 & (1u << (hi * 3 + (cn - 3)))) continue;
    }

    fast_opl_ch_t *ch = &c->ch[ci];
    int s0 = ch_slot[ci];
    fast_opl_op_t *m = &c->op[s0];
    fast_opl_op_t *k = &c->op[s0 + 3];

    // Rhythm channels 6, 7, 8 on bank 0
    if (rhy_on && ci >= 6 && ci <= 8) {
      if (!m->eg_state && !k->eg_state) continue;
      if (m->eg_state) opl_eg_adv(m, n);
      if (k->eg_state) opl_eg_adv(k, n);
      int32_t m_amp = m->eg_state ? opl_att_lin(((uint32_t)m->eg >> 16) + m->tl_ksl) : 0;
      int32_t k_amp = k->eg_state ? opl_att_lin(((uint32_t)k->eg >> 16) + k->tl_ksl) : 0;
      if (!m_amp && !k_amp) continue;
      const int16_t *mwf = opl_wf[m->wf];
      const int16_t *kwf = opl_wf[k->wf];
      uint32_t mph = m->phase, minc = m->inc;
      uint32_t kph = k->phase, kinc = k->inc;
      uint32_t lfsr = c->lfsr;
      if (ci == 6) { // BD
        int32_t mout = m->out, mprev = m->prev;
        int fbsh = ch->fb ? (11 - ch->fb) : 0;
        for (int i = 0; i < n; i++) {
          mph += minc; kph += kinc;
          int32_t fb = fbsh ? ((mprev + mout) >> fbsh) : 0;
          mprev = mout;
          mout = (mwf[((mph >> 12) + fb) & 255u] * m_amp) >> 12;
          int32_t out = (kwf[((kph >> 12) + (ch->con ? 0 : (mout >> 3))) & 255u] * k_amp) >> 11;
          bl[i] += out; br[i] += out;
        }
        m->out = (int16_t)mout; m->prev = (int16_t)mprev;
      } else { // HH+SD (7) or TT+TC (8)
        for (int i = 0; i < n; i++) {
          uint32_t nb = ((lfsr >> 14) ^ lfsr) & 1u;
          lfsr = (lfsr >> 1) | (nb << 22);
          int32_t out = 0;
          if (m_amp) {
            mph += minc;
            uint32_t idx = (ci == 7) ? ((lfsr & 1u) ? 192u : 64u) : ((mph >> 12) & 255u);
            out += (mwf[idx] * m_amp) >> 11;
          }
          if (k_amp) {
            kph += kinc;
            uint32_t idx = (lfsr & 1u) ? 192u : 64u;
            out += (kwf[idx] * k_amp) >> 11;
          }
          bl[i] += out; br[i] += out;
        }
      }
      m->phase = mph; k->phase = kph; c->lfsr = lfsr;
      continue;
    }

    // 4-op channel master
    if (c->newm && cn < 3 && (c->conn4 & (1u << (hi * 3 + cn)))) {
      fast_opl_ch_t *ch2 = &c->ch[ci + 3];
      int s2 = ch_slot[ci + 3];
      fast_opl_op_t *m2 = &c->op[s2];
      fast_opl_op_t *k2 = &c->op[s2 + 3];
      if (!(m->eg_state | k->eg_state | m2->eg_state | k2->eg_state)) continue;
      if (m->eg_state)  opl_eg_adv(m, n);
      if (k->eg_state)  opl_eg_adv(k, n);
      if (m2->eg_state) opl_eg_adv(m2, n);
      if (k2->eg_state) opl_eg_adv(k2, n);
      uint8_t pan = ch->pan | ch2->pan;
      if (!pan) continue;
      int32_t a0 = m->eg_state  ? opl_att_lin(((uint32_t)m->eg >> 16)  + m->tl_ksl  + ((m->reg20 & 0x80u)  ? trem : 0)) : 0;
      int32_t a1 = k->eg_state  ? opl_att_lin(((uint32_t)k->eg >> 16)  + k->tl_ksl  + ((k->reg20 & 0x80u)  ? trem : 0)) : 0;
      int32_t a2 = m2->eg_state ? opl_att_lin(((uint32_t)m2->eg >> 16) + m2->tl_ksl + ((m2->reg20 & 0x80u) ? trem : 0)) : 0;
      int32_t a3 = k2->eg_state ? opl_att_lin(((uint32_t)k2->eg >> 16) + k2->tl_ksl + ((k2->reg20 & 0x80u) ? trem : 0)) : 0;
      if (!(a0 | a1 | a2 | a3)) continue;
      const int16_t *w0 = opl_wf[m->wf], *w1 = opl_wf[k->wf], *w2 = opl_wf[m2->wf], *w3 = opl_wf[k2->wf];
      uint32_t p0 = m->phase,  i0 = opl_vib_inc(m, vidx, vib_d);
      uint32_t p1 = k->phase,  i1 = opl_vib_inc(k, vidx, vib_d);
      uint32_t p2 = m2->phase, i2 = opl_vib_inc(m2, vidx, vib_d);
      uint32_t p3 = k2->phase, i3 = opl_vib_inc(k2, vidx, vib_d);
      int32_t o0 = m->out, prev0 = m->prev;
      int fbsh = ch->fb ? (11 - ch->fb) : 0;
      int alg = (ch->con << 1) | ch2->con;
      for (int i = 0; i < n; i++) {
        p0 += i0; p1 += i1; p2 += i2; p3 += i3;
        int32_t fb = fbsh ? ((prev0 + o0) >> fbsh) : 0;
        prev0 = o0;
        o0 = (w0[((p0 >> 12) + fb) & 255u] * a0) >> 12;
        int32_t out;
        if (alg == 0) {
          int32_t o1 = (w1[((p1 >> 12) + (o0 >> 3)) & 255u] * a1) >> 12;
          int32_t o2 = (w2[((p2 >> 12) + (o1 >> 3)) & 255u] * a2) >> 12;
          out        = (w3[((p3 >> 12) + (o2 >> 3)) & 255u] * a3) >> 12;
        } else if (alg == 1) {
          int32_t o1 = (w1[((p1 >> 12) + (o0 >> 3)) & 255u] * a1) >> 12;
          int32_t o2 = (w2[(p2 >> 12) & 255u] * a2) >> 12;
          int32_t o3 = (w3[((p3 >> 12) + (o2 >> 3)) & 255u] * a3) >> 12;
          out = o1 + o3;
        } else if (alg == 2) {
          int32_t o1 = (w1[(p1 >> 12) & 255u] * a1) >> 12;
          int32_t o2 = (w2[((p2 >> 12) + (o1 >> 3)) & 255u] * a2) >> 12;
          int32_t o3 = (w3[((p3 >> 12) + (o2 >> 3)) & 255u] * a3) >> 12;
          out = o0 + o3;
        } else {
          int32_t o1 = (w1[(p1 >> 12) & 255u] * a1) >> 12;
          int32_t o2 = (w2[((p2 >> 12) + (o1 >> 3)) & 255u] * a2) >> 12;
          int32_t o3 = (w3[(p3 >> 12) & 255u] * a3) >> 12;
          out = o0 + o2 + o3;
        }
        out += out >> 1;
        if (pan & 1u) bl[i] += out;
        if (pan & 2u) br[i] += out;
      }
      m->phase = p0; k->phase = p1; m2->phase = p2; k2->phase = p3;
      m->out = (int16_t)o0; m->prev = (int16_t)prev0;
      continue;
    }

    // Standard 2-op channel: instant skip when silent!
    if (!k->eg_state && (!ch->con || !m->eg_state)) continue;
    if (m->eg_state) opl_eg_adv(m, n);
    if (k->eg_state) opl_eg_adv(k, n);

    uint8_t pan = ch->pan;
    if (!pan) continue;

    int32_t m_amp = m->eg_state ? opl_att_lin(((uint32_t)m->eg >> 16) + m->tl_ksl + ((m->reg20 & 0x80u) ? trem : 0)) : 0;
    int32_t k_amp = k->eg_state ? opl_att_lin(((uint32_t)k->eg >> 16) + k->tl_ksl + ((k->reg20 & 0x80u) ? trem : 0)) : 0;
    if (!k_amp && (!ch->con || !m_amp)) continue;

    // 1.5x gain baked into carrier amplitude (zero extra shifts in inner loop!)
    int32_t k_amp_g = k_amp + (k_amp >> 1);
    const int16_t *mwf = opl_wf[m->wf];
    const int16_t *kwf = opl_wf[k->wf];
    uint32_t mph = m->phase, minc = opl_vib_inc(m, vidx, vib_d);
    uint32_t kph = k->phase, kinc = opl_vib_inc(k, vidx, vib_d);
    int32_t mout = m->out, mprev = m->prev;
    int fbsh = ch->fb ? (11 - ch->fb) : 0;

    if (!ch->con) {
      // 2-op FM (90%+ of all OPL2/OPL3 channels!)
      if (!m_amp) {
        // Carrier only (modulator silent): ~8 instructions/sample!
        if (pan == 3u) {
          for (int i = 0; i < n; i++) {
            kph += kinc;
            int32_t out = (kwf[(kph >> 12) & 255u] * k_amp_g) >> 12;
            bl[i] += out; br[i] += out;
          }
        } else {
          int32_t *dst = (pan == 1u) ? bl : br;
          for (int i = 0; i < n; i++) {
            kph += kinc;
            dst[i] += (kwf[(kph >> 12) & 255u] * k_amp_g) >> 12;
          }
        }
      } else if (pan == 3u) {
        // Center stereo 2-op FM: ~18 instructions/sample!
        if (fbsh) {
          for (int i = 0; i < n; i++) {
            mph += minc; kph += kinc;
            int32_t fb = (mprev + mout) >> fbsh;
            mprev = mout;
            mout = (mwf[((mph >> 12) + fb) & 255u] * m_amp) >> 12;
            int32_t out = (kwf[((kph >> 12) + (mout >> 3)) & 255u] * k_amp_g) >> 12;
            bl[i] += out; br[i] += out;
          }
        } else {
          for (int i = 0; i < n; i++) {
            mph += minc; kph += kinc;
            mout = (mwf[(mph >> 12) & 255u] * m_amp) >> 12;
            int32_t out = (kwf[((kph >> 12) + (mout >> 3)) & 255u] * k_amp_g) >> 12;
            bl[i] += out; br[i] += out;
          }
        }
      } else {
        // Hard-panned L or R 2-op FM
        int32_t *dst = (pan == 1u) ? bl : br;
        for (int i = 0; i < n; i++) {
          mph += minc; kph += kinc;
          int32_t fb = fbsh ? ((mprev + mout) >> fbsh) : 0;
          mprev = mout;
          mout = (mwf[((mph >> 12) + fb) & 255u] * m_amp) >> 12;
          dst[i] += (kwf[((kph >> 12) + (mout >> 3)) & 255u] * k_amp_g) >> 12;
        }
      }
    } else {
      // 2-op AM (additive)
      int32_t m_amp_g = m_amp + (m_amp >> 1);
      for (int i = 0; i < n; i++) {
        int32_t out = 0;
        if (m_amp) {
          mph += minc;
          int32_t fb = fbsh ? ((mprev + mout) >> fbsh) : 0;
          mprev = mout;
          mout = (mwf[((mph >> 12) + fb) & 255u] * m_amp_g) >> 12;
          out += mout;
        }
        if (k_amp) {
          kph += kinc;
          out += (kwf[(kph >> 12) & 255u] * k_amp_g) >> 12;
        }
        if (pan & 1u) bl[i] += out;
        if (pan & 2u) br[i] += out;
      }
    }

    m->phase = mph; k->phase = kph;
    m->out = (int16_t)mout; m->prev = (int16_t)mprev;
  }
}
