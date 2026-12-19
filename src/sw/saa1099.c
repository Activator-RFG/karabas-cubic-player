// Philips SAA1099 sound chip emulator — pure-integer bare-metal C port of
// Dave Hooper's SAASound (BSD-3-Clause, the exact core used in ZXTune).
#include <string.h>
#include "saa1099.h"

// Shared frequency lookup table (8 KB BSS, recomputed only if clock changes).
// Formula: (8192 * 15625 * (1 << oct) * (clock / 8000000)) / (511 - off)
//        = ((uint64_t)clock << (oct + 4)) / (511 - off)   (exact integer!)
static uint32_t saa_freq_tbl[2048];
static uint32_t saa_freq_clk = 0;

static void saa_build_freq_table(uint32_t clock) {
  if (!clock) clock = 8000000u;
  if (saa_freq_clk == clock) return;
  saa_freq_clk = clock;
  int ix = 0;
  for (int oct = 0; oct < 8; oct++) {
    uint64_t num = (uint64_t)clock << (oct + 4);
    for (int off = 0; off < 256; off++) {
      saa_freq_tbl[ix++] = (uint32_t)(num / (uint64_t)(511 - off));
    }
  }
}

// Envelope waveform tables (from CSAAEnv::cs_EnvData)
typedef struct {
  uint8_t nphases;
  uint8_t looping;
  uint8_t levels[2][2][16]; // [res: 0=4bit, 1=3bit][phase: 0..1][pos: 0..15]
} saa_env_shape_t;

static const saa_env_shape_t saa_env_shapes[8] = {
  { 1, 0, {
      { {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},             {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} },
      { {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},             {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} } } },
  { 1, 1, {
      { {15,15,15,15,15,15,15,15,15,15,15,15,15,15,15,15}, {15,15,15,15,15,15,15,15,15,15,15,15,15,15,15,15} },
      { {14,14,14,14,14,14,14,14,14,14,14,14,14,14,14,14}, {14,14,14,14,14,14,14,14,14,14,14,14,14,14,14,14} } } },
  { 1, 0, {
      { {15,14,13,12,11,10,9,8,7,6,5,4,3,2,1,0},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} },
      { {14,14,12,12,10,10,8,8,6,6,4,4,2,2,0,0},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} } } },
  { 1, 1, {
      { {15,14,13,12,11,10,9,8,7,6,5,4,3,2,1,0},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} },
      { {14,14,12,12,10,10,8,8,6,6,4,4,2,2,0,0},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} } } },
  { 2, 0, {
      { {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},       {15,14,13,12,11,10,9,8,7,6,5,4,3,2,1,0} },
      { {0,0,2,2,4,4,6,6,8,8,10,10,12,12,14,14},       {14,14,12,12,10,10,8,8,6,6,4,4,2,2,0,0} } } },
  { 2, 1, {
      { {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},       {15,14,13,12,11,10,9,8,7,6,5,4,3,2,1,0} },
      { {0,0,2,2,4,4,6,6,8,8,10,10,12,12,14,14},       {14,14,12,12,10,10,8,8,6,6,4,4,2,2,0,0} } } },
  { 1, 0, {
      { {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} },
      { {0,0,2,2,4,4,6,6,8,8,10,10,12,12,14,14},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} } } },
  { 1, 1, {
      { {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} },
      { {0,0,2,2,4,4,6,6,8,8,10,10,12,12,14,14},       {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0} } } },
};

// PDM logical-AND effective amplitude table (already multiplied by 4: range 0..212)
static const uint8_t saa_pdm4[8][16] = {
  {0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0},
  {0,  4,  4,  8,  8, 12, 12, 16, 16, 20, 20, 24, 24, 28, 28, 32},
  {0,  4,  8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60},
  {0,  8, 12, 20, 24, 32, 36, 44, 48, 56, 60, 68, 72, 80, 84, 92},
  {0,  8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96,104,112,120},
  {0, 12, 20, 32, 40, 52, 60, 72, 80, 92,100,112,120,132,140,152},
  {0, 12, 24, 36, 48, 60, 72, 84, 96,108,120,132,144,156,168,180},
  {0, 16, 28, 44, 56, 72, 84,100,112,128,140,156,168,184,196,212},
};

// ---- Envelope ----

static inline void env_set_levels(saa_env_t *e) {
  const saa_env_shape_t *sh = &saa_env_shapes[e->shape];
  if (e->res == 2) {
    uint8_t l = (e->ended && !e->looping) ? 0u : sh->levels[1][e->phase][e->pos];
    e->left_lvl = l;
    e->right_lvl = e->inv_right ? (uint8_t)(14u - l) : l;
  } else {
    uint8_t l = (e->ended && !e->looping) ? 0u : sh->levels[0][e->phase][e->pos];
    e->left_lvl = l;
    e->right_lvl = e->inv_right ? (uint8_t)(15u - l) : l;
  }
}

static inline void env_load_data(saa_env_t *e, uint8_t data) {
  e->phase = 0;
  e->pos = 0;
  e->shape = (uint8_t)((data >> 1) & 7u);
  e->inv_right = (uint8_t)(data & 1u);
  e->ext_clk = (uint8_t)((data & 0x20u) != 0);
  e->nphases = saa_env_shapes[e->shape].nphases;
  e->looping = saa_env_shapes[e->shape].looping;
  e->res = (data & 0x10u) ? 2u : 1u;
  e->enabled = (uint8_t)((data & 0x80u) != 0);
  if (e->enabled) {
    e->ended = 0;
  } else {
    e->ended = 1;
    e->phase = 0;
    e->pos = 0;
  }
  env_set_levels(e);
}

static void env_set_ctrl(saa_env_t *e, uint8_t data) {
  uint8_t en = (uint8_t)((data & 0x80u) != 0);
  if (!en && !e->enabled) return;
  e->enabled = en;
  if (!e->enabled) {
    e->ended = 1;
    return;
  }
  uint8_t new_res = (data & 0x10u) ? 2u : 1u;
  if (e->res == 1 && new_res == 2)      e->pos &= 0x0Eu;
  else if (e->res == 2 && new_res == 1) e->pos |= 0x01u;
  e->res = new_res;

  if (e->ended) {
    env_load_data(e, data);
    e->new_data = 0;
  } else {
    env_set_levels(e);
    e->new_data = 1;
    e->next_data = data;
  }
}

static inline void env_tick(saa_env_t *e) {
  if (!e->enabled) {
    e->ended = 1;
    e->phase = 0;
    e->pos = 0;
    return;
  }
  if (e->ended) return;

  e->pos = (uint8_t)(e->pos + e->res);
  int proc_new = 0;
  if (e->pos >= 16u) {
    e->phase++;
    if (e->phase == e->nphases) {
      if (!e->looping) {
        e->ended = 1;
        proc_new = 1;
      } else {
        e->ended = 0;
        e->phase = 0;
        e->pos = (uint8_t)(e->pos - 16u);
        proc_new = 1;
      }
    } else {
      e->ended = 0;
      e->pos = (uint8_t)(e->pos - 16u);
    }
  } else {
    e->ended = 0;
  }

  if (e->new_data && proc_new) {
    e->new_data = 0;
    env_load_data(e, e->next_data);
  } else {
    env_set_levels(e);
  }
}

static inline void env_int_clock(saa_env_t *e) {
  if (e->enabled && !e->ext_clk) env_tick(e);
}

static inline void env_ext_clock(saa_env_t *e) {
  if (e->enabled && e->ext_clk) env_tick(e);
}

// ---- Noise (18-bit Galois LFSR, poly x^18 + x^11 + 1 = 0x20400) ----

static inline void noise_step_lfsr(saa_noise_t *n) {
  if (n->lfsr & 1u) n->lfsr = (n->lfsr >> 1) ^ 0x20400u;
  else              n->lfsr >>= 1;
}

static inline void noise_trigger(saa_noise_t *n) {
  if (n->source == 3u) noise_step_lfsr(n);
}

// ---- Oscillator ----

static inline void osc_set_add(saa_osc_t *o) {
  o->add = saa_freq_tbl[((uint32_t)o->cur_oct << 8) | o->cur_off];
}

static void osc_set_offset(saa_osc_t *o, uint8_t off) {
  if (!o->sync) {
    o->nxt_off = off;
    o->new_data = 1;
    if (o->nxt_oct == o->cur_oct) o->ignore_off = 1;
  } else {
    o->new_data = 0;
    o->ignore_off = 0;
    o->cur_off = off;
    o->nxt_off = off;
    o->cur_oct = o->nxt_oct;
    osc_set_add(o);
  }
}

static void osc_set_octave(saa_osc_t *o, uint8_t oct) {
  if (!o->sync) {
    o->nxt_oct = oct;
    o->new_data = 1;
    o->ignore_off = 0;
  } else {
    o->new_data = 0;
    o->ignore_off = 0;
    o->cur_oct = oct;
    o->nxt_oct = oct;
    o->cur_off = o->nxt_off;
    osc_set_add(o);
  }
}

static inline void osc_sync(saa_osc_t *o, uint8_t sync) {
  o->sync = sync;
  if (sync) {
    o->cnt = 0;
    o->level = 1;
    o->cur_oct = o->nxt_oct;
    o->cur_off = o->nxt_off;
    osc_set_add(o);
  }
}

// Cold slow-path for oscillator half-cycle toggle (only hit ~5-15% of sub-ticks)
__attribute__((noinline))
static uint8_t osc_overflow(saa1099_t *s, saa_osc_t *o, uint32_t c, uint32_t sr_limit) {
  do {
    c -= sr_limit;
    o->level ^= 1u;
    if (o->conn_mode == 1u)      env_int_clock(&s->env[o->conn_idx]);
    else if (o->conn_mode == 2u) noise_trigger(&s->noise[o->conn_idx]);
    if (o->new_data) {
      o->cur_oct = o->nxt_oct;
      if (!o->ignore_off) {
        o->cur_off = o->nxt_off;
        o->new_data = 0;
      }
      o->ignore_off = 0;
      osc_set_add(o);
    }
  } while (c >= sr_limit);
  o->cnt = c;
  return o->level;
}

static inline uint8_t osc_tick_fast(saa1099_t *s, saa_osc_t *o, uint32_t sr_limit) {
  uint32_t c = o->cnt + o->add;
  if (__builtin_expect(c >= sr_limit, 0)) {
    return osc_overflow(s, o, c, sr_limit);
  }
  o->cnt = c;
  return o->level;
}

// ---- Public API ----

void saa1099_init(saa1099_t *s, uint32_t clock, uint32_t sample_rate, uint8_t oversample) {
  memset(s, 0, sizeof(*s));
  if (!clock) clock = 8000000u;
  if (!sample_rate) sample_rate = 48000u;
  if (oversample > 3u) oversample = 3u;
  s->clock = clock;
  s->sample_rate = sample_rate;
  s->oversample = oversample;
  s->sr_limit = sample_rate << (12u + oversample);

  saa_build_freq_table(clock);

  for (int i = 0; i < 2; i++) {
    s->noise[i].lfsr = 0xFFFFFFFFu;
    s->noise[i].add_base = clock << 4; // (clock / 256) << 12
    s->noise[i].add = s->noise[i].add_base;
    s->env[i].ended = 1;
    s->env[i].res = 1;
    env_set_ctrl(&s->env[i], 0);
  }

  // Oscillator connections: 0->noise0, 1->env0, 3->noise1, 4->env1
  for (int i = 0; i < 6; i++) {
    s->osc[i].level = 1;
    osc_set_add(&s->osc[i]);
    s->amp[i].mute = 1;
    s->amp[i].noise_idx = (uint8_t)(i >= 3 ? 1 : 0);
    s->pan[i] = 128;
  }
  s->osc[0].conn_mode = 2; s->osc[0].conn_idx = 0;
  s->osc[1].conn_mode = 1; s->osc[1].conn_idx = 0;
  s->osc[3].conn_mode = 2; s->osc[3].conn_idx = 1;
  s->osc[4].conn_mode = 1; s->osc[4].conn_idx = 1;
  s->amp[2].use_env = 1; s->amp[2].env_idx = 0;
  s->amp[5].use_env = 1; s->amp[5].env_idx = 1;
}

void saa1099_clear(saa1099_t *s) {
  saa1099_write(s, 28, 2);
  for (int i = 31; i >= 0; i--) {
    if (i != 28) saa1099_write(s, (uint8_t)i, 0);
  }
  saa1099_write(s, 28, 0);
  saa1099_write_addr(s, 0);
  s->hp_l = s->hp_r = 0;
}

void saa1099_write_addr(saa1099_t *s, uint8_t reg) {
  uint8_t r = reg & 31u;
  s->cur_reg = r;
  if (r == 24u)      env_ext_clock(&s->env[0]);
  else if (r == 25u) env_ext_clock(&s->env[1]);
}

void saa1099_write_data(saa1099_t *s, uint8_t data) {
  uint8_t r = s->cur_reg;
  s->regs[r] = data;

  if (r < 6u) {
    saa_amp_t *a = &s->amp[r];
    if (data != a->last_byte) {
      a->last_byte = data;
      a->left_lvl = data & 0x0Fu;
      a->right_lvl = (data >> 4) & 0x0Fu;
      int tot = (int)a->left_lvl + (int)a->right_lvl;
      if (tot > 0) {
        s->pan[r] = (uint8_t)((int)a->right_lvl * 255 / tot);
      }
    }
  } else if (r >= 8u && r <= 13u) {
    osc_set_offset(&s->osc[r - 8u], data);
  } else if (r >= 16u && r <= 18u) {
    int base = (r - 16u) * 2;
    osc_set_octave(&s->osc[base],     data & 0x07u);
    osc_set_octave(&s->osc[base + 1], (data >> 4) & 0x07u);
  } else if (r == 20u) {
    for (int i = 0; i < 6; i++) {
      if (data & (1u << i)) s->amp[i].mix_mode |= 1u;
      else                  s->amp[i].mix_mode &= ~1u;
    }
  } else if (r == 21u) {
    for (int i = 0; i < 6; i++) {
      if (data & (1u << i)) s->amp[i].mix_mode |= 2u;
      else                  s->amp[i].mix_mode &= ~2u;
    }
  } else if (r == 22u) {
    uint8_t s0 = data & 3u, s1 = (data >> 4) & 3u;
    s->noise[0].source = s0;
    s->noise[0].add = s->noise[0].add_base >> s0;
    s->noise[1].source = s1;
    s->noise[1].add = s->noise[1].add_base >> s1;
  } else if (r == 24u) {
    env_set_ctrl(&s->env[0], data);
  } else if (r == 25u) {
    env_set_ctrl(&s->env[1], data);
  } else if (r == 28u) {
    uint8_t sync = (uint8_t)((data & 2u) != 0);
    if (sync != s->sync) {
      s->sync = sync;
      for (int i = 0; i < 6; i++) {
        osc_sync(&s->osc[i], sync);
        s->amp[i].sync = sync;
      }
      for (int i = 0; i < 2; i++) {
        if (sync) s->noise[i].cnt = 0;
        s->noise[i].sync = sync;
      }
    }
    uint8_t en = (uint8_t)((data & 1u) != 0);
    if (en != s->out_enable) {
      s->out_enable = en;
      for (int i = 0; i < 6; i++) s->amp[i].mute = (uint8_t)(!en);
    }
  }
}

void saa1099_write(saa1099_t *s, uint8_t reg, uint8_t data) {
  saa1099_write_addr(s, reg);
  saa1099_write_data(s, data);
}

void saa1099_render(saa1099_t *s, int32_t *bl, int32_t *br, int n) {
  const uint32_t sr_limit = s->sr_limit;
  const uint8_t os = s->oversample;
  const int sub_n = 1 << os;
  const uint8_t muted = !s->out_enable || s->sync;
  int32_t hp_l = s->hp_l, hp_r = s->hp_r;

  if (muted) {
    // Still advance oscillators when out_enable==0 and !sync, otherwise silent
    if (!s->sync) {
      uint32_t steps = (uint32_t)(n << os);
      for (int c = 0; c < 6; c++) {
        uint64_t tot = (uint64_t)s->osc[c].cnt + (uint64_t)s->osc[c].add * steps;
        s->osc[c].cnt = (uint32_t)(tot % sr_limit);
      }
    }
    for (int i = 0; i < n; i++) {
      int32_t yl = -(hp_l >> 11);
      int32_t yr = -(hp_r >> 11);
      hp_l += yl; hp_r += yr;
      bl[i] += yl; br[i] += yr;
    }
    s->hp_l = hp_l; s->hp_r = hp_r;
    for (int c = 0; c < 6; c++) s->vu[c] = 0;
    return;
  }

  // Precompute per-channel constant gains & modes outside the sample loop
  uint32_t gl_tone[6], gr_tone[6];
  uint8_t  mode[6], env_on[6];
  for (int c = 0; c < 6; c++) {
    const saa_amp_t *a = &s->amp[c];
    mode[c] = a->mix_mode;
    env_on[c] = (uint8_t)(a->use_env && s->env[a->env_idx].enabled);
    gl_tone[c] = (uint32_t)a->left_lvl << 4;
    gr_tone[c] = (uint32_t)a->right_lvl << 4;
  }
  const int n0_int = (s->noise[0].source != 3u);
  const int n1_int = (s->noise[1].source != 3u);

  for (int i = 0; i < n; i++) {
    uint32_t acc_l = 0, acc_r = 0;
    for (int sub = 0; sub < sub_n; sub++) {
      if (n0_int) {
        uint32_t nc = s->noise[0].cnt + s->noise[0].add;
        if (__builtin_expect(nc >= sr_limit, 0)) {
          do { nc -= sr_limit; noise_step_lfsr(&s->noise[0]); } while (nc >= sr_limit);
        }
        s->noise[0].cnt = nc;
      }
      if (n1_int) {
        uint32_t nc = s->noise[1].cnt + s->noise[1].add;
        if (__builtin_expect(nc >= sr_limit, 0)) {
          do { nc -= sr_limit; noise_step_lfsr(&s->noise[1]); } while (nc >= sr_limit);
        }
        s->noise[1].cnt = nc;
      }
      uint8_t n0 = (uint8_t)(s->noise[0].lfsr & 1u);
      uint8_t n1 = (uint8_t)(s->noise[1].lfsr & 1u);

      for (int c = 0; c < 6; c++) {
        uint8_t tone = osc_tick_fast(s, &s->osc[c], sr_limit);
        // Refresh noise latch immediately after osc 0 / osc 3 may have triggered LFSR (source == 3)
        if (c == 0 && !n0_int) n0 = (uint8_t)(s->noise[0].lfsr & 1u);
        else if (c == 3 && !n1_int) n1 = (uint8_t)(s->noise[1].lfsr & 1u);
        uint8_t m = mode[c];
        if (!env_on[c]) {
          if (m == 1u) {
            if (tone) { acc_l += gl_tone[c] << 1; acc_r += gr_tone[c] << 1; }
          } else if (m == 2u) {
            uint8_t nv = (c < 3) ? n0 : n1;
            if (nv) { acc_l += gl_tone[c] << 1; acc_r += gr_tone[c] << 1; }
          } else if (m == 3u && tone) {
            uint8_t nv = (c < 3) ? n0 : n1;
            uint32_t mul = 2u - nv;
            acc_l += gl_tone[c] * mul;
            acc_r += gr_tone[c] * mul;
          }
        } else {
          uint8_t nv = (c < 3) ? n0 : n1;
          uint8_t inter = (m == 1u) ? (uint8_t)(tone << 1)
                        : (m == 2u) ? (uint8_t)(nv << 1)
                        : (m == 3u) ? (uint8_t)(tone * (2u - nv)) : 0u;
          const saa_amp_t *a = &s->amp[c];
          const saa_env_t *e = &s->env[a->env_idx];
          uint32_t inv = 2u - inter;
          if (inv) {
            acc_l += (uint32_t)saa_pdm4[a->left_lvl >> 1][e->left_lvl] * inv;
            acc_r += (uint32_t)saa_pdm4[a->right_lvl >> 1][e->right_lvl] * inv;
          }
        }
      }
    }

    // Average oversampled sub-ticks (0..2880) and scale by 11 (exact Dave Hooper SAASound
    // DEFAULT_UNBOOSTED_MULTIPLIER = 11.35: 2880 * 11 = 31680, zero overdrive/clipping!)
    int32_t raw_l = (int32_t)((acc_l >> os) * 11u);
    int32_t raw_r = (int32_t)((acc_r >> os) * 11u);

    // DC-blocking high-pass filter (fc ~ 3.7 Hz @ 48 kHz, Q11 integrator)
    int32_t yl = raw_l - (hp_l >> 11);
    int32_t yr = raw_r - (hp_r >> 11);
    hp_l += yl;
    hp_r += yr;

    bl[i] += yl;
    br[i] += yr;
  }

  s->hp_l = hp_l;
  s->hp_r = hp_r;

  // Update per-channel VU telemetry (0..255)
  for (int c = 0; c < 6; c++) {
    const saa_amp_t *a = &s->amp[c];
    uint8_t mx = a->left_lvl > a->right_lvl ? a->left_lvl : a->right_lvl;
    if (env_on[c]) {
      const saa_env_t *e = &s->env[a->env_idx];
      uint8_t el = e->left_lvl > e->right_lvl ? e->left_lvl : e->right_lvl;
      uint32_t v = ((uint32_t)saa_pdm4[mx >> 1][el] * 255u) / 212u;
      s->vu[c] = (uint8_t)(v > 255u ? 255u : v);
    } else if (a->mix_mode) {
      s->vu[c] = (uint8_t)(mx * 17u);
    } else {
      s->vu[c] = 0;
    }
  }
}
