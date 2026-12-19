// Fast 100% integer Q16 Amiga Paula 4-channel mixer + hybrid SRAM/SDRAM allocator for RV32IM (75 MHz).
// API-compatible drop-in replacement for Peter Fors' paula.h (MIT License) with zero floats.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "../con_fpga.h"

// ---- Hybrid Zero-Wait-State SRAM (con_ram 64 KB) + SDRAM (8 MB @ CON_UNP_BASE) bump allocator ----
// Hot replayer structs (paula, state, wave tables, softmix_buf <= 16 KB) live in zero-wait-state
// SRAM (con_ram) so VexRiscv write-through stores NEVER stall on SDRAM! Large samples go to SDRAM.
#define AMIGA_SRAM_SIZE   (65536u)
#define AMIGA_ARENA_BASE  (CON_UNP_BASE)
#define AMIGA_ARENA_SIZE  (8u * 1024u * 1024u)

static uint32_t amiga_sram_off  = 0;
static uint32_t amiga_arena_off = 0;

static inline void amiga_arena_reset(void) {
  amiga_sram_off  = 0;
  amiga_arena_off = 0;
}

static inline void *amiga_malloc(size_t sz) {
  if (sz == 0) sz = 1;
  uint32_t need = (uint32_t)((sz + 7u) & ~7u) + 8u;
  if (need <= 16384u && amiga_sram_off + need <= AMIGA_SRAM_SIZE) {
    uint8_t *base = con_ram + amiga_sram_off;
    amiga_sram_off += need;
    *(uint32_t *)base = (uint32_t)sz;
    return (void *)(base + 8u);
  }
  if (amiga_arena_off + need > AMIGA_ARENA_SIZE) return NULL;
  uint8_t *base = (uint8_t *)(uintptr_t)(AMIGA_ARENA_BASE + amiga_arena_off);
  amiga_arena_off += need;
  *(uint32_t *)base = (uint32_t)sz;
  return (void *)(base + 8u);
}

static inline void *amiga_calloc(size_t n, size_t sz) {
  size_t tot = n * sz;
  void *p = amiga_malloc(tot);
  if (p) memset(p, 0, tot);
  return p;
}

static inline void *amiga_realloc(void *ptr, size_t new_sz) {
  if (!ptr) return amiga_malloc(new_sz);
  uint32_t old_sz = *(uint32_t *)((uint8_t *)ptr - 8u);
  if (new_sz <= old_sz) return ptr;
  void *np = amiga_malloc(new_sz);
  if (!np) return NULL;
  memcpy(np, ptr, old_sz);
  return np;
}

static inline void amiga_free(void *ptr) { (void)ptr; }

// ---- Amiga Paula 4-channel hardware model (integer Q16 @ 24 kHz) ----
#define PAULA_NUM_CHANNELS   4
#define PAULA_PAL_CLOCK      3546895
#define PAULA_NTSC_CLOCK     3579545
#define PAULA_DMA_MIN_PERIOD 113
#define PAULA_MODEL_A500     0
#define PAULA_MODEL_A1200    1

struct paula_channel {
  int8_t  *sample;
  uint32_t length;
  uint32_t loop_start;
  uint32_t loop_length;
  uint32_t pos;
  uint32_t pos_q16;        // fractional byte phase [0..65535]
  uint32_t step_q16;       // sample bytes per output sample, Q16
  int8_t  *pending_sample;
  uint32_t pending_pos;
  uint32_t pending_length;
  int8_t   cur;
  int8_t   prev;
  uint16_t volume;         // 0..64
  uint16_t loop_count;     // increments on buffer wrap (for TFMX WaitOnDMA)
  uint8_t  active;
  uint8_t  muted;
  uint8_t  has_pending;
  uint8_t  backwards;
  uint8_t  vu;             // 0..255 live telemetry
};

struct paula {
  struct paula_channel ch[PAULA_NUM_CHANNELS];
  int32_t  sample_rate;
  int32_t  clock;
  uint32_t clock_q16_sr;   // precomputed ((uint64_t)clock << 16) / sample_rate for 32-bit DIVU!
  int32_t  samples_per_tick;
  int32_t  tick_offset;
  int32_t  model;
  int32_t  lp_filter_on;
  int32_t  rc_l, rc_r;     // always-on Amiga A500 RC low-pass state
  int32_t  lp_l, lp_r;     // switchable LED filter state
  int32_t  dc_pl, dc_pr;   // analog output DC-blocking coupling capacitor state
  int32_t  dc_hl, dc_hr;
};

static inline void paula_update_div(struct paula *p) {
  uint32_t sr = p->sample_rate > 0 ? (uint32_t)p->sample_rate : 24000u;
  uint32_t clk = p->clock > 0 ? (uint32_t)p->clock : (uint32_t)PAULA_PAL_CLOCK;
  p->clock_q16_sr = (uint32_t)(((uint64_t)clk << 16) / (uint64_t)sr);
}

static inline void paula_init(struct paula *p, int32_t sample_rate, int32_t tick_rate_hz) {
  memset(p, 0, sizeof(*p));
  p->sample_rate = sample_rate > 0 ? sample_rate : 24000;
  p->clock = PAULA_PAL_CLOCK;
  p->samples_per_tick = p->sample_rate / (tick_rate_hz > 0 ? tick_rate_hz : 50);
  p->model = PAULA_MODEL_A500;
  paula_update_div(p);
}

static inline void paula_set_clock(struct paula *p, int32_t clock_hz) {
  p->clock = clock_hz > 0 ? clock_hz : PAULA_PAL_CLOCK;
  paula_update_div(p);
}

static inline void paula_set_model(struct paula *p, int32_t model) {
  p->model = (model == PAULA_MODEL_A1200) ? PAULA_MODEL_A1200 : PAULA_MODEL_A500;
}

static inline void paula_set_lp_filter(struct paula *p, int32_t on) {
  p->lp_filter_on = on ? 1 : 0;
}

static inline void paula_set_period(struct paula *p, int32_t idx, uint16_t period) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  if (period != 0 && period < PAULA_DMA_MIN_PERIOD) period = PAULA_DMA_MIN_PERIOD;
  if (period == 0) { p->ch[idx].step_q16 = 0; return; }
  p->ch[idx].step_q16 = p->clock_q16_sr / (uint32_t)period;
}

static inline void paula_set_freq_hz(struct paula *p, int32_t idx, uint32_t freq_hz) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  if (freq_hz == 0) { p->ch[idx].step_q16 = 0; return; }
  p->ch[idx].step_q16 = (uint32_t)(((uint64_t)freq_hz << 16) / (uint64_t)p->sample_rate);
}

static inline void paula_set_volume(struct paula *p, int32_t idx, uint16_t volume) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  if (volume > 64) volume = 64;
  p->ch[idx].volume = volume;
}

static inline void paula_set_volume_256(struct paula *p, int32_t idx, uint16_t volume) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  if (volume > 256) volume = 256;
  p->ch[idx].volume = (uint16_t)(volume >> 2);
}

static inline void paula_play_sample(struct paula *p, int32_t idx, int8_t *sample, uint32_t length) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  struct paula_channel *c = &p->ch[idx];
  c->sample = sample;
  c->length = length;
  c->pos = (c->backwards && length > 0) ? (length - 1u) : 0u;
  c->pos_q16 = 0;
  c->loop_start = 0;
  c->loop_length = 0;
  c->has_pending = 0;
  c->pending_sample = NULL;
  c->loop_count = 0;
  c->active = (sample != NULL) && (length > 0);
  c->cur = c->active ? sample[c->pos] : 0;
  c->prev = c->cur;
}

static inline void paula_set_backwards(struct paula *p, int32_t idx, int32_t on) {
  if (idx >= 0 && idx < PAULA_NUM_CHANNELS) p->ch[idx].backwards = on ? 1u : 0u;
}

static inline void paula_set_pos(struct paula *p, int32_t idx, uint32_t byte_offset) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  struct paula_channel *c = &p->ch[idx];
  if (!c->sample || c->length == 0) { c->pos = 0; c->cur = c->prev = 0; return; }
  if (byte_offset >= c->length) byte_offset = c->length - 1u;
  c->pos = byte_offset;
  c->cur = c->prev = c->sample[byte_offset];
}

static inline void paula_queue_sample(struct paula *p, int32_t idx, int8_t *sample, uint32_t start_offset, uint32_t length) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  struct paula_channel *c = &p->ch[idx];
  if (!c->active && sample != NULL && length > 0) {
    c->sample = sample;
    c->pos = start_offset;
    c->pos_q16 = 0;
    c->length = start_offset + length;
    c->has_pending = 0;
    c->pending_sample = NULL;
    c->active = 1;
    c->cur = c->prev = sample[start_offset];
    return;
  }
  c->pending_sample = sample;
  c->pending_pos = start_offset;
  c->pending_length = start_offset + length;
  c->has_pending = (sample != NULL) && (length > 0);
}

static inline void paula_set_loop(struct paula *p, int32_t idx, uint32_t start, uint32_t length) {
  if (idx < 0 || idx >= PAULA_NUM_CHANNELS) return;
  p->ch[idx].loop_start = start;
  p->ch[idx].loop_length = length;
}

static inline void paula_mute(struct paula *p, int32_t idx) {
  if (idx >= 0 && idx < PAULA_NUM_CHANNELS) {
    p->ch[idx].active = 0;
    p->ch[idx].loop_count = 0;
  }
}

static inline void paula_ch_advance(struct paula_channel *c) {
  c->prev = c->cur;
  if (!c->backwards) {
    uint32_t np = c->pos + 1u;
    if (np >= c->length) {
      c->loop_count++;
      if (c->has_pending) {
        c->sample = c->pending_sample;
        np = c->pending_pos;
        c->length = c->pending_length;
        c->has_pending = 0;
        c->pending_sample = NULL;
      } else if (c->loop_length > 0) {
        uint32_t over = np - c->length;
        np = c->loop_start + (over % c->loop_length);
        c->length = c->loop_start + c->loop_length;
      } else {
        c->active = 0;
        c->cur = 0;
        return;
      }
    }
    c->pos = np;
  } else {
    if (c->pos == 0 || (c->loop_length > 0 && c->pos <= c->loop_start)) {
      if (c->has_pending) {
        c->sample = c->pending_sample;
        c->length = c->pending_length;
        c->pos = c->pending_length ? (c->pending_length - 1u) : 0u;
        c->has_pending = 0;
        c->pending_sample = NULL;
      } else if (c->loop_length > 0) {
        c->pos = c->loop_start + c->loop_length - 1u;
      } else {
        c->active = 0;
        c->cur = 0;
        return;
      }
    } else {
      c->pos--;
    }
  }
  c->cur = c->sample[c->pos];
}

// Fast integer Q16 mixer outputting directly to con_fpga int32_t stereo buffers
static inline void paula_mix_i32(struct paula *p, int32_t *bl, int32_t *br, int32_t frames) {
  int32_t rcl = p->rc_l, rcr = p->rc_r;
  int32_t lpl = p->lp_l, lpr = p->lp_r;
  int32_t dpl = p->dc_pl, dpr = p->dc_pr;
  int32_t dhl = p->dc_hl, dhr = p->dc_hr;
  int led = p->lp_filter_on;
  uint8_t pk[4] = { 0, 0, 0, 0 };

  for (int32_t i = 0; i < frames; i++) {
    int32_t sl = 0, sr = 0;
    for (int ci = 0; ci < PAULA_NUM_CHANNELS; ci++) {
      struct paula_channel *c = &p->ch[ci];
      if (!c->active || c->muted || !c->sample || !c->step_q16) continue;
      int32_t frac = (int32_t)((c->pos_q16 >> 8) & 0xFFu);
      int32_t s = (int32_t)c->prev + ((((int32_t)c->cur - (int32_t)c->prev) * frac) >> 8);
      int32_t v = (s * (int32_t)c->volume) << 1; // -16384 .. +16256 per channel
      uint32_t av = (uint32_t)(v < 0 ? -v : v) >> 6;
      if (av > 255u) av = 255u;
      if ((uint8_t)av > pk[ci]) pk[ci] = (uint8_t)av;

      // Authentic Amiga stereo separation (~75% / 25%: ch 0,3 left; ch 1,2 right)
      if (ci == 0 || ci == 3) { sl += (v * 3) >> 2; sr += v >> 2; }
      else                    { sr += (v * 3) >> 2; sl += v >> 2; }

      c->pos_q16 += c->step_q16;
      while (c->pos_q16 >= 65536u) {
        c->pos_q16 -= 65536u;
        paula_ch_advance(c);
        if (!c->active) break;
      }
    }
    // Amiga analog output RC coupling capacitor (blocks synth DC offsets like SoundMon averaging)
    dhl = sl - dpl + ((dhl * 509) >> 9);
    dhr = sr - dpr + ((dhr * 509) >> 9);
    dpl = sl; dpr = sr;
    sl = dhl; sr = dhr;

    // Gentle always-on Amiga A500 post-DAC RC filter (~5.5 kHz @ 24 kHz)
    rcl += ((sl - rcl) * 11) >> 4;
    rcr += ((sr - rcr) * 11) >> 4;
    sl = rcl; sr = rcr;

    if (led) {
      lpl += ((sl - lpl) * 9) >> 4;
      lpr += ((sr - lpr) * 9) >> 4;
      sl = lpl; sr = lpr;
    } else {
      lpl = sl; lpr = sr;
    }
    bl[i] += sl;
    br[i] += sr;
  }
  p->rc_l = rcl; p->rc_r = rcr;
  p->lp_l = lpl; p->lp_r = lpr;
  p->dc_pl = dpl; p->dc_pr = dpr;
  p->dc_hl = dhl; p->dc_hr = dhr;
  for (int ci = 0; ci < 4; ci++) {
    if (pk[ci] > p->ch[ci].vu) p->ch[ci].vu = pk[ci];
    else if (p->ch[ci].vu > 6) p->ch[ci].vu -= 6;
    else p->ch[ci].vu = 0;
  }
}

// Stub so unmodified header *_get_audio(float*) compiles without pulling libgcc soft-fp
static inline void paula_mix_frames(struct paula *p, float *output, int32_t frames) {
  (void)p; (void)output; (void)frames;
}
