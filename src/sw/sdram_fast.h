// Fast aligned 32-bit SDRAM->SRAM copy and tight 32-bit PCM->DAC FIFO emitters.
// Zero write-through SRAM stores inside the inner 48 kHz sample loop!
#pragma once
#include <stdint.h>
#include "mmio.h"
#include "audio.h"
#include "analysis.h"
#include "resample.h"

static inline void sdram_copy_fast(uint8_t *dst, const uint8_t *src, uint32_t n) {
  while (n && ((uintptr_t)src & 3u)) {
    *dst++ = *src++;
    n--;
  }
  if (((uintptr_t)dst & 3u) == 0u) {
    uint32_t *d32 = (uint32_t *)dst;
    const uint32_t *s32 = (const uint32_t *)src;
    while (n >= 16u) {
      uint32_t w0 = s32[0], w1 = s32[1], w2 = s32[2], w3 = s32[3];
      d32[0] = w0; d32[1] = w1; d32[2] = w2; d32[3] = w3;
      s32 += 4; d32 += 4; n -= 16u;
    }
    while (n >= 4u) {
      *d32++ = *s32++;
      n -= 4u;
    }
    dst = (uint8_t *)d32;
    src = (const uint8_t *)s32;
  } else {
    const uint32_t *s32 = (const uint32_t *)src;
    while (n >= 4u) {
      uint32_t w = *s32++;
      dst[0] = (uint8_t)w;
      dst[1] = (uint8_t)(w >> 8);
      dst[2] = (uint8_t)(w >> 16);
      dst[3] = (uint8_t)(w >> 24);
      dst += 4;
      n -= 4u;
    }
    src = (const uint8_t *)s32;
  }
  while (n--) *dst++ = *src++;
}

static inline int tap_chan_scope(int ch, int16_t *dst, int n) {
  if (ch < 0 || ch > 1 || !dst || n <= 0) return 0;
  if (n > 128) n = 128;
  const int16_t *src = (ch == 0) ? an_buf_l : an_buf_r;
  uint16_t base = (uint16_t)((an_wr - (uint16_t)n) & (AN_N - 1u));
  for (int i = 0; i < n; i++) dst[i] = src[(base + (uint16_t)i) & (AN_N - 1u)];
  return n;
}

static inline int pcm_emit_to_fifo(
    const int16_t *pcm, int frames, int ch, uint32_t rate, int vol,
    rs_t *rs, int32_t *last_l, int32_t *last_r, int32_t *peak_l, int32_t *peak_r) {
  if (frames <= 0) return 0;
  int32_t pl = *peak_l, pr = *peak_r;
  int32_t ll = *last_l, lr = *last_r;
  int written = 0;

  if (rate == 48000u || rate == 0u) {
    if (vol == 64 && ch == 2) {
      const int16_t *p = pcm;
      for (int i = 0; i < frames; i++, p += 2) {
        int32_t l = p[0], r = p[1];
        MMIO(0x70) = ((uint32_t)(uint16_t)l << 16) | (uint16_t)r;
        if ((i & 3) == 0) {
          int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
          if (al > pl) pl = al;
          if (ar > pr) pr = ar;
        }
        ll = l; lr = r;
      }
    } else if (vol == 64 && ch == 1) {
      for (int i = 0; i < frames; i++) {
        int32_t l = pcm[i];
        uint32_t u = (uint16_t)l;
        MMIO(0x70) = (u << 16) | u;
        if ((i & 3) == 0) {
          int32_t al = l < 0 ? -l : l;
          if (al > pl) pl = al;
          if (al > pr) pr = al;
        }
        ll = l; lr = l;
      }
    } else {
      const int16_t *p = pcm;
      for (int i = 0; i < frames; i++, p += ch) {
        int32_t l = p[0];
        int32_t r = (ch == 1) ? l : p[1];
        if (vol != 64) { l = (l * vol) >> 6; r = (r * vol) >> 6; }
        MMIO(0x70) = ((uint32_t)(uint16_t)l << 16) | (uint16_t)r;
        if ((i & 3) == 0) {
          int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
          if (al > pl) pl = al;
          if (ar > pr) pr = ar;
        }
        ll = l; lr = r;
      }
    }
    written = frames;
  } else {
    uint32_t step = rs->step;
    uint32_t phase = rs->phase;
    int32_t prev_l = rs->prev_l, prev_r = rs->prev_r;
    int inited = rs->init;
    const int16_t *p = pcm;

    if (ch == 2 && vol == 64) {
      for (int i = 0; i < frames; i++, p += 2) {
        int32_t li = p[0], ri = p[1];
        if (!inited) { prev_l = li; prev_r = ri; phase = 0; inited = 1; continue; }
        int32_t dl = li - prev_l, dr = ri - prev_r;
        if ((i & 3) == 0) {
          int32_t al = li < 0 ? -li : li, ar = ri < 0 ? -ri : ri;
          if (al > pl) pl = al;
          if (ar > pr) pr = ar;
        }
        while (phase < 65536u) {
          int32_t f = (int32_t)(phase >> 1);
          int32_t ol = prev_l + ((dl * f) >> 15);
          int32_t or_ = prev_r + ((dr * f) >> 15);
          MMIO(0x70) = ((uint32_t)(uint16_t)ol << 16) | (uint16_t)or_;
          written++;
          phase += step;
        }
        phase -= 65536u;
        prev_l = li; prev_r = ri;
      }
      ll = prev_l; lr = prev_r;
    } else {
      int full_vol = (vol == 64);
      for (int i = 0; i < frames; i++, p += ch) {
        int32_t li = p[0];
        int32_t ri = (ch == 1) ? li : p[1];
        if (!inited) { prev_l = li; prev_r = ri; phase = 0; inited = 1; continue; }
        int32_t dl = li - prev_l, dr = ri - prev_r;
        while (phase < 65536u) {
          int32_t f = (int32_t)(phase >> 1);
          int32_t ol = prev_l + ((dl * f) >> 15);
          int32_t or_ = prev_r + ((dr * f) >> 15);
          if (!full_vol) { ol = (ol * vol) >> 6; or_ = (or_ * vol) >> 6; }
          MMIO(0x70) = ((uint32_t)(uint16_t)ol << 16) | (uint16_t)or_;
          if ((written & 3) == 0) {
            int32_t al = ol < 0 ? -ol : ol, ar = or_ < 0 ? -or_ : or_;
            if (al > pl) pl = al;
            if (ar > pr) pr = ar;
          }
          ll = ol; lr = or_;
          written++;
          phase += step;
        }
        phase -= 65536u;
        prev_l = li; prev_r = ri;
      }
    }
    rs->phase = phase;
    rs->prev_l = prev_l;
    rs->prev_r = prev_r;
    rs->init = inited;
  }

  *last_l = ll; *last_r = lr;
  *peak_l = pl; *peak_r = pr;
  audio_note_written(written);
  return written;
}

static inline int32_t clip15_fast(int32_t x) {
  int32_t s = x >> 31;
  if ((x >> 15) != s) x = s ^ 32767;
  return x;
}

// Direct Tremor planar int32 (Q9) -> DAC FIFO emitter (zero intermediate SRAM buffer!)
static inline int pcm32_emit_to_fifo(
    const int32_t *src_l, const int32_t *src_r, int frames, uint32_t rate, int vol,
    rs_t *rs, int32_t *last_l, int32_t *last_r, int32_t *peak_l, int32_t *peak_r) {
  if (frames <= 0) return 0;
  int32_t pl = *peak_l, pr = *peak_r;
  int32_t ll = *last_l, lr = *last_r;
  int written = 0;
  int full_vol = (vol == 64);

  if (rate == 48000u || rate == 0u) {
    for (int i = 0; i < frames; i++) {
      int32_t l = clip15_fast(src_l[i] >> 9);
      int32_t r = src_r ? clip15_fast(src_r[i] >> 9) : l;
      if (!full_vol) { l = (l * vol) >> 6; r = (r * vol) >> 6; }
      MMIO(0x70) = ((uint32_t)(uint16_t)l << 16) | (uint16_t)r;
      if ((i & 3) == 0) {
        int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
        if (al > pl) pl = al;
        if (ar > pr) pr = ar;
      }
      ll = l; lr = r;
    }
    written = frames;
  } else {
    uint32_t step = rs->step;
    uint32_t phase = rs->phase;
    int32_t prev_l = rs->prev_l, prev_r = rs->prev_r;
    int inited = rs->init;

    if (src_r && full_vol) {
      for (int i = 0; i < frames; i++) {
        int32_t li = clip15_fast(src_l[i] >> 9);
        int32_t ri = clip15_fast(src_r[i] >> 9);
        if (!inited) { prev_l = li; prev_r = ri; phase = 0; inited = 1; continue; }
        int32_t dl = li - prev_l, dr = ri - prev_r;
        if ((i & 3) == 0) {
          int32_t al = li < 0 ? -li : li, ar = ri < 0 ? -ri : ri;
          if (al > pl) pl = al;
          if (ar > pr) pr = ar;
        }
        while (phase < 65536u) {
          int32_t f = (int32_t)(phase >> 1);
          int32_t ol = prev_l + ((dl * f) >> 15);
          int32_t or_ = prev_r + ((dr * f) >> 15);
          MMIO(0x70) = ((uint32_t)(uint16_t)ol << 16) | (uint16_t)or_;
          written++;
          phase += step;
        }
        phase -= 65536u;
        prev_l = li; prev_r = ri;
      }
      ll = prev_l; lr = prev_r;
    } else {
      for (int i = 0; i < frames; i++) {
        int32_t li = clip15_fast(src_l[i] >> 9);
        int32_t ri = src_r ? clip15_fast(src_r[i] >> 9) : li;
        if (!inited) { prev_l = li; prev_r = ri; phase = 0; inited = 1; continue; }
        int32_t dl = li - prev_l, dr = ri - prev_r;
        while (phase < 65536u) {
          int32_t f = (int32_t)(phase >> 1);
          int32_t ol = prev_l + ((dl * f) >> 15);
          int32_t or_ = prev_r + ((dr * f) >> 15);
          if (!full_vol) { ol = (ol * vol) >> 6; or_ = (or_ * vol) >> 6; }
          MMIO(0x70) = ((uint32_t)(uint16_t)ol << 16) | (uint16_t)or_;
          if ((written & 3) == 0) {
            int32_t al = ol < 0 ? -ol : ol, ar = or_ < 0 ? -or_ : or_;
            if (al > pl) pl = al;
            if (ar > pr) pr = ar;
          }
          ll = ol; lr = or_;
          written++;
          phase += step;
        }
        phase -= 65536u;
        prev_l = li; prev_r = ri;
      }
    }
    rs->phase = phase;
    rs->prev_l = prev_l;
    rs->prev_r = prev_r;
    rs->init = inited;
  }

  *last_l = ll; *last_r = lr;
  *peak_l = pl; *peak_r = pr;
  audio_note_written(written);
  return written;
}
