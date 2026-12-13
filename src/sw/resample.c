#include "resample.h"
#include "sdram_fast.h"
#include <string.h>

void rs_init(rs_t *rs, uint32_t rate) {
  memset(rs, 0, sizeof(rs_t));
  rs->rate = rate;
  if (rate != 0 && rate != 48000) {
    rs->step = (uint32_t)(((uint64_t)rate << 16) / 48000u);
    if (!rs->step) rs->step = 1;
  }
}

int rs_frame(rs_t *rs, int16_t l, int16_t r, int16_t out[2][2]) {
  if (rs->rate == 48000 || rs->rate == 0) {
    out[0][0] = l;
    out[0][1] = r;
    return 1;
  }

  int32_t li = (int32_t)l;
  int32_t ri = (int32_t)r;

  if (!rs->init) {
    rs->prev_l = li;
    rs->prev_r = ri;
    rs->y0_l = rs->y1_l = rs->y2_l = li;
    rs->y0_r = rs->y1_r = rs->y2_r = ri;
    rs->phase = 0;
    rs->init = 1;
    return 0;
  }

  int out_count = 0;
  while (rs->phase < 65536u && out_count < 2) {
    int32_t f = (int32_t)(rs->phase >> 1);
    int32_t out_l = rs->prev_l + (((li - rs->prev_l) * f) >> 15);
    int32_t out_r = rs->prev_r + (((ri - rs->prev_r) * f) >> 15);
    out[out_count][0] = (int16_t)out_l;
    out[out_count][1] = (int16_t)out_r;
    out_count++;
    rs->phase += rs->step;
  }
  rs->phase -= 65536u;
  rs->prev_l = li;
  rs->prev_r = ri;
  return out_count;
}

static inline int32_t mulh32(int32_t a, int32_t b) {
  int32_t r;
  asm ("mulh %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static inline int32_t clip15_fast(int32_t x) {
  int32_t s = x >> 31;
  if ((x >> 15) != s) x = s ^ 32767;
  return x;
}

// 4-point cubic Hermite (Catmull-Rom) in pure 32-bit RV32IM mulh (zero overflow,
// minimal register pressure so L and R evaluate sequentially without stack spills).
static inline int32_t hermite4(int32_t y0, int32_t y1, int32_t y2, int32_t y3, int32_t f31) {
  int32_t d  = y1 - y2;
  int32_t c3 = y3 - y0 + d + (d << 1);
  int32_t c2 = (y0 << 1) - (y1 << 2) - y1 + (y2 << 2) - y3;
  int32_t c1 = y2 - y0;
  int32_t v  = (mulh32(c3, f31) << 1) + c2;
  v = (mulh32(v, f31) << 1) + c1;
  return clip15_fast(mulh32(v, f31) + y1);
}

__attribute__((noinline))
int pcm_emit_to_fifo(
    const int16_t *pcm, int frames, int ch, uint32_t rate, int vol,
    rs_t *rs, int32_t *last_l, int32_t *last_r, int32_t *peak_l, int32_t *peak_r) {
  if (frames <= 0) return 0;
  int32_t pl = *peak_l, pr = *peak_r;
  int32_t ll = *last_l, lr = *last_r;
  int written = 0;

  if (rate == 48000u || rate == 0u) {
    if (vol == 64 && ch == 2) {
      const int16_t *p = pcm;
      const int16_t *pe = p + frames * 2;
      while (p < pe) {
        int32_t l = p[0], r = p[1];
        MMIO(0x70) = ((uint32_t)(uint16_t)l << 16) | (uint16_t)r;
        if (((uintptr_t)p & 12u) == 0u) {
          int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
          if (al > pl) pl = al;
          if (ar > pr) pr = ar;
        }
        ll = l; lr = r;
        p += 2;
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
    const int16_t *p = pcm;
    if (!rs->init) {
      int32_t s0l = p[0];
      int32_t s0r = (ch == 1) ? s0l : p[1];
      rs->y0_l = rs->y1_l = rs->y2_l = s0l;
      rs->y0_r = rs->y1_r = rs->y2_r = s0r;
      rs->phase = 0;
      rs->init = 1;
      p += ch;
      frames--;
      if (frames <= 0) {
        *last_l = s0l; *last_r = s0r;
        return 0;
      }
    }

    uint32_t step = rs->step;
    uint32_t phase = rs->phase;
    int32_t y0l = rs->y0_l, y1l = rs->y1_l, y2l = rs->y2_l;
    int32_t y0r = rs->y0_r, y1r = rs->y1_r, y2r = rs->y2_r;

    if (ch == 2 && vol == 64) {
      const int16_t *pe = p + frames * 2;
      while (p < pe) {
        int32_t y3l = p[0], y3r = p[1];
        if (((uintptr_t)p & 12u) == 0u) {
          int32_t al = y3l < 0 ? -y3l : y3l, ar = y3r < 0 ? -y3r : y3r;
          if (al > pl) pl = al;
          if (ar > pr) pr = ar;
        }
        while (phase < 65536u) {
          int32_t f31 = (int32_t)(phase << 15);
          int32_t ol = hermite4(y0l, y1l, y2l, y3l, f31);
          int32_t or_ = hermite4(y0r, y1r, y2r, y3r, f31);
          MMIO(0x70) = ((uint32_t)(uint16_t)ol << 16) | (uint16_t)or_;
          written++;
          phase += step;
        }
        phase -= 65536u;
        y0l = y1l; y1l = y2l; y2l = y3l;
        y0r = y1r; y1r = y2r; y2r = y3r;
        p += 2;
      }
      ll = y2l; lr = y2r;
    } else {
      int full_vol = (vol == 64);
      for (int i = 0; i < frames; i++, p += ch) {
        int32_t y3l = p[0];
        int32_t y3r = (ch == 1) ? y3l : p[1];
        while (phase < 65536u) {
          int32_t f31 = (int32_t)(phase << 15);
          int32_t ol = hermite4(y0l, y1l, y2l, y3l, f31);
          int32_t or_ = hermite4(y0r, y1r, y2r, y3r, f31);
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
        y0l = y1l; y1l = y2l; y2l = y3l;
        y0r = y1r; y1r = y2r; y2r = y3r;
      }
    }
    rs->phase = phase;
    rs->y0_l = y0l; rs->y1_l = y1l; rs->y2_l = y2l;
    rs->y0_r = y0r; rs->y1_r = y1r; rs->y2_r = y2r;
  }

  *last_l = ll; *last_r = lr;
  *peak_l = pl; *peak_r = pr;
  audio_note_written(written);
  return written;
}

__attribute__((noinline))
int pcm32_emit_to_fifo(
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
    int i0 = 0;
    if (!rs->init) {
      int32_t s0l = clip15_fast(src_l[0] >> 9);
      int32_t s0r = src_r ? clip15_fast(src_r[0] >> 9) : s0l;
      rs->y0_l = rs->y1_l = rs->y2_l = s0l;
      rs->y0_r = rs->y1_r = rs->y2_r = s0r;
      rs->phase = 0;
      rs->init = 1;
      i0 = 1;
      if (frames <= 1) {
        *last_l = s0l; *last_r = s0r;
        return 0;
      }
    }

    uint32_t step = rs->step;
    uint32_t phase = rs->phase;
    int32_t y0l = rs->y0_l, y1l = rs->y1_l, y2l = rs->y2_l;
    int32_t y0r = rs->y0_r, y1r = rs->y1_r, y2r = rs->y2_r;

    if (src_r && full_vol) {
      const int32_t *pl_src = src_l + i0;
      const int32_t *pr_src = src_r + i0;
      const int32_t *pl_end = src_l + frames;
      while (pl_src < pl_end) {
        int32_t y3l = clip15_fast(*pl_src++ >> 9);
        int32_t y3r = clip15_fast(*pr_src++ >> 9);
        if (((uintptr_t)pl_src & 12u) == 0u) {
          int32_t al = y3l < 0 ? -y3l : y3l, ar = y3r < 0 ? -y3r : y3r;
          if (al > pl) pl = al;
          if (ar > pr) pr = ar;
        }
        while (phase < 65536u) {
          int32_t f31 = (int32_t)(phase << 15);
          int32_t ol = hermite4(y0l, y1l, y2l, y3l, f31);
          int32_t or_ = hermite4(y0r, y1r, y2r, y3r, f31);
          MMIO(0x70) = ((uint32_t)(uint16_t)ol << 16) | (uint16_t)or_;
          written++;
          phase += step;
        }
        phase -= 65536u;
        y0l = y1l; y1l = y2l; y2l = y3l;
        y0r = y1r; y1r = y2r; y2r = y3r;
      }
      ll = y2l; lr = y2r;
    } else {
      for (int i = i0; i < frames; i++) {
        int32_t y3l = clip15_fast(src_l[i] >> 9);
        int32_t y3r = src_r ? clip15_fast(src_r[i] >> 9) : y3l;
        while (phase < 65536u) {
          int32_t f31 = (int32_t)(phase << 15);
          int32_t ol = hermite4(y0l, y1l, y2l, y3l, f31);
          int32_t or_ = hermite4(y0r, y1r, y2r, y3r, f31);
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
        y0l = y1l; y1l = y2l; y2l = y3l;
        y0r = y1r; y1r = y2r; y2r = y3r;
      }
    }
    rs->phase = phase;
    rs->y0_l = y0l; rs->y1_l = y1l; rs->y2_l = y2l;
    rs->y0_r = y0r; rs->y1_r = y1r; rs->y2_r = y2r;
  }

  *last_l = ll; *last_r = lr;
  *peak_l = pl; *peak_r = pr;
  audio_note_written(written);
  return written;
}
