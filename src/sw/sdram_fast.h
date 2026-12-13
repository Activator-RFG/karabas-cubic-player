// Fast aligned 32-bit SDRAM->SRAM copy and PCM->DAC FIFO emitter declarations.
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

int pcm_emit_to_fifo(
    const int16_t *pcm, int frames, int ch, uint32_t rate, int vol,
    rs_t *rs, int32_t *last_l, int32_t *last_r, int32_t *peak_l, int32_t *peak_r);

int pcm32_emit_to_fifo(
    const int32_t *src_l, const int32_t *src_r, int frames, uint32_t rate, int vol,
    rs_t *rs, int32_t *last_l, int32_t *last_r, int32_t *peak_l, int32_t *peak_r);
