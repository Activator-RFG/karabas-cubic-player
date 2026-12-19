// Fast YM (.fym) player: zlib-compressed 14-register column-major AY/YM dump.
// Inflates into the dedicated 2 MB SDRAM slot arena via libxmp's miniz tinfl.
#pragma once
#include "ZXTuneTables.h"

extern "C" size_t libxmp_tinfl_decompress_mem_to_mem(
    void *pOut_buf, size_t out_buf_len,
    const void *pSrc_buf, size_t src_buf_len, int flags);

struct FYMState {
  ZXTArena arena;
  const uint8_t *buf;
  uint32_t data_off;
  uint32_t frame_count;
  uint32_t loop_frame;
  uint32_t clock_rate;
  uint32_t frame_rate;
  uint32_t cur_frame;
  char title[64];
};

static bool FYM_Detect(unsigned char *d, unsigned long sz) {
  if (!d || sz < 16) return false;
  // Valid zlib header (CM=8 deflate, CINFO<=7, FCHECK mod 31 == 0, no preset dict)
  if ((d[0] & 0x0F) != 8) return false;
  if ((d[0] >> 4) > 7) return false;
  if (d[1] & 0x20) return false;
  uint16_t hdr = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
  if ((hdr % 31u) != 0) return false;
  return true;
}

static void FYM_Init(AYSongInfo &info) {
  info.data = 0;
  if (!info.module || info.module_len < 16) return;
  if (!FYM_Detect(info.module, info.module_len)) return;

  FYMState *st = (FYMState *)calloc(1, sizeof(FYMState));
  if (!st) return;

  st->arena.init(&info == &ayi2);
  if (!st->arena.base || st->arena.cap < 64) {
    st->arena.release();
    free(st);
    return;
  }

  size_t out_sz = libxmp_tinfl_decompress_mem_to_mem(
      st->arena.base, st->arena.cap,
      info.module, info.module_len, 1 /* TINFL_FLAG_PARSE_ZLIB_HEADER */);
  if (out_sz == (size_t)-1 || out_sz < 24) {
    st->arena.release();
    free(st);
    return;
  }

  const uint8_t *b = st->arena.base;
  uint32_t off = zxt_le32(b + 0);
  uint32_t frames = zxt_le32(b + 4);
  uint32_t loop = zxt_le32(b + 8);
  uint32_t clk = zxt_le32(b + 12);
  uint32_t hz = zxt_le32(b + 16);

  if (off < 20 || off >= out_sz || frames == 0 || frames > 300000u ||
      (uint64_t)off + (uint64_t)frames * 14u > (uint64_t)out_sz) {
    st->arena.release();
    free(st);
    return;
  }
  if (loop >= frames) loop = 0;
  if (hz < 10 || hz > 400) hz = 50;

  st->buf = b;
  st->data_off = off;
  st->frame_count = frames;
  st->loop_frame = loop;
  st->clock_rate = clk;
  st->frame_rate = hz;
  st->cur_frame = 0;

  // Parse NUL-terminated track_name and author_name between bytes 20..off
  const char *t_str = "";
  const char *a_str = "";
  uint32_t p = 20;
  if (p < off) {
    t_str = (const char *)(b + p);
    while (p < off && b[p] != 0) p++;
    if (p < off) p++;
  }
  if (p < off) {
    a_str = (const char *)(b + p);
  }
  // Format "Author - Track" or whichever is non-empty
  int o = 0;
  if (a_str[0]) {
    for (int i = 0; a_str[i] && o < 62; i++) {
      unsigned char c = (unsigned char)a_str[i];
      st->title[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
    }
    while (o > 0 && st->title[o - 1] == ' ') o--;
  }
  if (t_str[0]) {
    if (o > 0 && o + 3 < 62) { st->title[o++] = ' '; st->title[o++] = '-'; st->title[o++] = ' '; }
    for (int i = 0; t_str[i] && o < 62; i++) {
      unsigned char c = (unsigned char)t_str[i];
      st->title[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
    }
    while (o > 0 && st->title[o - 1] == ' ') o--;
  }
  st->title[o] = 0;

  info.data = st;
  info.Length = frames;
  info.Loop = loop;
  info.int_freq = (int)hz;
  info.Name = st->title;
  ay_resetay(&info, 0);
}

static void FYM_GetInfo(AYSongInfo &info) {
  (void)info; // populated in FYM_Init
}

static void FYM_Play(AYSongInfo &info) {
  FYMState *st = (FYMState *)info.data;
  if (!st || !st->buf || st->frame_count == 0) return;
  uint32_t f = st->cur_frame;
  uint32_t fc = st->frame_count;
  const uint8_t *base = st->buf + st->data_off;
  for (int r = 0; r < 13; r++) {
    ay_writeay(&info, r, base[(uint32_t)r * fc + f]);
  }
  uint8_t r13 = base[13u * fc + f];
  if (r13 != 0xFF) {
    ay_writeay(&info, 13, r13);
  }
  if (++st->cur_frame >= fc) {
    st->cur_frame = st->loop_frame;
  }
}

static void FYM_Cleanup(AYSongInfo &info) {
  FYMState *st = (FYMState *)info.data;
  if (st) {
    st->arena.release();
    free(st);
    info.data = 0;
  }
}
