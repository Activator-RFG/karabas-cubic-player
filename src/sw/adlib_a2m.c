// AdLib Tracker II (.a2m v1..v14) OPL2/OPL3 engine for Karabas Cubic Player
// Zero-heap, zero-large-BSS: depacker scratch & unpacked patterns live in SDRAM (>= 0x10400000).
// Supports all 6 AT2 compression codecs: SixPack (v1/v5), LZW (v2/v6), LZSS (v3/v7),
// Unpacked (v4/v8), aPlib (v9-v11), LZH (v12-v14); OPL3 18ch + 4-op + percussion + FM/Arp/Vib macros.
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "fmt.h"
#include "mmio.h"

// Hooks into adlib_fpga.c
extern void adlib_opl_w(uint16_t reg, uint8_t val);
extern void adlib_set_ch_ins(int ch, uint8_t ins);
extern void adlib_set_tick_hz(uint32_t hz_num, uint32_t hz_den);

// SDRAM scratch layout (raw A2M file sits at SDRAM_BASE .. +4 MB)
#define A2M_SDRAM_WORK  (SDRAM_BASE + 0x00400000u) // 256 KB depacker temp tables
#define A2M_SDRAM_SONG  (SDRAM_BASE + 0x00460000u) // 1.25 MB unpacked songdata (incl. v9-14 fmreg/arpvib)
#define A2M_SDRAM_PTMP  (SDRAM_BASE + 0x005C0000u) // 384 KB temporary pattern group block
#define A2M_SDRAM_PATS  (SDRAM_BASE + 0x00640000u) // up to 8 MB unpacked pattern array

static inline uint16_t a2m_le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline uint32_t a2m_le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// ============================================================================
// 1. SixPack depacker (A2M v1 / v5) - Philip G. Gage / AdPlug Sixdepak
// ============================================================================
#define SP_COPYRANGES    6
#define SP_MINCOPY       3
#define SP_MAXCOPY       255
#define SP_CODESPERRANGE (SP_MAXCOPY - SP_MINCOPY + 1)
#define SP_ROOT          1
#define SP_TERMINATE     256
#define SP_FIRSTCODE     257
#define SP_MAXCHAR       (SP_FIRSTCODE + SP_COPYRANGES * SP_CODESPERRANGE - 1)
#define SP_SUCCMAX       (SP_MAXCHAR + 1)
#define SP_TWICEMAX      (2 * SP_MAXCHAR + 1)
#define SP_MAXFREQ       2000

typedef struct {
  uint16_t leftc[SP_MAXCHAR + 1];
  uint16_t rghtc[SP_MAXCHAR + 1];
  uint16_t dad[SP_TWICEMAX + 1];
  uint16_t freq[SP_TWICEMAX + 1];
} sp_work_t;

typedef struct {
  sp_work_t *w;
  const uint8_t *src;
  uint32_t src_words, ibufcount;
  uint16_t ibitcount, ibitbuffer;
} sp_ctx_t;

static void sp_updatefreq(sp_work_t *w, uint16_t a, uint16_t b) {
  for (;;) {
    w->freq[w->dad[a]] = (uint16_t)(w->freq[a] + w->freq[b]);
    a = w->dad[a];
    if (a == SP_ROOT) break;
    if (w->leftc[w->dad[a]] == a) b = w->rghtc[w->dad[a]];
    else b = w->leftc[w->dad[a]];
  }
  if (w->freq[SP_ROOT] == SP_MAXFREQ) {
    for (uint16_t i = 1; i <= SP_TWICEMAX; i++) w->freq[i] >>= 1;
  }
}

static void sp_updatemodel(sp_work_t *w, uint16_t code) {
  uint16_t a = (uint16_t)(code + SP_SUCCMAX), b, c, code1, code2;
  w->freq[a]++;
  if (w->dad[a] != SP_ROOT) {
    code1 = w->dad[a];
    if (w->leftc[code1] == a) sp_updatefreq(w, a, w->rghtc[code1]);
    else sp_updatefreq(w, a, w->leftc[code1]);
    do {
      code2 = w->dad[code1];
      b = (w->leftc[code2] == code1) ? w->rghtc[code2] : w->leftc[code2];
      if (w->freq[a] > w->freq[b]) {
        if (w->leftc[code2] == code1) w->rghtc[code2] = a;
        else w->leftc[code2] = a;
        if (w->leftc[code1] == a) { w->leftc[code1] = b; c = w->rghtc[code1]; }
        else { w->rghtc[code1] = b; c = w->leftc[code1]; }
        w->dad[b] = code1;
        w->dad[a] = code2;
        sp_updatefreq(w, b, c);
        a = b;
      }
      a = w->dad[a];
      code1 = w->dad[a];
    } while (code1 != SP_ROOT);
  }
}

static uint16_t sp_inputcode(sp_ctx_t *ctx, uint16_t bits) {
  uint16_t code = 0;
  for (uint16_t i = 0; i < bits; i++) {
    if (!ctx->ibitcount) {
      if (ctx->ibufcount >= ctx->src_words) return 0;
      ctx->ibitbuffer = a2m_le16(ctx->src + ctx->ibufcount * 2u);
      ctx->ibufcount++;
      ctx->ibitcount = 15;
    } else ctx->ibitcount--;
    if (ctx->ibitbuffer & 0x8000u) code |= (uint16_t)(1u << i);
    ctx->ibitbuffer <<= 1;
  }
  return code;
}

static uint16_t sp_uncompress(sp_ctx_t *ctx) {
  sp_work_t *w = ctx->w;
  uint16_t a = 1;
  do {
    if (!ctx->ibitcount) {
      if (ctx->ibufcount >= ctx->src_words) return SP_TERMINATE;
      ctx->ibitbuffer = a2m_le16(ctx->src + ctx->ibufcount * 2u);
      ctx->ibufcount++;
      ctx->ibitcount = 15;
    } else ctx->ibitcount--;
    a = (ctx->ibitbuffer & 0x8000u) ? w->rghtc[a] : w->leftc[a];
    ctx->ibitbuffer <<= 1;
  } while (a <= SP_MAXCHAR);
  a -= SP_SUCCMAX;
  sp_updatemodel(w, a);
  return a;
}

static uint32_t sixpack_depack(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_cap) {
  if (src_len < 2u || dst_cap == 0) return 0;
  static const uint16_t copymin[SP_COPYRANGES] = { 0, 16, 80, 336, 1360, 5456 };
  sp_work_t *w = (sp_work_t *)A2M_SDRAM_WORK;
  for (uint16_t i = 2; i <= SP_TWICEMAX; i++) { w->dad[i] = i >> 1; w->freq[i] = 1; }
  for (uint16_t i = 1; i <= SP_MAXCHAR; i++) { w->leftc[i] = (uint16_t)(i << 1); w->rghtc[i] = (uint16_t)((i << 1) + 1); }

  sp_ctx_t ctx = { w, src, src_len >> 1, 0, 0, 0 };
  uint32_t out = 0;
  for (;;) {
    uint16_t c = sp_uncompress(&ctx);
    if (c == SP_TERMINATE) return out;
    if (c < 256u) {
      if (out >= dst_cap) return out;
      dst[out++] = (uint8_t)c;
    } else {
      uint16_t t = (uint16_t)(c - SP_FIRSTCODE);
      uint16_t idx = (uint16_t)(t / SP_CODESPERRANGE);
      if (idx >= SP_COPYRANGES) return out;
      uint16_t len = (uint16_t)(t + SP_MINCOPY - idx * SP_CODESPERRANGE);
      uint16_t dist = (uint16_t)(sp_inputcode(&ctx, (uint16_t)(2u * idx + 4u)) + copymin[idx] + len);
      for (uint16_t i = 0; i < len; i++) {
        if (out >= dst_cap) return out;
        dst[out] = (dist > out) ? 0u : dst[out - dist];
        out++;
      }
    }
  }
}

// ============================================================================
// 2. LZW depacker (A2M v2 / v6)
// ============================================================================
static uint32_t lzw_depack(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_cap) {
  static const uint16_t bmask[6] = { 0x1FF, 0x3FF, 0x7FF, 0xFFF, 0x1FFF, 0x3FFF };
  uint8_t *stack = (uint8_t *)A2M_SDRAM_WORK;
  uint8_t *work  = (uint8_t *)(A2M_SDRAM_WORK + 65664u);
  memset(work, 0, 65636u);

  uint16_t bitshift = 9, le6a = 0, le6c = 0, le6e = 0, le70 = 0x102, le74 = 0x200;
  uint8_t le76 = 0, le77 = 0;
  uint32_t prevbit = 0, out = 0;
  int sp = 65535, slen = 0;

  for (;;) {
    uint32_t idx = prevbit >> 3;
    if (idx >= src_len) break;
    uint32_t bs = src[idx];
    if (idx + 1u < src_len) bs |= (uint32_t)src[idx + 1u] << 8;
    if (idx + 2u < src_len) bs |= (uint32_t)src[idx + 2u] << 16;
    bs >>= (prevbit & 7u);
    prevbit += bitshift;
    int code = (int)(bs & bmask[bitshift - 9u]);
    if (code == 0x101) break;
    if (code == 0x100) {
      bitshift = 9; le74 = 0x200; le70 = 0x102;
      idx = prevbit >> 3;
      if (idx >= src_len) break;
      bs = src[idx];
      if (idx + 1u < src_len) bs |= (uint32_t)src[idx + 1u] << 8;
      if (idx + 2u < src_len) bs |= (uint32_t)src[idx + 2u] << 16;
      bs >>= (prevbit & 7u);
      prevbit += bitshift;
      code = (int)(bs & bmask[bitshift - 9u]);
      if (code == 0x101) break;
      le6a = le6c = (uint16_t)code; le76 = le77 = (uint8_t)code;
      if (out >= dst_cap) break;
      dst[out++] = (uint8_t)code;
      continue;
    }
    le6a = le6e = (uint16_t)code;
    if (code >= (int)le70) {
      le6a = le6c;
      if (sp <= 0) break;
      stack[--sp] = le76;
      slen++;
    }
    while (le6a > 0xFFu) {
      if (le6a >= le70 || sp <= 0) goto lzw_done;
      stack[--sp] = work[le6a * 3u + 2u];
      slen++;
      le6a = (uint16_t)(work[le6a * 3u] | ((uint16_t)work[le6a * 3u + 1u] << 8));
    }
    le76 = le77 = (uint8_t)le6a;
    if (sp <= 0) break;
    stack[--sp] = (uint8_t)le6a;
    slen++;
    while (slen-- > 0) {
      if (out >= dst_cap) goto lzw_done;
      dst[out++] = stack[sp++];
    }
    slen = 0;
    if (le70 > 21877u) break;
    work[le70 * 3u + 0u] = (uint8_t)(le6c & 0xFFu);
    work[le70 * 3u + 1u] = (uint8_t)(le6c >> 8);
    work[le70 * 3u + 2u] = le77;
    le70++;
    le6c = le6e;
    if (le70 >= le74 && bitshift < 14u) { bitshift++; le74 <<= 1; }
  }
lzw_done:
  return out;
}

// ============================================================================
// 3. LZSS depacker (A2M v3 / v7)
// ============================================================================
static uint32_t lzss_depack(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_cap) {
  uint8_t *win = (uint8_t *)A2M_SDRAM_WORK;
  memset(win, 0, 4096u);
  uint32_t in = 0, out = 0, edi = 4096u - 18u;
  uint16_t dx = 0;
  for (;;) {
    dx >>= 1;
    if (!(dx >> 8)) {
      if (in >= src_len) break;
      dx = (uint16_t)(0xFF00u | src[in++]);
    }
    if (dx & 1u) {
      if (in >= src_len || out >= dst_cap) break;
      uint8_t c = src[in++];
      win[edi] = c; edi = (edi + 1u) & 4095u;
      dst[out++] = c;
    } else {
      if (in + 2u > src_len) break;
      uint8_t lo = src[in++], hi = src[in++];
      uint32_t ebx = (((uint32_t)hi << 4) & 0xFF00u) | lo;
      int len = (hi & 0x0Fu) + 3;
      while (len-- > 0) {
        if (out >= dst_cap) return out;
        uint8_t c = win[ebx & 4095u];
        win[edi] = c;
        dst[out++] = c;
        ebx = (ebx + 1u) & 4095u;
        edi = (edi + 1u) & 4095u;
      }
    }
  }
  return out;
}

// ============================================================================
// 4. aPlib v0.26b depacker (A2M v9..v11)
// ============================================================================
typedef struct {
  const uint8_t *src;
  uint32_t src_rem;
  uint32_t tag, bitcount;
} ap_ctx_t;

static uint32_t ap_getbit(ap_ctx_t *u) {
  if (!u->bitcount--) {
    u->tag = u->src_rem ? (u->src_rem--, *u->src++) : 0u;
    u->bitcount = 7u;
  }
  uint32_t b = (u->tag >> 7) & 1u;
  u->tag <<= 1;
  return b;
}

static uint32_t ap_getgamma(ap_ctx_t *u) {
  uint32_t r = 1u;
  do { r = (r << 1) + ap_getbit(u); } while (ap_getbit(u));
  return r;
}

static uint32_t aplib_depack(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_cap) {
  if (!src_len || !dst_cap) return 0;
  ap_ctx_t u = { src + 1, src_len - 1u, 0, 0 };
  uint32_t out = 0, R0 = 0xFFFFFFFFu;
  dst[out++] = src[0];
  int done = 0;
  while (!done) {
    if (ap_getbit(&u)) {
      if (ap_getbit(&u)) {
        if (ap_getbit(&u)) {
          uint32_t offs = 0;
          for (int i = 0; i < 4; i++) offs = (offs << 1) + ap_getbit(&u);
          if (out >= dst_cap) return out;
          if (offs) {
            if (offs > out) return out;
            dst[out] = dst[out - offs]; out++;
          } else {
            dst[out++] = 0u;
          }
        } else {
          if (!u.src_rem) return out;
          uint32_t offs = *u.src++; u.src_rem--;
          uint32_t len = 2u + (offs & 1u);
          offs >>= 1;
          if (offs) {
            while (len--) {
              if (out >= dst_cap || offs > out) return out;
              dst[out] = dst[out - offs]; out++;
            }
          } else done = 1;
          R0 = offs;
        }
      } else {
        uint32_t offs = ap_getgamma(&u);
        if (offs == 2u) {
          offs = R0;
          uint32_t len = ap_getgamma(&u);
          while (len--) {
            if (out >= dst_cap || offs > out) return out;
            dst[out] = dst[out - offs]; out++;
          }
        } else {
          offs = (offs - 3u) << 8;
          if (!u.src_rem) return out;
          offs += *u.src++; u.src_rem--;
          uint32_t len = ap_getgamma(&u);
          if (offs >= 32000u) len++;
          if (offs >= 1280u) len++;
          if (offs < 128u) len += 2u;
          while (len--) {
            if (out >= dst_cap || offs > out) return out;
            dst[out] = dst[out - offs]; out++;
          }
          R0 = offs;
        }
      }
    } else {
      if (!u.src_rem || out >= dst_cap) return out;
      dst[out++] = *u.src++; u.src_rem--;
    }
  }
  return out;
}

// ============================================================================
// 5. LZH depacker (A2M v12..v14) - tweaked AT2 params (DICBIT=14, CBIT=16, PBIT=14, TBIT=15)
// ============================================================================
#define LZH_DICBIT  14
#define LZH_DICSIZE (1u << LZH_DICBIT)
#define LZH_NC      (255 + 256 + 2 - 2)
#define LZH_NP      (LZH_DICBIT + 1)
#define LZH_NT      (16 + 3)
#define LZH_NPT     (1u << 15)

typedef struct {
  uint16_t left[2 * LZH_NC - 1];
  uint16_t right[2 * LZH_NC - 1];
  uint8_t  c_len[LZH_NC];
  uint8_t  pt_len[LZH_NPT];
  uint16_t pt_table[256];
  uint16_t c_table[4096];
  uint8_t  win[LZH_DICSIZE];
} lzh_work_t;

typedef struct {
  lzh_work_t *w;
  const uint8_t *src;
  uint32_t src_len, src_idx;
  uint16_t bitbuf;
  uint32_t subbitbuf, blocksize;
  int bitcount;
} lzh_ctx_t;

static void lzh_fillbuf(lzh_ctx_t *c, int n) {
  c->bitbuf = (uint16_t)(c->bitbuf << n);
  while (n > c->bitcount) {
    c->bitbuf |= (uint16_t)(c->subbitbuf << (n -= c->bitcount));
    c->subbitbuf = (c->src_idx < c->src_len) ? c->src[c->src_idx++] : 0u;
    c->bitcount = 8;
  }
  c->bitbuf |= (uint16_t)(c->subbitbuf >> (c->bitcount -= n));
}

static uint32_t lzh_getbits(lzh_ctx_t *c, int n) {
  uint32_t x = c->bitbuf >> (16 - n);
  lzh_fillbuf(c, n);
  return x;
}

static void lzh_make_table(lzh_work_t *w, int nchar, uint8_t *bitlen, int tbits, uint16_t *table) {
  uint16_t count[17], weight[17], start[18];
  for (int i = 1; i <= 16; i++) count[i] = 0;
  for (int i = 0; i < nchar; i++) if (bitlen[i] <= 16) count[bitlen[i]]++;
  start[1] = 0;
  for (int i = 1; i <= 16; i++) start[i + 1] = (uint16_t)(start[i] + (count[i] << (16 - i)));
  if (start[17] != 0) return;
  int jbits = 16 - tbits;
  int i;
  for (i = 1; i <= tbits; i++) { start[i] >>= jbits; weight[i] = (uint16_t)(1u << (tbits - i)); }
  for (; i <= 16; i++) weight[i] = (uint16_t)(1u << (16 - i));
  uint32_t s = start[tbits + 1] >> jbits;
  if (s != 0) {
    uint32_t k = 1u << tbits;
    while (s < k) table[s++] = 0;
  }
  uint32_t avail = (uint32_t)nchar, mask = 1u << (15 - tbits);
  for (uint32_t ch = 0; ch < (uint32_t)nchar; ch++) {
    uint32_t len = bitlen[ch];
    if (!len || len > 16u) continue;
    uint32_t nextc = start[len] + weight[len];
    if (len <= (uint32_t)tbits) {
      if (nextc > (1u << tbits)) return;
      for (uint32_t t = start[len]; t < nextc; t++) table[t] = (uint16_t)ch;
    } else {
      uint32_t k = start[len];
      uint16_t *p = &table[k >> jbits];
      uint32_t d = len - (uint32_t)tbits;
      while (d--) {
        if (*p == 0) {
          if (avail >= 2u * LZH_NC - 1u) return;
          w->right[avail] = w->left[avail] = 0;
          *p = (uint16_t)avail++;
        }
        p = (k & mask) ? &w->right[*p] : &w->left[*p];
        k <<= 1;
      }
      *p = (uint16_t)ch;
    }
    start[len] = (uint16_t)nextc;
  }
}

static void lzh_read_pt(lzh_ctx_t *c, int nn, int nbit, int ispec) {
  lzh_work_t *w = c->w;
  int n = (int)lzh_getbits(c, nbit);
  if (n == 0) {
    uint16_t v = (uint16_t)lzh_getbits(c, nbit);
    for (int i = 0; i < nn; i++) w->pt_len[i] = 0;
    for (int i = 0; i < 256; i++) w->pt_table[i] = v;
  } else {
    int i = 0;
    while (i < n && i < (int)LZH_NPT) {
      int v = c->bitbuf >> 13;
      if (v == 7) {
        uint32_t m = 1u << 12;
        while ((m & c->bitbuf) && v < 16) { m >>= 1; v++; }
      }
      lzh_fillbuf(c, (v < 7) ? 3 : v - 3);
      w->pt_len[i++] = (uint8_t)v;
      if (i == ispec) {
        int r = (int)lzh_getbits(c, 2);
        while (r-- > 0 && i < (int)LZH_NPT) w->pt_len[i++] = 0;
      }
    }
    while (i < nn) w->pt_len[i++] = 0;
    lzh_make_table(w, nn, w->pt_len, 8, w->pt_table);
  }
}

static void lzh_read_c(lzh_ctx_t *c) {
  lzh_work_t *w = c->w;
  int n = (int)lzh_getbits(c, 16);
  if (n == 0) {
    uint16_t v = (uint16_t)lzh_getbits(c, 16);
    for (int i = 0; i < LZH_NC; i++) w->c_len[i] = 0;
    for (int i = 0; i < 4096; i++) w->c_table[i] = v;
  } else {
    int i = 0;
    while (i < n && i < LZH_NC) {
      uint32_t v = w->pt_table[c->bitbuf >> 8];
      if (v >= LZH_NT) {
        uint32_t m = 1u << 7;
        do { v = (c->bitbuf & m) ? w->right[v] : w->left[v]; m >>= 1; } while (v >= LZH_NT && m);
      }
      lzh_fillbuf(c, w->pt_len[v]);
      if (v <= 2u) {
        uint32_t r = (v == 0u) ? 1u : (v == 1u ? lzh_getbits(c, 4) + 3u : lzh_getbits(c, 16) + 20u);
        while (r-- && i < LZH_NC) w->c_len[i++] = 0;
      } else {
        w->c_len[i++] = (uint8_t)(v - 2u);
      }
    }
    while (i < LZH_NC) w->c_len[i++] = 0;
    lzh_make_table(w, LZH_NC, w->c_len, 12, w->c_table);
  }
}

static uint32_t lzh_decode_c(lzh_ctx_t *c) {
  lzh_work_t *w = c->w;
  if (c->blocksize == 0) {
    c->blocksize = lzh_getbits(c, 16);
    if (c->blocksize == 0) return LZH_NC;
    lzh_read_pt(c, LZH_NT, 15, 3);
    lzh_read_c(c);
    lzh_read_pt(c, LZH_NP, 14, -1);
  }
  c->blocksize--;
  uint32_t j = w->c_table[c->bitbuf >> 4];
  if (j >= LZH_NC) {
    uint32_t m = 1u << 3;
    do { j = (c->bitbuf & m) ? w->right[j] : w->left[j]; m >>= 1; } while (j >= LZH_NC && m);
  }
  lzh_fillbuf(c, w->c_len[j]);
  return j;
}

static uint32_t lzh_decode_p(lzh_ctx_t *c) {
  lzh_work_t *w = c->w;
  uint32_t j = w->pt_table[c->bitbuf >> 8];
  if (j >= LZH_NP) {
    uint32_t m = 1u << 7;
    do { j = (c->bitbuf & m) ? w->right[j] : w->left[j]; m >>= 1; } while (j >= LZH_NP && m);
  }
  lzh_fillbuf(c, w->pt_len[j]);
  if (j != 0) j = (1u << (j - 1u)) + lzh_getbits(c, (int)(j - 1u));
  return j;
}

static uint32_t lzh_depack(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_cap) {
  if (src_len < 5u || !dst_cap) return 0;
  lzh_work_t *w = (lzh_work_t *)A2M_SDRAM_WORK;
  memset(w->win, 0, LZH_DICSIZE);
  uint32_t sz_unp = a2m_le32(src + 1);
  lzh_ctx_t c = { w, src, src_len, 5u, 0, 0, 0, 0 };
  lzh_fillbuf(&c, 16);

  uint32_t out = 0, rem = sz_unp, wi = 0;
  int j = 0;
  while (rem > 0 && out < dst_cap) {
    uint32_t cnt = (rem > LZH_DICSIZE) ? LZH_DICSIZE : rem;
    uint32_t r = 0;
    while (--j >= 0) {
      w->win[r] = w->win[wi];
      wi = (wi + 1u) & (LZH_DICSIZE - 1u);
      if (++r == cnt) break;
    }
    while (r < cnt) {
      uint32_t ch = lzh_decode_c(&c);
      if (ch == LZH_NC) break;
      if (ch <= 255u) {
        w->win[r++] = (uint8_t)ch;
      } else {
        j = (int)(ch - (256u - 2u));
        wi = (r - lzh_decode_p(&c) - 1u) & (LZH_DICSIZE - 1u);
        while (--j >= 0) {
          w->win[r] = w->win[wi];
          wi = (wi + 1u) & (LZH_DICSIZE - 1u);
          if (++r == cnt) break;
        }
      }
    }
    uint32_t cp = (r <= dst_cap - out) ? r : (dst_cap - out);
    memcpy(dst + out, w->win, cp);
    out += cp;
    if (r == 0) break;
    rem = (rem > cnt) ? (rem - cnt) : 0u;
  }
  return out;
}

static uint32_t a2m_depack(uint8_t ver, const uint8_t *src, uint32_t slen, uint8_t *dst, uint32_t dcap) {
  switch (ver) {
    case 1: case 5: return sixpack_depack(src, slen, dst, dcap);
    case 2: case 6: return lzw_depack(src, slen, dst, dcap);
    case 3: case 7: return lzss_depack(src, slen, dst, dcap);
    case 4: case 8: { uint32_t n = slen < dcap ? slen : dcap; memcpy(dst, src, n); return n; }
    case 9: case 10: case 11: return aplib_depack(src, slen, dst, dcap);
    case 12: case 13: case 14: return lzh_depack(src, slen, dst, dcap);
    default: return 0;
  }
}

// ============================================================================
// 6. AdLib Tracker II Replayer (OPL2 9ch / OPL3 18ch + 4-op + Perc + Macros)
// ============================================================================
#define A2M_MAX_CH   20
#define A2M_MAX_INS  255
#define A2M_KEYOFF   0x80u
#define A2M_FSTART   0x156
#define A2M_FEND     0x2AE
#define A2M_FRANGE   (A2M_FEND - A2M_FSTART)

typedef struct {
  uint8_t note;
  uint8_t ins;
  uint8_t fx0, val0;
  uint8_t fx1, val1;
} a2m_ev_t;

typedef struct {
  uint8_t  d[11];      // 20m,20c,40m,40c,60m,60c,80m,80c,E0m,E0c,C0(fb+conn)
  uint8_t  pan;        // 0=both(0x30), 1=L(0x10), 2=R(0x20)
  int8_t   ftune;
  uint8_t  perc_voice;
  uint32_t dis_cols;   // v11+ disabled fmreg columns bitmask
} a2m_ins_t;

typedef struct {
  uint8_t  ins;        // 1..255
  uint8_t  note;       // 1..97
  uint16_t freq;       // bit13 = keyon, bits12:10 = oct, bits9:0 = fnum
  uint16_t porta_tgt;
  uint8_t  porta_spd;
  uint8_t  vol_m, vol_c; // attenuation 0..63 (0=loudest)
  uint8_t  ksl_m, ksl_c;
  uint8_t  pan;        // 0,1,2
  uint8_t  d[11];      // live FM shadow
  int8_t   ftune_add;
  uint8_t  vib_pos, vib_spd, vib_dep;
  uint8_t  trem_pos, trem_spd, trem_dep;
  uint8_t  arp_step;
  uint8_t  fx[2], val[2];
  uint8_t  last_fx[2], last_val[2];
  uint8_t  retrig_cnt;
  uint8_t  cut_tick, del_tick;
  a2m_ev_t del_ev;
  // v9..14 macro playback state
  uint8_t  m_fm_ins, m_fm_pos, m_fm_dur;
  uint8_t  m_arp_tbl, m_arp_pos, m_arp_cnt, m_arp_note;
  uint8_t  m_vib_tbl, m_vib_pos, m_vib_cnt, m_vib_del, m_vib_paused;
  uint16_t m_vib_freq;
  uint16_t m_zero_fq;
} a2m_ch_t;

static const uint16_t a2m_fnum[12] = {
  0x157, 0x16B, 0x181, 0x198, 0x1B0, 0x1CA, 0x1E5, 0x202, 0x220, 0x241, 0x263, 0x287
};
static const uint8_t a2m_pan_bits[3] = { 0x30u, 0x10u, 0x20u };
static const uint8_t a2m_vibtrem[32] = {
  0,24,49,74,97,120,141,161,180,197,212,224,235,244,250,253,
  255,253,250,244,235,224,212,197,180,161,141,120,97,74,49,24
};

// Exact AT2 OPL3 channel/operator routing (melodic vs percussion mode)
static const uint16_t a2m_reg_n[2][20] = {
  { 0x003,0x000,0x004,0x001,0x005,0x002,0x006,0x007,0x008,
    0x103,0x100,0x104,0x101,0x105,0x102,0x106,0x107,0x108, 0xFFFF,0xFFFF },
  { 0x003,0x000,0x004,0x001,0x005,0x002,0x106,0x107,0x108,
    0x103,0x100,0x104,0x101,0x105,0x102,0x006,0x007,0x008, 0x008,0x007 }
};
static const uint16_t a2m_reg_m[2][20] = {
  { 0x008,0x000,0x009,0x001,0x00A,0x002,0x010,0x011,0x012,
    0x108,0x100,0x109,0x101,0x10A,0x102,0x110,0x111,0x112, 0xFFFF,0xFFFF },
  { 0x008,0x000,0x009,0x001,0x00A,0x002,0x110,0x111,0x112,
    0x108,0x100,0x109,0x101,0x10A,0x102,0x010,0x014,0x012, 0x015,0x011 }
};
static const uint16_t a2m_reg_c[2][20] = {
  { 0x00B,0x003,0x00C,0x004,0x00D,0x005,0x013,0x014,0x015,
    0x10B,0x103,0x10C,0x104,0x10D,0x105,0x113,0x114,0x115, 0xFFFF,0xFFFF },
  { 0x00B,0x003,0x00C,0x004,0x00D,0x005,0x113,0x114,0x115,
    0x10B,0x103,0x10C,0x104,0x10D,0x105,0x013,0xFFFF,0xFFFF, 0xFFFF,0xFFFF }
};

static struct {
  uint8_t   ver;
  uint8_t   npats;
  uint8_t   nch;         // 9, 18, or 20
  uint16_t  patt_len;    // 64..256
  uint8_t   order[128];
  uint8_t   song_len;
  uint8_t   speed;
  uint8_t   tempo;
  uint16_t  macro_spd;
  uint8_t   common_flag;
  uint8_t   flag_4op;
  uint8_t   perc_mode;
  uint8_t   vol_scale;
  uint8_t   global_vol;  // 0..63
  uint8_t   reg_bd;
  uint8_t   has_macros;
  uint8_t  *fmreg_base;  // points into A2M_SDRAM_SONG (v9..14)
  uint8_t  *arpvib_base; // points into A2M_SDRAM_SONG (v9..14)
  uint8_t  *iname_base;  // points into A2M_SDRAM_SONG
  uint8_t   iname_stride;// 33 (v1-8) or 43 (v9-14)
  a2m_ev_t *pats;        // [npats][nch][patt_len] in SDRAM
  a2m_ins_t ins[A2M_MAX_INS];
  a2m_ch_t  ch[A2M_MAX_CH];
  int       ord, pat, row;
  int       tick_cnt, macro_cnt, pat_delay_rows, pat_delay_frames;
  int       ended;
} M2;

static inline int a2m_is_4op(int ch) {
  static const uint8_t m[15] = { 1,1, 2,2, 4,4, 0,0,0, 8,8, 16,16, 32,32 };
  return (ch >= 0 && ch < 15) ? ((M2.flag_4op & m[ch]) != 0) : 0;
}
static inline int a2m_is_4op_hi(int ch) {
  return (ch == 0 || ch == 2 || ch == 4 || ch == 9 || ch == 11 || ch == 13);
}

static uint16_t a2m_nfreq(int note) {
  if (note < 0) note = 0;
  if (note >= 96) return (uint16_t)((7u << 10) | A2M_FEND);
  return (uint16_t)(((uint32_t)(note / 12) << 10) | a2m_fnum[note % 12]);
}

static uint16_t a2m_fshift_up(uint16_t f, uint16_t sh) {
  int oc = (f >> 10) & 7;
  int fr = (f & 0x3FF) + (int)sh;
  while (fr >= A2M_FEND) {
    if (oc == 7) { fr = A2M_FEND; break; }
    oc++; fr -= A2M_FRANGE;
  }
  return (uint16_t)((oc << 10) | (fr & 0x3FF));
}

static uint16_t a2m_fshift_dn(uint16_t f, uint16_t sh) {
  int oc = (f >> 10) & 7;
  int fr = (f & 0x3FF) - (int)sh;
  while (fr <= A2M_FSTART) {
    if (oc == 0) { fr = A2M_FSTART; break; }
    oc--; fr += A2M_FRANGE;
  }
  return (uint16_t)((oc << 10) | (fr & 0x3FF));
}

static uint8_t a2m_scale_vol(uint8_t a, uint8_t b) {
  int v = 63 - ((63 - (int)a) * (63 - (int)b) + 31) / 63;
  if (v < 0) v = 0; else if (v > 63) v = 63;
  return (uint8_t)v;
}

static void a2m_set_vol(int ch, int mod_v, int car_v) {
  a2m_ch_t *c = &M2.ch[ch];
  uint16_t rm = a2m_reg_m[M2.perc_mode][ch];
  uint16_t rc = a2m_reg_c[M2.perc_mode][ch];
  int conn = c->d[10] & 1;
  uint8_t ivm = (c->ins > 0 && c->ins <= A2M_MAX_INS) ? (M2.ins[c->ins - 1].d[2] & 63u) : 0u;
  uint8_t ivc = (c->ins > 0 && c->ins <= A2M_MAX_INS) ? (M2.ins[c->ins - 1].d[3] & 63u) : 0u;

  if (mod_v >= 0 && rm != 0xFFFFu) {
    if (mod_v > 63) mod_v = 63;
    c->vol_m = (uint8_t)mod_v;
    uint8_t out_m = c->vol_m;
    if (conn || (M2.perc_mode && ch >= 16)) {
      if (M2.vol_scale) out_m = a2m_scale_vol(ivm, out_m);
      out_m = a2m_scale_vol(out_m, (uint8_t)(63u - M2.global_vol));
    }
    adlib_opl_w((uint16_t)(0x40u + rm), (uint8_t)((c->ksl_m << 6) | out_m));
  }
  if (car_v >= 0 && rc != 0xFFFFu) {
    if (car_v > 63) car_v = 63;
    c->vol_c = (uint8_t)car_v;
    uint8_t out_c = c->vol_c;
    if (M2.vol_scale) out_c = a2m_scale_vol(ivc, out_c);
    out_c = a2m_scale_vol(out_c, (uint8_t)(63u - M2.global_vol));
    adlib_opl_w((uint16_t)(0x40u + rc), (uint8_t)((c->ksl_c << 6) | out_c));
  }
}

static void a2m_write_freq(int ch, uint16_t f) {
  int oc = ch;
  if (a2m_is_4op(ch) && a2m_is_4op_hi(ch)) {
    M2.ch[ch + 1].freq = M2.ch[ch].freq;
    oc = ch + 1;
  }
  M2.ch[oc].freq = (uint16_t)((M2.ch[oc].freq & 0x2000u) | (f & 0x1FFFu));
  uint16_t rn = a2m_reg_n[M2.perc_mode][oc];
  if (rn != 0xFFFFu) {
    adlib_opl_w((uint16_t)(0xA0u + rn), (uint8_t)(M2.ch[oc].freq & 0xFFu));
    adlib_opl_w((uint16_t)(0xB0u + rn), (uint8_t)((M2.ch[oc].freq >> 8) & 0xFFu));
  }
  if (a2m_is_4op(oc) && !a2m_is_4op_hi(oc) && oc > 0) M2.ch[oc - 1].freq = M2.ch[oc].freq;
}

static void a2m_key_off(int ch) {
  if (M2.perc_mode && ch >= 15 && ch <= 19) {
    static const uint8_t pbit[5] = { 0x10u, 0x08u, 0x04u, 0x02u, 0x01u };
    M2.reg_bd &= (uint8_t)~pbit[ch - 15];
    adlib_opl_w(0xBDu, M2.reg_bd);
    M2.ch[ch].freq &= (uint16_t)~0x2000u;
    return;
  }
  int oc = (a2m_is_4op(ch) && a2m_is_4op_hi(ch)) ? (ch + 1) : ch;
  M2.ch[oc].freq &= (uint16_t)~0x2000u;
  uint16_t rn = a2m_reg_n[M2.perc_mode][oc];
  if (rn != 0xFFFFu) adlib_opl_w((uint16_t)(0xB0u + rn), (uint8_t)((M2.ch[oc].freq >> 8) & 0xFFu));
}

static void a2m_key_on(int ch) {
  if (M2.perc_mode && ch >= 15 && ch <= 19) {
    static const uint8_t pbit[5] = { 0x10u, 0x08u, 0x04u, 0x02u, 0x01u };
    M2.reg_bd &= (uint8_t)~pbit[ch - 15];
    adlib_opl_w(0xBDu, M2.reg_bd);
    M2.reg_bd |= pbit[ch - 15];
    adlib_opl_w(0xBDu, M2.reg_bd);
    M2.ch[ch].freq |= 0x2000u;
    return;
  }
  int oc = (a2m_is_4op(ch) && a2m_is_4op_hi(ch)) ? (ch + 1) : ch;
  uint16_t rn = a2m_reg_n[M2.perc_mode][oc];
  if (rn != 0xFFFFu) {
    adlib_opl_w((uint16_t)(0xB0u + rn), (uint8_t)((M2.ch[oc].freq >> 8) & 0x1Fu));
  }
  M2.ch[oc].freq |= 0x2000u;
}

static void a2m_init_macros(int ch, uint8_t note, uint8_t ins, uint16_t freq) {
  a2m_ch_t *c = &M2.ch[ch];
  c->m_fm_pos = 0; c->m_fm_dur = 0; c->m_fm_ins = ins;
  c->m_arp_cnt = 1; c->m_arp_pos = 0; c->m_arp_note = note;
  c->m_vib_cnt = 1; c->m_vib_pos = 0; c->m_vib_paused = 0; c->m_vib_freq = freq;
  c->m_zero_fq = 0;
  c->m_arp_tbl = 0; c->m_vib_tbl = 0; c->m_vib_del = 0;
  if (M2.has_macros && ins >= 1 && ins <= A2M_MAX_INS) {
    const uint8_t *fmr = M2.fmreg_base + (uint32_t)(ins - 1u) * 3831u;
    c->m_arp_tbl = fmr[4];
    c->m_vib_tbl = fmr[5];
    if (c->m_vib_tbl >= 1) {
      const uint8_t *vt = M2.arpvib_base + (uint32_t)(c->m_vib_tbl - 1u) * 521u + 260u;
      c->m_vib_del = vt[2];
    }
  }
}

static void a2m_load_ins(int ch, uint8_t ins) {
  if (ins == 0 || ins > A2M_MAX_INS) return;
  a2m_ch_t *c = &M2.ch[ch];
  const a2m_ins_t *in = &M2.ins[ins - 1];
  c->ins = ins;
  adlib_set_ch_ins(ch, ins);
  memcpy(c->d, in->d, 11);
  c->ksl_m = (in->d[2] >> 6) & 3u;
  c->ksl_c = (in->d[3] >> 6) & 3u;
  c->pan = (in->pan < 3u) ? in->pan : 0u;

  uint16_t rm = a2m_reg_m[M2.perc_mode][ch];
  uint16_t rc = a2m_reg_c[M2.perc_mode][ch];
  uint16_t rn = a2m_reg_n[M2.perc_mode][ch];
  if (rm != 0xFFFFu) {
    adlib_opl_w((uint16_t)(0x20u + rm), in->d[0]);
    adlib_opl_w((uint16_t)(0x40u + rm), (uint8_t)((in->d[2] & 0xC0u) | 63u));
    adlib_opl_w((uint16_t)(0x60u + rm), in->d[4]);
    adlib_opl_w((uint16_t)(0x80u + rm), in->d[6]);
    adlib_opl_w((uint16_t)(0xE0u + rm), in->d[8]);
  }
  if (rc != 0xFFFFu) {
    adlib_opl_w((uint16_t)(0x20u + rc), in->d[1]);
    adlib_opl_w((uint16_t)(0x40u + rc), (uint8_t)((in->d[3] & 0xC0u) | 63u));
    adlib_opl_w((uint16_t)(0x60u + rc), in->d[5]);
    adlib_opl_w((uint16_t)(0x80u + rc), in->d[7]);
    adlib_opl_w((uint16_t)(0xE0u + rc), in->d[9]);
  }
  if (rn != 0xFFFFu) {
    uint8_t panb = (M2.ver >= 5) ? a2m_pan_bits[c->pan] : 0x30u;
    adlib_opl_w((uint16_t)(0xC0u + rn), (uint8_t)((in->d[10] & 0x0Fu) | panb));
  }
  int vm = (M2.vol_scale && (in->d[10] & 1)) ? 0 : (int)(in->d[2] & 63u);
  int vc = M2.vol_scale ? 0 : (int)(in->d[3] & 63u);
  a2m_set_vol(ch, vm, vc);
}

static void a2m_play_note(int ch, uint8_t note, int restart_adsr) {
  a2m_ch_t *c = &M2.ch[ch];
  if (note == 0) return;
  if (note == 255 || note == 0xFFu || (note & A2M_KEYOFF)) {
    a2m_key_off(ch);
    return;
  }
  if (note > 97u) return;
  c->note = note;
  int8_t ft = (c->ins >= 1 && c->ins <= A2M_MAX_INS) ? M2.ins[c->ins - 1].ftune : 0;
  uint16_t f = (uint16_t)((int32_t)a2m_nfreq((int)note - 1) + (int32_t)ft + (int32_t)c->ftune_add);
  if (restart_adsr) a2m_key_on(ch);
  a2m_write_freq(ch, f);
  a2m_init_macros(ch, note, c->ins, f);
}

static void a2m_update_tempo_hz(void) {
  uint32_t t = M2.tempo ? M2.tempo : 50u;
  uint32_t ms = M2.macro_spd ? M2.macro_spd : 1u;
  if (t == 18u && ms == 1u) {
    adlib_set_tick_hz(1193180u, 65536u); // 18.2 Hz DOS PIT
  } else {
    adlib_set_tick_hz(t * ms, 1u);
  }
}

static void a2m_convert_v14_fx(a2m_ev_t *ev) {
  uint8_t f = ev->fx0, v = ev->val0;
  switch (f) {
    case 0x00: ev->fx0 = v ? 0x80u : 0u; break;
    case 0x01: ev->fx0 = 1; break;  // FSlideUp
    case 0x02: ev->fx0 = 2; break;  // FSlideDown
    case 0x03: ev->fx0 = 7; break;  // FSlideUpFine
    case 0x04: ev->fx0 = 8; break;  // FSlideDownFine
    case 0x05: ev->fx0 = 3; break;  // TonePorta
    case 0x06: ev->fx0 = 5; break;  // TPorta+VSlide
    case 0x07: ev->fx0 = 4; break;  // Vibrato
    case 0x08: ev->fx0 = 6; break;  // Vib+VSlide
    case 0x09:
      if (v & 0xF0u) { ev->fx0 = 18; ev->val0 = (uint8_t)((v >> 4) * 4u + 3u); }
      else if (v & 0x0Fu) { ev->fx0 = 9; ev->val0 = (uint8_t)((v & 0x0Fu) * 4u + 3u); }
      else ev->fx0 = 0;
      break;
    case 0x0A: ev->fx0 = 12; break; // SetInsVol
    case 0x0B: ev->fx0 = 13; break; // PatternBreak
    case 0x0C: ev->fx0 = 11; break; // PosJump
    case 0x0D: ev->fx0 = 15; break; // SetSpeed
    case 0x0E: ev->fx0 = 14; break; // SetTempo
    case 0x0F: {
      uint8_t hi = v >> 4, lo = v & 0x0Fu;
      if (hi == 0) { ev->fx0 = 35; ev->val0 = lo; }
      else if (hi == 1) { ev->fx0 = 35; ev->val0 = (uint8_t)(0x10u | lo); }
      else if (hi == 2) { ev->fx0 = 19; ev->val0 = (lo < 4u) ? (uint8_t)((lo << 4) | 0x0Fu) : (uint8_t)(0xF0u | (lo - 4u)); }
      else if (hi == 3) { ev->fx0 = 36; ev->val0 = (uint8_t)(0x40u | lo); }
      else if (hi == 4) { ev->fx0 = 36; ev->val0 = (uint8_t)(0x50u | lo); }
      else if (hi == 5) { ev->fx0 = 10; ev->val0 = (uint8_t)(lo << 4); }
      else if (hi == 6) { ev->fx0 = 10; ev->val0 = lo; }
      else if (hi == 7) { ev->fx0 = 20; ev->val0 = (uint8_t)(lo << 4); }
      else if (hi == 8) { ev->fx0 = 20; ev->val0 = lo; }
      else if (hi == 9) { ev->fx0 = 21; ev->val0 = (uint8_t)(lo + 1u); }
      else if (hi == 14) { ev->fx0 = 35; ev->val0 = (uint8_t)(0xA0u | lo); }
      else if (hi == 15 && lo == 0) { ev->fx0 = 35; ev->val0 = 0xF0u; } // RSS keyoff
      else { ev->fx0 = 0; ev->val0 = 0; }
      break;
    }
    default: ev->fx0 = 0; ev->val0 = 0; break;
  }
}

static void a2m_copy_pascal(char *dst, int cap, const uint8_t *p, int maxlen) {
  int l = p[0];
  if (l > maxlen) l = maxlen;
  int o = 0;
  for (int i = 0; i < l && o < cap - 1; i++) {
    uint8_t ch = p[1 + i];
    if (ch >= 0x20 && ch < 0x7F) dst[o++] = (char)ch;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

int a2m_init_buf(const uint8_t *buf, uint32_t len, char *title, int title_cap) {
  if (!buf || len < 26u || memcmp(buf, "_A2module_", 10) != 0) return -1;
  uint8_t ver = buf[14];
  uint8_t npats = buf[15];
  if (ver < 1 || ver > 14 || npats < 1 || npats > 128) return -1;

  memset(&M2, 0, sizeof(M2));
  M2.ver = ver;
  M2.npats = npats;
  M2.global_vol = 63;
  M2.macro_spd = 1;

  uint32_t blen[17];
  memset(blen, 0, sizeof(blen));
  uint32_t pos = 16;
  if (ver <= 8) {
    uint32_t nlen = (ver < 5) ? 5u : 9u;
    uint32_t maxb = (ver < 5 ? npats / 16u : npats / 8u) + 1u;
    if (pos + nlen * 2u > len) return -1;
    for (uint32_t i = 0; i < nlen && i <= maxb; i++) blen[i] = a2m_le16(buf + pos + i * 2u);
    pos += nlen * 2u;
  } else {
    if (pos + 17u * 4u > len) return -1;
    for (uint32_t i = 0; i < 17u; i++) blen[i] = a2m_le32(buf + pos + i * 4u);
    pos += 17u * 4u;
  }

  // Depack block 0 (songdata) into A2M_SDRAM_SONG
  uint8_t *sd = (uint8_t *)A2M_SDRAM_SONG;
  if (pos + blen[0] > len) return -1;
  uint32_t sd_need = (ver < 9) ? 11717u : 1138338u;
  memset(sd, 0, sd_need);
  uint32_t got0 = a2m_depack(ver, buf + pos, blen[0], sd, sd_need);
  pos += blen[0];
  if (got0 < (ver < 5 ? 11716u : (ver < 9 ? 11717u : 1124517u))) return -1;

  a2m_copy_pascal(title, title_cap, sd, 42);

  if (ver < 9) {
    M2.nch = (ver < 5) ? 9u : 18u;
    M2.patt_len = 64u;
    M2.iname_base = sd + 86u;
    M2.iname_stride = 33u;
    for (int i = 0; i < 250; i++) {
      const uint8_t *p = sd + 8336u + (uint32_t)i * 13u;
      memcpy(M2.ins[i].d, p, 11);
      M2.ins[i].pan = (ver >= 5) ? p[11] : 0u;
      M2.ins[i].ftune = (int8_t)p[12];
    }
    memcpy(M2.order, sd + 11586u, 128);
    M2.tempo = sd[11714];
    M2.speed = sd[11715];
    M2.common_flag = (ver >= 5) ? sd[11716] : 0u;
  } else {
    M2.iname_base = sd + 86u;
    M2.iname_stride = 43u;
    M2.fmreg_base = sd + 14621u;
    M2.arpvib_base = sd + 991526u;
    M2.has_macros = 1;
    for (int i = 0; i < 255; i++) {
      const uint8_t *p = sd + 11051u + (uint32_t)i * 14u;
      memcpy(M2.ins[i].d, p, 11);
      M2.ins[i].pan = p[11];
      M2.ins[i].ftune = (int8_t)p[12];
      M2.ins[i].perc_voice = p[13];
      if (ver >= 11 && got0 >= 1130042u + 255u * 28u) {
        const uint8_t *dc = sd + 1130042u + (uint32_t)i * 28u;
        uint32_t mask = 0;
        for (int b = 0; b < 28; b++) if (dc[b]) mask |= (1u << b);
        M2.ins[i].dis_cols = mask;
      }
    }
    memcpy(M2.order, sd + 1124381u, 128);
    M2.tempo = sd[1124509];
    M2.speed = sd[1124510];
    M2.common_flag = sd[1124511];
    M2.patt_len = a2m_le16(sd + 1124512u);
    M2.nch = sd[1124514];
    M2.macro_spd = a2m_le16(sd + 1124515u);
    if (ver >= 10) M2.flag_4op = sd[1124517];
    if (M2.patt_len < 1 || M2.patt_len > 256) M2.patt_len = 64;
    if (M2.nch < 1 || M2.nch > 20) M2.nch = 18;
    if (M2.macro_spd < 1 || M2.macro_spd > 16) M2.macro_spd = 1;
  }

  if (M2.speed == 0) M2.speed = 6;
  if (M2.tempo == 0) M2.tempo = 50;
  M2.perc_mode = (M2.common_flag >> 6) & 1u;
  M2.vol_scale = (M2.common_flag >> 7) & 1u;
  M2.reg_bd = (uint8_t)((((M2.common_flag >> 3) & 1u) << 7) |
                        (((M2.common_flag >> 4) & 1u) << 6) |
                        (M2.perc_mode << 5));

  // Compute effective song length
  M2.song_len = 128;
  for (int i = 0; i < 128; i++) {
    if (M2.order[i] >= 0x80u) { M2.song_len = (uint8_t)(i > 0 ? i : 1); break; }
  }

  // Unpack patterns into A2M_SDRAM_PATS: layout [pat][ch][row]
  M2.pats = (a2m_ev_t *)A2M_SDRAM_PATS;
  uint32_t total_evs = (uint32_t)npats * (uint32_t)M2.nch * (uint32_t)M2.patt_len;
  memset(M2.pats, 0, total_evs * sizeof(a2m_ev_t));
  uint8_t *ptmp = (uint8_t *)A2M_SDRAM_PTMP;

  if (ver <= 4) {
    for (int g = 0; g < 4; g++) {
      if (!blen[1 + g] || pos + blen[1 + g] > len) break;
      uint32_t want = 16u * 64u * 9u * 4u;
      memset(ptmp, 0, want);
      a2m_depack(ver, buf + pos, blen[1 + g], ptmp, want);
      pos += blen[1 + g];
      for (int p = 0; p < 16 && g * 16 + p < npats; p++) {
        int pi = g * 16 + p;
        for (int r = 0; r < 64; r++) {
          for (int c = 0; c < 9; c++) {
            const uint8_t *s = ptmp + ((uint32_t)p * 64u * 9u + (uint32_t)r * 9u + (uint32_t)c) * 4u;
            a2m_ev_t *d = &M2.pats[((uint32_t)pi * M2.nch + (uint32_t)c) * M2.patt_len + (uint32_t)r];
            d->note = s[0]; d->ins = s[1]; d->fx0 = s[2]; d->val0 = s[3];
            a2m_convert_v14_fx(d);
          }
        }
      }
    }
  } else if (ver <= 8) {
    for (int g = 0; g < 8; g++) {
      if (!blen[1 + g] || pos + blen[1 + g] > len) break;
      uint32_t want = 8u * 18u * 64u * 4u;
      memset(ptmp, 0, want);
      a2m_depack(ver, buf + pos, blen[1 + g], ptmp, want);
      pos += blen[1 + g];
      for (int p = 0; p < 8 && g * 8 + p < npats; p++) {
        int pi = g * 8 + p;
        for (int c = 0; c < 18; c++) {
          for (int r = 0; r < 64; r++) {
            const uint8_t *s = ptmp + ((uint32_t)p * 18u * 64u + (uint32_t)c * 64u + (uint32_t)r) * 4u;
            a2m_ev_t *d = &M2.pats[((uint32_t)pi * M2.nch + (uint32_t)c) * M2.patt_len + (uint32_t)r];
            d->note = s[0]; d->ins = s[1]; d->fx0 = s[2]; d->val0 = s[3];
            if (d->fx0 == 0 && d->val0 != 0) d->fx0 = 0x80u;
          }
        }
      }
    }
  } else {
    // v9..14: 16 groups of 8 patterns, each 20*256*6 = 30720 B -> group = 245760 B
    for (int g = 0; g < 16; g++) {
      if (!blen[1 + g] || pos + blen[1 + g] > len) break;
      uint32_t want = 8u * 20u * 256u * 6u;
      memset(ptmp, 0, want);
      a2m_depack(ver, buf + pos, blen[1 + g], ptmp, want);
      pos += blen[1 + g];
      for (int p = 0; p < 8 && g * 8 + p < npats; p++) {
        int pi = g * 8 + p;
        for (int c = 0; c < M2.nch; c++) {
          for (int r = 0; r < M2.patt_len; r++) {
            const uint8_t *s = ptmp + ((uint32_t)p * 20u * 256u + (uint32_t)c * 256u + (uint32_t)r) * 6u;
            a2m_ev_t *d = &M2.pats[((uint32_t)pi * M2.nch + (uint32_t)c) * M2.patt_len + (uint32_t)r];
            d->note = s[0]; d->ins = s[1];
            d->fx0 = s[2]; d->val0 = s[3];
            d->fx1 = s[4]; d->val1 = s[5];
            if (d->fx0 == 0 && d->val0 != 0) d->fx0 = 0x80u;
            if (d->fx1 == 0 && d->val1 != 0) d->fx1 = 0x80u;
          }
        }
      }
    }
  }

  // Initialize OPL3 chip
  adlib_opl_w(0x01u, 0x20u);
  adlib_opl_w(0x08u, 0x40u);
  if (ver >= 5) {
    adlib_opl_w(0x105u, 0x01u); // OPL3 mode
    adlib_opl_w(0x104u, M2.flag_4op);
  }
  adlib_opl_w(0xBDu, M2.reg_bd);
  for (int i = 0; i < M2.nch; i++) {
    M2.ch[i].ins = (uint8_t)(i + 1);
    M2.ch[i].vol_m = 63; M2.ch[i].vol_c = 63;
  }

  M2.ord = 0;
  M2.pat = (M2.order[0] < M2.npats) ? M2.order[0] : 0;
  M2.row = 0;
  M2.tick_cnt = 0;
  M2.macro_cnt = 0;
  M2.ended = 0;
  a2m_update_tempo_hz();
  return 0;
}

static void a2m_tick_macros(void) {
  if (!M2.has_macros) return;
  for (int ch = 0; ch < M2.nch; ch++) {
    a2m_ch_t *c = &M2.ch[ch];
    // 1) FM Register Macro table
    if (c->m_fm_ins >= 1 && c->m_fm_ins <= A2M_MAX_INS) {
      const uint8_t *rt = M2.fmreg_base + (uint32_t)(c->m_fm_ins - 1u) * 3831u;
      uint8_t rlen = rt[0], lbeg = rt[1], llen = rt[2], kpos = rt[3];
      if (rlen > 0) {
        if (c->m_fm_dur > 1) {
          c->m_fm_dur--;
        } else {
          if (c->m_fm_pos <= rlen) {
            if (lbeg && llen && c->m_fm_pos == lbeg + llen - 1) c->m_fm_pos = lbeg;
            else if (c->m_fm_pos < rlen) c->m_fm_pos++;
            else c->m_fm_pos = 255;
          }
          int kon = (c->freq & 0x2000u) != 0;
          if (kon && kpos && c->m_fm_pos >= kpos) c->m_fm_pos = 254;
          else if (!kon && kpos && (c->m_fm_pos < kpos || c->m_fm_pos == 254)) c->m_fm_pos = kpos;

          if (c->m_fm_pos >= 1 && c->m_fm_pos <= rlen) {
            const uint8_t *d = rt + 6u + (uint32_t)(c->m_fm_pos - 1u) * 15u;
            c->m_fm_dur = d[14];
            if (c->m_fm_dur) {
              uint32_t dis = M2.ins[c->m_fm_ins - 1].dis_cols;
              // d[0..10] = FM regs, d[11..12] = int16 freq_slide, d[13] = panning, d[14] = dur
              if (!(dis & 0x0FFFu)) {
                c->d[0] = d[0]; c->d[4] = d[4]; c->d[6] = d[6]; c->d[8] = d[8];
                c->ksl_m = (d[2] >> 6) & 3u;
              }
              if (!(dis & 0xFFF000u)) {
                c->d[1] = d[1]; c->d[5] = d[5]; c->d[7] = d[7]; c->d[9] = d[9];
                c->ksl_c = (d[3] >> 6) & 3u;
              }
              if (!(dis & (3u << 24))) c->d[10] = d[10];
              if (!(dis & (1u << 27)) && d[13] < 3u) c->pan = d[13];
              uint16_t rm = a2m_reg_m[M2.perc_mode][ch];
              uint16_t rc = a2m_reg_c[M2.perc_mode][ch];
              uint16_t rn = a2m_reg_n[M2.perc_mode][ch];
              if (rm != 0xFFFFu) {
                adlib_opl_w((uint16_t)(0x20u + rm), c->d[0]);
                adlib_opl_w((uint16_t)(0x60u + rm), c->d[4]);
                adlib_opl_w((uint16_t)(0x80u + rm), c->d[6]);
                adlib_opl_w((uint16_t)(0xE0u + rm), c->d[8]);
              }
              if (rc != 0xFFFFu) {
                adlib_opl_w((uint16_t)(0x20u + rc), c->d[1]);
                adlib_opl_w((uint16_t)(0x60u + rc), c->d[5]);
                adlib_opl_w((uint16_t)(0x80u + rc), c->d[7]);
                adlib_opl_w((uint16_t)(0xE0u + rc), c->d[9]);
              }
              if (rn != 0xFFFFu) {
                adlib_opl_w((uint16_t)(0xC0u + rn), (uint8_t)((c->d[10] & 0x0Fu) | a2m_pan_bits[c->pan]));
              }
              int vm = !(dis & (1u << 5)) ? (int)(63u - (d[2] & 63u)) : -1;
              int vc = !(dis & (1u << 17)) ? (int)(63u - (d[3] & 63u)) : -1;
              if (vm >= 0 || vc >= 0) a2m_set_vol(ch, vm, vc);
              int16_t fsl = (int16_t)a2m_le16(d + 11);
              if (!(dis & (1u << 26)) && fsl != 0) {
                uint16_t nf = (fsl > 0) ? a2m_fshift_up(c->freq, (uint16_t)fsl)
                                        : a2m_fshift_dn(c->freq, (uint16_t)(-fsl));
                a2m_write_freq(ch, nf);
              }
            }
          }
        }
      }
    }
    // 2) Arpeggio macro table
    if (c->m_arp_tbl >= 1) {
      const uint8_t *at = M2.arpvib_base + (uint32_t)(c->m_arp_tbl - 1u) * 521u;
      uint8_t alen = at[0], aspd = at[1], lbeg = at[2], llen = at[3], kpos = at[4];
      if (alen && aspd) {
        if (c->m_arp_cnt >= aspd) {
          c->m_arp_cnt = 1;
          if (c->m_arp_pos <= alen) {
            if (lbeg && llen && c->m_arp_pos == lbeg + llen - 1) c->m_arp_pos = lbeg;
            else if (c->m_arp_pos < alen) c->m_arp_pos++;
            else c->m_arp_pos = 255;
          }
          int kon = (c->freq & 0x2000u) != 0;
          if (kon && kpos && c->m_arp_pos >= kpos) c->m_arp_pos = 254;
          else if (!kon && kpos && (c->m_arp_pos < kpos || c->m_arp_pos == 254)) c->m_arp_pos = kpos;
          if (c->m_arp_pos >= 1 && c->m_arp_pos <= alen) {
            uint8_t av = at[5 + c->m_arp_pos - 1];
            int8_t ft = (c->ins >= 1 && c->ins <= A2M_MAX_INS) ? M2.ins[c->ins - 1].ftune : 0;
            int n = (int)c->m_arp_note;
            if (av == 0) n = c->m_arp_note;
            else if (av <= 96) n = c->m_arp_note + av;
            else if (av >= 0x80 && av <= 0xE1) n = av - 0x80;
            if (n >= 1) {
              if (n > 97) n = 97;
              a2m_write_freq(ch, (uint16_t)(a2m_nfreq(n - 1) + ft));
            }
          }
        } else c->m_arp_cnt++;
      }
    }
    // 3) Vibrato macro table
    if (c->m_vib_tbl >= 1 && !c->m_vib_paused) {
      const uint8_t *vt = M2.arpvib_base + (uint32_t)(c->m_vib_tbl - 1u) * 521u + 260u;
      uint8_t vlen = vt[0], vspd = vt[1], lbeg = vt[3], llen = vt[4], kpos = vt[5];
      if (vlen && vspd) {
        if (c->m_vib_cnt >= vspd) {
          if (c->m_vib_del) { c->m_vib_del--; }
          else {
            c->m_vib_cnt = 1;
            if (c->m_vib_pos <= vlen) {
              if (lbeg && llen && c->m_vib_pos == lbeg + llen - 1) c->m_vib_pos = lbeg;
              else if (c->m_vib_pos < vlen) c->m_vib_pos++;
              else c->m_vib_pos = 255;
            }
            int kon = (c->freq & 0x2000u) != 0;
            if (kon && kpos && c->m_vib_pos >= kpos) c->m_vib_pos = 254;
            else if (!kon && kpos && (c->m_vib_pos < kpos || c->m_vib_pos == 254)) c->m_vib_pos = kpos;
            if (c->m_vib_pos >= 1 && c->m_vib_pos <= vlen) {
              int8_t vv = (int8_t)vt[6 + c->m_vib_pos - 1];
              if (vv > 0) a2m_write_freq(ch, a2m_fshift_up(c->freq, (uint16_t)vv));
              else if (vv < 0) a2m_write_freq(ch, a2m_fshift_dn(c->freq, (uint16_t)(-vv)));
              else a2m_write_freq(ch, c->m_vib_freq);
            }
          }
        } else c->m_vib_cnt++;
      }
    }
  }
}

static void a2m_vol_slide(int ch, uint8_t val) {
  a2m_ch_t *c = &M2.ch[ch];
  int up = (val >> 4) & 0x0F, dn = val & 0x0F;
  int conn = c->d[10] & 1;
  int vc = (int)c->vol_c, vm = (int)c->vol_m;
  if (up) { vc -= up; if (vc < 0) vc = 0; if (conn) { vm -= up; if (vm < 0) vm = 0; } }
  else if (dn) { vc += dn; if (vc > 63) vc = 63; if (conn) { vm += dn; if (vm > 63) vm = 63; } }
  a2m_set_vol(ch, conn ? vm : -1, vc);
}

static void a2m_do_porta(int ch) {
  a2m_ch_t *c = &M2.ch[ch];
  if (!c->porta_tgt || !c->porta_spd) return;
  uint16_t cur = c->freq & 0x1FFFu, tgt = c->porta_tgt & 0x1FFFu;
  if (cur < tgt) {
    uint16_t nf = a2m_fshift_up(cur, c->porta_spd);
    if (nf > tgt) nf = tgt;
    a2m_write_freq(ch, nf);
  } else if (cur > tgt) {
    uint16_t nf = a2m_fshift_dn(cur, c->porta_spd);
    if (nf < tgt) nf = tgt;
    a2m_write_freq(ch, nf);
  }
}

static void a2m_do_vibrato(int ch) {
  a2m_ch_t *c = &M2.ch[ch];
  if (!c->vib_spd || !c->vib_dep) return;
  uint16_t sh = (uint16_t)(((uint32_t)c->vib_dep * a2m_vibtrem[c->vib_pos & 31u]) >> 7);
  uint16_t base = c->m_vib_freq ? c->m_vib_freq : (c->freq & 0x1FFFu);
  uint16_t nf = (c->vib_pos & 32u) ? a2m_fshift_dn(base, sh) : a2m_fshift_up(base, sh);
  a2m_write_freq(ch, nf);
  c->vib_pos = (uint8_t)((c->vib_pos + c->vib_spd) & 63u);
}

static void a2m_apply_row_event(int ch, const a2m_ev_t *ev, int *jump_ord, int *break_row) {
  a2m_ch_t *c = &M2.ch[ch];
  c->fx[0] = ev->fx0; c->val[0] = ev->val0;
  c->fx[1] = ev->fx1; c->val[1] = ev->val1;
  c->arp_step = 0;
  c->retrig_cnt = 0;

  if (ev->ins && ev->ins <= A2M_MAX_INS) a2m_load_ins(ch, ev->ins);

  int is_porta = (ev->fx0 == 3 || ev->fx0 == 5 || ev->fx0 == 16 ||
                  ev->fx1 == 3 || ev->fx1 == 5 || ev->fx1 == 16);
  if (ev->note) {
    if (ev->note == 255 || (ev->note & A2M_KEYOFF)) {
      a2m_key_off(ch);
    } else if (ev->note <= 97u) {
      if (is_porta && (c->freq & 0x1FFFu)) {
        int8_t ft = (c->ins >= 1 && c->ins <= A2M_MAX_INS) ? M2.ins[c->ins - 1].ftune : 0;
        c->porta_tgt = (uint16_t)(a2m_nfreq((int)ev->note - 1) + ft);
      } else {
        a2m_play_note(ch, ev->note, 1);
      }
    }
  }

  for (int s = 0; s < 2; s++) {
    uint8_t fx = c->fx[s], val = c->val[s];
    if (!fx) continue;
    switch (fx) {
      case 3: case 5: case 16: // TonePorta / +VolSlide / +VolSlideFine
        if (fx == 3 && val) c->porta_spd = val;
        if (fx == 16 && val) a2m_vol_slide(ch, val);
        break;
      case 4: case 6: case 17: // Vibrato
        if (fx == 4 && val) {
          if (val >> 4) c->vib_spd = val >> 4;
          if (val & 15) c->vib_dep = val & 15;
        }
        if (fx == 17 && val) a2m_vol_slide(ch, val);
        break;
      case 7: // FSlideUpFine
        if (val) a2m_write_freq(ch, a2m_fshift_up(c->freq, val));
        break;
      case 8: // FSlideDownFine
        if (val) a2m_write_freq(ch, a2m_fshift_dn(c->freq, val));
        break;
      case 9: // SetModulatorVol
        a2m_set_vol(ch, val > 63 ? 0 : (63 - (int)val), -1);
        break;
      case 11: // PositionJump
        *jump_ord = val;
        break;
      case 12: case 40: // SetInsVolume / ForceInsVolume
      {
        int v = val > 63 ? 0 : (63 - (int)val);
        int conn = c->d[10] & 1;
        a2m_set_vol(ch, conn ? v : -1, v);
        break;
      }
      case 13: // PatternBreak
        *break_row = val;
        break;
      case 14: // SetTempo (Hz)
        if (val) { M2.tempo = val; a2m_update_tempo_hz(); }
        break;
      case 15: // SetSpeed
        if (val) M2.speed = val;
        break;
      case 18: // SetCarrierVol
        a2m_set_vol(ch, -1, val > 63 ? 0 : (63 - (int)val));
        break;
      case 19: // SetWaveform
      {
        uint16_t rm = a2m_reg_m[M2.perc_mode][ch], rc = a2m_reg_c[M2.perc_mode][ch];
        if ((val >> 4) != 0x0F && rc != 0xFFFFu) { c->d[9] = (val >> 4) & 7u; adlib_opl_w((uint16_t)(0xE0u + rc), c->d[9]); }
        if ((val & 0x0F) != 0x0F && rm != 0xFFFFu) { c->d[8] = val & 7u; adlib_opl_w((uint16_t)(0xE0u + rm), c->d[8]); }
        break;
      }
      case 20: // VolSlideFine
        if (val) a2m_vol_slide(ch, val);
        break;
      case 35: // Extended Zxy
      {
        uint8_t hi = val >> 4, lo = val & 0x0Fu;
        if (hi == 0) { if (lo) M2.reg_bd |= 0x80u; else M2.reg_bd &= 0x7Fu; adlib_opl_w(0xBDu, M2.reg_bd); }
        else if (hi == 1) { if (lo) M2.reg_bd |= 0x40u; else M2.reg_bd &= 0xBFu; adlib_opl_w(0xBDu, M2.reg_bd); }
        else if (hi == 10) {
          c->d[10] = (uint8_t)((c->d[10] & 1u) | ((lo & 7u) << 1));
          uint16_t rn = a2m_reg_n[M2.perc_mode][ch];
          if (rn != 0xFFFFu) adlib_opl_w((uint16_t)(0xC0u + rn), (uint8_t)((c->d[10] & 0x0Fu) | a2m_pan_bits[c->pan]));
        } else if (hi == 11 && lo < 3u) {
          c->pan = lo;
          uint16_t rn = a2m_reg_n[M2.perc_mode][ch];
          if (rn != 0xFFFFu) adlib_opl_w((uint16_t)(0xC0u + rn), (uint8_t)((c->d[10] & 0x0Fu) | a2m_pan_bits[c->pan]));
        } else if (hi == 15 && lo == 0) {
          a2m_key_off(ch);
        }
        break;
      }
      case 36: // Extended2 &xy
      {
        uint8_t hi = val >> 4, lo = val & 0x0Fu;
        if (hi == 0) M2.pat_delay_frames = lo;
        else if (hi == 1) M2.pat_delay_rows = lo;
        else if (hi == 3) c->cut_tick = (uint8_t)(lo + 1u);
        else if (hi == 4) c->ftune_add = (int8_t)lo;
        else if (hi == 5) c->ftune_add = (int8_t)(-(int)lo);
        break;
      }
      case 37: // SetGlobalVolume
        M2.global_vol = val > 63 ? 63 : val;
        for (int k = 0; k < M2.nch; k++) a2m_set_vol(k, M2.ch[k].vol_m, M2.ch[k].vol_c);
        break;
      default: break;
    }
  }
}

static void a2m_tick_effects(void) {
  for (int ch = 0; ch < M2.nch; ch++) {
    a2m_ch_t *c = &M2.ch[ch];
    if (c->del_tick) {
      if (--c->del_tick == 0) {
        int jo = -1, br = -1;
        a2m_apply_row_event(ch, &c->del_ev, &jo, &br);
      }
    }
    if (c->cut_tick) {
      if (--c->cut_tick == 0) a2m_key_off(ch);
    }
    for (int s = 0; s < 2; s++) {
      uint8_t fx = c->fx[s], val = c->val[s];
      if (!fx) continue;
      switch (fx) {
        case 0x80: // Arpeggio
          if (val && c->note >= 1) {
            c->arp_step = (uint8_t)((c->arp_step + 1u) % 3u);
            int semi = (c->arp_step == 1) ? (val >> 4) : (c->arp_step == 2 ? (val & 0x0F) : 0);
            int8_t ft = (c->ins >= 1 && c->ins <= A2M_MAX_INS) ? M2.ins[c->ins - 1].ftune : 0;
            a2m_write_freq(ch, (uint16_t)(a2m_nfreq((int)c->note - 1 + semi) + ft));
          }
          break;
        case 1: if (val) a2m_write_freq(ch, a2m_fshift_up(c->freq, val)); break;
        case 2: if (val) a2m_write_freq(ch, a2m_fshift_dn(c->freq, val)); break;
        case 3: a2m_do_porta(ch); break;
        case 4: a2m_do_vibrato(ch); break;
        case 5: a2m_do_porta(ch); if (val) a2m_vol_slide(ch, val); break;
        case 6: a2m_do_vibrato(ch); if (val) a2m_vol_slide(ch, val); break;
        case 10: if (val) a2m_vol_slide(ch, val); break;
        case 21: // Retrig
          if (val && ++c->retrig_cnt >= val) { c->retrig_cnt = 0; a2m_play_note(ch, c->note, 1); }
          break;
        default: break;
      }
    }
  }
}

int a2m_step(void) {
  if (M2.ended) return 1;
  a2m_tick_macros();
  if (++M2.macro_cnt < (int)M2.macro_spd) return 0;
  M2.macro_cnt = 0;

  if (M2.tick_cnt > 0) {
    a2m_tick_effects();
    M2.tick_cnt--;
    return 0;
  }

  if (M2.pat_delay_rows > 0) {
    M2.pat_delay_rows--;
    M2.tick_cnt = (int)M2.speed - 1;
    return 0;
  }

  // Resolve order jump markers (>= 0x80)
  int guard = 0;
  while (M2.ord < 128 && M2.order[M2.ord] >= 0x80u && guard++ < 16) {
    int nxt = M2.order[M2.ord] & 0x7Fu;
    if (nxt <= M2.ord) { M2.ended = 1; return 1; }
    M2.ord = nxt;
  }
  if (M2.ord >= 128 || M2.order[M2.ord] >= M2.npats) { M2.ended = 1; return 1; }
  M2.pat = M2.order[M2.ord];

  int jump_ord = -1, break_row = -1;
  M2.pat_delay_frames = 0;

  for (int ch = 0; ch < M2.nch; ch++) {
    const a2m_ev_t *ev = &M2.pats[((uint32_t)M2.pat * M2.nch + (uint32_t)ch) * M2.patt_len + (uint32_t)M2.row];
    // Note Delay (&2x)
    int ndel = 0;
    if (ev->fx0 == 36 && (ev->val0 >> 4) == 2 && (ev->val0 & 0x0F)) ndel = ev->val0 & 0x0F;
    else if (ev->fx1 == 36 && (ev->val1 >> 4) == 2 && (ev->val1 & 0x0F)) ndel = ev->val1 & 0x0F;
    if (ndel) {
      M2.ch[ch].del_tick = (uint8_t)ndel;
      M2.ch[ch].del_ev = *ev;
      M2.ch[ch].del_ev.fx0 = (ev->fx0 == 36 && (ev->val0 >> 4) == 2) ? 0 : ev->fx0;
      M2.ch[ch].del_ev.fx1 = (ev->fx1 == 36 && (ev->val1 >> 4) == 2) ? 0 : ev->fx1;
    } else {
      a2m_apply_row_event(ch, ev, &jump_ord, &break_row);
    }
  }

  M2.tick_cnt = (int)M2.speed - 1 + M2.pat_delay_frames;
  if (jump_ord >= 0) {
    if (jump_ord <= M2.ord) { M2.ended = 1; return 1; }
    M2.ord = jump_ord;
    M2.row = (break_row >= 0 && break_row < M2.patt_len) ? break_row : 0;
  } else if (break_row >= 0) {
    M2.ord++;
    M2.row = (break_row < M2.patt_len) ? break_row : 0;
  } else {
    if (++M2.row >= M2.patt_len) { M2.row = 0; M2.ord++; }
  }
  return 0;
}

void a2m_get_info(int *nch, int *ord, int *slen, int *pat, int *row, int *spd, int *bpm) {
  if (nch)  *nch  = M2.nch > 18 ? 18 : M2.nch;
  if (ord)  *ord  = M2.ord;
  if (slen) *slen = M2.song_len;
  if (pat)  *pat  = M2.pat;
  if (row)  *row  = M2.row;
  if (spd)  *spd  = M2.speed;
  if (bpm)  *bpm  = (int)((uint32_t)M2.tempo * 5u / 2u);
}

int a2m_inst_name(int idx1, char *dst, int cap) {
  if (!dst || cap <= 0 || idx1 < 1 || idx1 > (M2.ver < 9 ? 250 : 255) || !M2.iname_base) return 0;
  const uint8_t *p = M2.iname_base + (uint32_t)(idx1 - 1) * M2.iname_stride;
  a2m_copy_pascal(dst, cap, p, (int)M2.iname_stride - 1);
  return (int)strlen(dst);
}

int a2m_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!M2.pats || M2.pat >= M2.npats) return 0;
  int rows = M2.patt_len < max_rows ? M2.patt_len : max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  for (int ch = 0; ch < M2.nch; ch++) {
    if (ch < ch_off || ch >= ch_off + max_ch) continue;
    const a2m_ev_t *col = &M2.pats[((uint32_t)M2.pat * M2.nch + (uint32_t)ch) * M2.patt_len];
    for (int r = 0; r < rows; r++) {
      fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
      uint8_t n = col[r].note;
      if (n == 255 || (n & A2M_KEYOFF)) o->note = 254;
      else if (n >= 1 && n <= 97) { int nn = (int)n + 12; o->note = (uint8_t)(nn > 120 ? 120 : nn); }
      if (col[r].ins) o->ins = col[r].ins;
      uint8_t fx = col[r].fx0 ? col[r].fx0 : col[r].fx1;
      uint8_t fv = col[r].fx0 ? col[r].val0 : col[r].val1;
      if (fx) {
        o->eff = (fx == 0x80u) ? '0' : (char)(fx < 10 ? ('0' + fx) : (fx < 36 ? ('A' + fx - 10) : 'Z'));
        o->par = fv;
      }
    }
  }
  return rows;
}
