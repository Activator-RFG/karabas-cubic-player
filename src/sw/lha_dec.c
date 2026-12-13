// Pure-C, zero-malloc LHA (-lh0-, -lh4-, -lh5-, -lh6-) decompressor (Haruhiko Okumura LH5 spec).
// Used for Atari ST / Amstrad CPC .ym archives and ZX Spectrum .vtx files.
#include <string.h>
#include "lha_dec.h"

#define UCHAR_MAX_V 255
#define THRESHOLD   3
#define MAXMATCH    256
#define NC          (UCHAR_MAX_V + MAXMATCH + 2 - THRESHOLD) // 510
#define CBIT        9
#define CODE_BIT    16
#define MAX_NP      17
#define NT          (CODE_BIT + 3)                           // 19
#define TBIT        5
#define NPT         19

typedef struct {
  const uint8_t *in;
  uint32_t in_pos;
  uint32_t in_len;
  uint32_t bitbuf;
  uint8_t  subbitbuf;
  int      bitcount;
  int      pbit;
  int      np;
  uint16_t left[2 * NC - 1];
  uint16_t right[2 * NC - 1];
  uint8_t  c_len[NC];
  uint8_t  pt_len[NPT];
  uint16_t c_table[4096];
  uint16_t pt_table[256];
  uint16_t blocksize;
  int      err;
} lh_ctx_t;

static lh_ctx_t L; // BSS (~14 KB), zero stack pressure

static void fillbuf(int n) {
  L.bitbuf = (L.bitbuf << n) & 0xFFFFu;
  while (n > L.bitcount) {
    n -= L.bitcount;
    L.bitbuf |= ((uint32_t)L.subbitbuf << n) & 0xFFFFu;
    if (L.in_pos < L.in_len) L.subbitbuf = L.in[L.in_pos++];
    else L.subbitbuf = 0;
    L.bitcount = 8;
  }
  L.bitcount -= n;
  L.bitbuf |= (uint32_t)L.subbitbuf >> L.bitcount;
}

static uint16_t getbits(int n) {
  uint16_t x = (uint16_t)(L.bitbuf >> (16 - n));
  fillbuf(n);
  return x;
}

static int make_table(int nchar, const uint8_t *bitlen, int tablebits, uint16_t *table) {
  uint16_t count[17], weight[17], start[18];
  memset(count, 0, sizeof(count));
  for (int i = 0; i < nchar; i++) {
    if (bitlen[i] > 16) return -1;
    count[bitlen[i]]++;
  }
  start[1] = 0;
  for (int i = 1; i <= 16; i++)
    start[i + 1] = (uint16_t)(start[i] + (count[i] << (16 - i)));
  if (start[17] != 0) return -1;

  int jutbits = 16 - tablebits;
  for (int i = 1; i <= tablebits; i++) {
    start[i] >>= jutbits;
    weight[i] = (uint16_t)(1u << (tablebits - i));
  }
  for (int i = tablebits + 1; i <= 16; i++)
    weight[i] = (uint16_t)(1u << (16 - i));

  uint16_t i_start = (uint16_t)(start[tablebits + 1] >> jutbits);
  if (i_start != 0) {
    uint16_t k = (uint16_t)(1u << tablebits);
    while (i_start < k) table[i_start++] = 0;
  }

  int avail = nchar;
  uint16_t mask = (uint16_t)(1u << (15 - tablebits));
  for (int ch = 0; ch < nchar; ch++) {
    int len = bitlen[ch];
    if (len == 0) continue;
    uint16_t nextcode = (uint16_t)(start[len] + weight[len]);
    if (len <= tablebits) {
      if (nextcode > (uint16_t)(1u << tablebits)) return -1;
      for (uint16_t i = start[len]; i < nextcode; i++) table[i] = (uint16_t)ch;
    } else {
      uint16_t k = start[len];
      uint16_t *p = &table[k >> jutbits];
      int i = len - tablebits;
      while (i != 0) {
        if (*p == 0) {
          if (avail >= 2 * NC - 1) return -1;
          L.right[avail] = L.left[avail] = 0;
          *p = (uint16_t)avail++;
        }
        if (k & mask) p = &L.right[*p];
        else          p = &L.left[*p];
        k <<= 1;
        i--;
      }
      *p = (uint16_t)ch;
    }
    start[len] = nextcode;
  }
  return 0;
}

static void read_pt_len(int nn, int nbit, int i_special) {
  int n = getbits(nbit);
  if (n == 0) {
    int c = getbits(nbit);
    for (int i = 0; i < nn; i++) L.pt_len[i] = 0;
    for (int i = 0; i < 256; i++) L.pt_table[i] = (uint16_t)c;
  } else {
    if (n > nn) { L.err = 1; return; }
    int i = 0;
    while (i < n) {
      int c = L.bitbuf >> 13;
      if (c == 7) {
        uint16_t mask = 1u << 12;
        while (mask & L.bitbuf) { mask >>= 1; c++; }
      }
      fillbuf((c < 7) ? 3 : c - 3);
      L.pt_len[i++] = (uint8_t)c;
      if (i == i_special) {
        int zeros = getbits(2);
        while (--zeros >= 0 && i < nn) L.pt_len[i++] = 0;
      }
    }
    while (i < nn) L.pt_len[i++] = 0;
    if (make_table(nn, L.pt_len, 8, L.pt_table) != 0) L.err = 1;
  }
}

static void read_c_len(void) {
  int n = getbits(CBIT);
  if (n == 0) {
    int c = getbits(CBIT);
    for (int i = 0; i < NC; i++) L.c_len[i] = 0;
    for (int i = 0; i < 4096; i++) L.c_table[i] = (uint16_t)c;
  } else {
    if (n > NC) { L.err = 1; return; }
    int i = 0;
    while (i < n) {
      uint16_t c = L.pt_table[L.bitbuf >> 8];
      if (c >= NT) {
        uint16_t mask = 1u << 7;
        do {
          if (L.bitbuf & mask) c = L.right[c];
          else                 c = L.left[c];
          mask >>= 1;
        } while (c >= NT && mask);
      }
      fillbuf(L.pt_len[c]);
      if (c <= 2) {
        int zeros;
        if (c == 0) zeros = 1;
        else if (c == 1) zeros = getbits(4) + 3;
        else zeros = getbits(CBIT) + 20;
        while (--zeros >= 0 && i < NC) L.c_len[i++] = 0;
      } else {
        L.c_len[i++] = (uint8_t)(c - 2);
      }
    }
    while (i < NC) L.c_len[i++] = 0;
    if (make_table(NC, L.c_len, 12, L.c_table) != 0) L.err = 1;
  }
}

static uint16_t decode_c(void) {
  if (L.blocksize == 0) {
    L.blocksize = getbits(16);
    if (L.blocksize == 0) { L.err = 1; return 0; }
    read_pt_len(NT, TBIT, 3);
    if (L.err) return 0;
    read_c_len();
    if (L.err) return 0;
    read_pt_len(L.np, L.pbit, -1);
    if (L.err) return 0;
  }
  L.blocksize--;
  uint16_t j = L.c_table[L.bitbuf >> 4];
  if (j < NC) {
    fillbuf(L.c_len[j]);
  } else {
    fillbuf(12);
    uint16_t mask = 1u << 15;
    do {
      if (L.bitbuf & mask) j = L.right[j];
      else                 j = L.left[j];
      mask >>= 1;
    } while (j >= NC && mask);
    if (j >= NC) { L.err = 1; return 0; }
    fillbuf(L.c_len[j] - 12);
  }
  return j;
}

static uint16_t decode_p(void) {
  uint16_t j = L.pt_table[L.bitbuf >> 8];
  if (j < (uint16_t)L.np) {
    fillbuf(L.pt_len[j]);
  } else {
    fillbuf(8);
    uint16_t mask = 1u << 15;
    do {
      if (L.bitbuf & mask) j = L.right[j];
      else                 j = L.left[j];
      mask >>= 1;
    } while (j >= (uint16_t)L.np && mask);
    if (j >= (uint16_t)L.np) { L.err = 1; return 0; }
    fillbuf(L.pt_len[j] - 8);
  }
  if (j != 0) j = (uint16_t)((1u << (j - 1)) + getbits(j - 1));
  return j;
}

uint32_t lha_decode_raw(const uint8_t *src, uint32_t src_len,
                        uint8_t *dst, uint32_t orig_size, int dicbit) {
  if (!src || !dst || orig_size == 0) return 0;
  memset(&L, 0, sizeof(L));
  L.in = src;
  L.in_len = src_len;
  L.in_pos = 0;
  L.np = dicbit + 1;
  L.pbit = (dicbit >= 15) ? 5 : 4;
  if (L.np > MAX_NP) return 0;

  fillbuf(16);

  uint32_t out = 0;
  while (out < orig_size && !L.err) {
    uint16_t c = decode_c();
    if (L.err) break;
    if (c <= 255) {
      dst[out++] = (uint8_t)c;
    } else {
      uint32_t len = (uint32_t)(c - 256 + THRESHOLD);
      uint32_t dist = (uint32_t)decode_p() + 1u;
      if (L.err) break;
      if (dist > out) {
        // Out-of-range back-reference before start of output: pad with zero
        for (uint32_t k = 0; k < len && out < orig_size; k++) dst[out++] = 0;
      } else {
        uint32_t pos = out - dist;
        for (uint32_t k = 0; k < len && out < orig_size; k++)
          dst[out++] = dst[pos++];
      }
    }
  }
  return L.err ? 0 : out;
}

static uint32_t le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint16_t le16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t lha_extract_first(const uint8_t *src, uint32_t src_len,
                           uint8_t *dst, uint32_t dst_cap) {
  if (!src || !dst || src_len < 24) return 0;
  // Verify LHA method signature "-lhX-" at offset 2
  if (src[2] != '-' || src[3] != 'l' || src[4] != 'h' || src[6] != '-') return 0;
  char method = (char)src[5];
  if (method != '0' && method != '4' && method != '5' && method != '6') return 0;

  uint32_t comp_size = le32(src + 7);
  uint32_t orig_size = le32(src + 11);
  if (orig_size == 0 || orig_size > dst_cap) return 0;

  uint8_t level = src[20];
  uint32_t data_off = 0;

  if (level == 0) {
    uint32_t hdr_size = (uint32_t)src[0] + 2u;
    data_off = hdr_size;
  } else if (level == 1) {
    uint32_t hdr_size = (uint32_t)src[0] + 2u;
    if (hdr_size > src_len) return 0;
    uint32_t pos = hdr_size;
    // Skip extended headers (length = 2-byte LE at end of previous header)
    if (hdr_size >= 2) {
      uint16_t ext_len = le16(src + hdr_size - 2);
      while (ext_len > 0 && pos + ext_len <= src_len) {
        pos += ext_len;
        if (comp_size >= ext_len) comp_size -= ext_len;
        ext_len = le16(src + pos - 2);
      }
    }
    data_off = pos;
  } else if (level == 2) {
    data_off = le16(src + 0);
  } else {
    return 0;
  }

  if (data_off >= src_len) return 0;
  uint32_t avail = src_len - data_off;
  if (comp_size > avail) comp_size = avail;

  if (method == '0') {
    if (orig_size > comp_size) orig_size = comp_size;
    memcpy(dst, src + data_off, orig_size);
    return orig_size;
  }

  int dicbit = (method == '4') ? 12 : (method == '6') ? 15 : 13;
  return lha_decode_raw(src + data_off, comp_size, dst, orig_size, dicbit);
}
