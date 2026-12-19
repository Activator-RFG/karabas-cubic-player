// Multi-chip container format modules:
//   - .ts  : TurboSound 2xAY container ("02TS" 16-byte footer) -> FPGA dual hardware YM2149
//   - .mtc : ZXTune MultiTrackContainer ("MTC1" IFF) -> dual AY, AY+FM, FM, or SAA1099 (.cop)
#include <string.h>
#include <stdint.h>
#include "../fmt.h"
#include "../fpga.h"
#include "../tfm_fpga.h"
#include "../cop_fpga.h"
#include "../ay/ay_engine.h"
#include "../mmio.h"

#define MTC_MAX_FILE (1024u * 1024u)

static char C_err[48];

static void set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(C_err) - 1; i++) C_err[i] = s[i];
  C_err[i] = 0;
}

static uint16_t rd_le16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t rd_be32(const uint8_t *p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static const uint8_t *load_to_sdram(const play_src_t *src, uint32_t size, play_progress_t progress) {
  if (!src || size < 16u || size > MTC_MAX_FILE) { set_err("Container: bad size"); return NULL; }
  if (!src->f) return src->mem;
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1)) {
    if ((uint32_t)(R_US - t0) > 200000u) { set_err("SDRAM not ready"); return NULL; }
  }
  uint8_t *dst = (uint8_t *)SDRAM_BASE;
  uint32_t off = 0;
  while (off < size) {
    uint32_t n = size - off;
    if (n > 4096u) n = 4096u;
    UINT got = 0;
    if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
      set_err("Container: read error");
      return NULL;
    }
    off += got;
    if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
  }
  return dst;
}

// ============================================================================
// 1. TurboSound (.ts) — 2xAY module container with 16-byte "02TS" footer
// ============================================================================
static int detect_ts(const uint8_t *p, uint32_t n) {
  // Header is the first submodule (e.g. PT3/STC/ASC), footer is at EOF; detect by ext or footer if full buffer
  if (!p || n < 32u) return 0;
  if (n >= 272u && memcmp(p + n - 4u, "02TS", 4) == 0) return 1;
  return 0;
}

static int play_ts(const play_src_t *src, uint32_t size, play_progress_t progress) {
  C_err[0] = 0;
  const uint8_t *d = load_to_sdram(src, size, progress);
  if (!d) return -1;
  if (size < 32u) { set_err("TS: file too small"); return -1; }

  // Locate 16-byte TurboSound footer: [ID1:4][Size1:2][ID2:4][Size2:2]["02TS":4]
  uint32_t foff = 0;
  int found = 0;
  if (size >= 16u && memcmp(d + size - 4u, "02TS", 4) == 0) {
    foff = size - 16u;
    found = 1;
  } else {
    // Scan backward in case of trailing padding
    for (uint32_t p = size - 4u; p >= 16u; p--) {
      if (memcmp(d + p, "02TS", 4) == 0) {
        uint32_t cand = p - 12u;
        uint32_t s1 = rd_le16(d + cand + 4u);
        uint32_t s2 = rd_le16(d + cand + 10u);
        if (s1 + s2 == cand) { foff = cand; found = 1; break; }
      }
    }
  }
  if (!found) {
    // Fallback: some .ts files are raw PT3 3.7 TS modules
    int f = ay_engine_detect_fmt(d, size, NULL);
    if (f >= 0) return ay_start_pair(f, d, size, -1, NULL, 0, size, NULL);
    set_err("TS: missing 02TS footer");
    return -1;
  }

  const uint8_t *foot = d + foff;
  uint32_t sz1 = rd_le16(foot + 4u);
  uint32_t sz2 = rd_le16(foot + 10u);
  if (sz1 < 16u || sz2 < 16u || sz1 + sz2 > foff) {
    set_err("TS: bad submodule sizes");
    return -1;
  }
  const uint8_t *m1 = d;
  const uint8_t *m2 = d + sz1;
  int f1 = ay_engine_detect_fmt(m1, sz1, (const char *)(foot + 0u));
  int f2 = ay_engine_detect_fmt(m2, sz2, (const char *)(foot + 6u));
  if (f1 < 0) f1 = AYF_PT3;
  if (f2 < 0) f2 = f1;
  return ay_start_pair(f1, m1, sz1, f2, m2, sz2, size, NULL);
}

// ============================================================================
// 2. ZXTune MultiTrackContainer (.mtc) — IFF "MTC1"
// ============================================================================
static int detect_mtc(const uint8_t *p, uint32_t n) {
  return p && n >= 12u && memcmp(p, "MTC1", 4) == 0;
}

static void copy_iff_str(char *dst, int cap, const uint8_t *s, uint32_t len) {
  int o = 0;
  for (uint32_t i = 0; i < len && o < cap - 1; i++) {
    uint8_t c = s[i];
    dst[o++] = (c >= 0x20u && c < 0x7Fu) ? (char)c : ' ';
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static int is_tfm_payload(const uint8_t *d, uint32_t sz) {
  if (sz >= 43u && memcmp(d, "TFMcom", 6) == 0) return 1;
  if (sz >= 8u && memcmp(d, "TFMD", 4) == 0) return 1;
  if (sz >= 64u && memcmp(d, "TFMfmtV2", 8) == 0) return 1;
  return 0;
}

static int is_cop_payload(const uint8_t *d, uint32_t sz) {
  return sz >= 0x1Eu && memcmp(d + 0x0A, "ETracker (C) BY ESI.", 20) == 0;
}

static int play_mtc(const play_src_t *src, uint32_t size, play_progress_t progress) {
  C_err[0] = 0;
  const uint8_t *d = load_to_sdram(src, size, progress);
  if (!d) return -1;
  if (size < 16u || memcmp(d, "MTC1", 4) != 0) {
    set_err("MTC: bad MTC1 header");
    return -1;
  }

  uint32_t root_sz = rd_be32(d + 4u);
  uint32_t root_end = (8u + root_sz <= size) ? (8u + root_sz) : size;

  char auth[48] = {0}, name[48] = {0}, title[64] = {0};
  const uint8_t *tr_data[8];
  uint32_t tr_len[8];
  int ntracks = 0;

  uint32_t pos = 8u;
  while (pos + 8u <= root_end) {
    const uint8_t *cid = d + pos;
    uint32_t csz = rd_be32(d + pos + 4u);
    pos += 8u;
    if (pos + csz > root_end) break;

    if (memcmp(cid, "AUTH", 4) == 0 && !auth[0]) {
      copy_iff_str(auth, (int)sizeof(auth), d + pos, csz);
    } else if (memcmp(cid, "NAME", 4) == 0 && !name[0]) {
      copy_iff_str(name, (int)sizeof(name), d + pos, csz);
    } else if (memcmp(cid, "TRCK", 4) == 0 && ntracks < 8) {
      uint32_t tpos = pos, tend = pos + csz;
      while (tpos + 8u <= tend) {
        const uint8_t *tid = d + tpos;
        uint32_t tsz = rd_be32(d + tpos + 4u);
        tpos += 8u;
        if (tpos + tsz > tend) break;
        if (memcmp(tid, "DATA", 4) == 0 && tsz >= 16u) {
          tr_data[ntracks] = d + tpos;
          tr_len[ntracks] = tsz;
          ntracks++;
        }
        tpos += (tsz + 1u) & ~1u;
      }
    }
    pos += (csz + 1u) & ~1u;
  }

  if (ntracks == 0) {
    set_err("MTC: no tracks found");
    return -1;
  }

  // Format combined title "Author - Title"
  {
    int o = 0;
    if (auth[0]) {
      for (int i = 0; auth[i] && o < (int)sizeof(title) - 1; i++) title[o++] = auth[i];
    }
    if (name[0]) {
      if (o > 0 && o + 3 < (int)sizeof(title)) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
      for (int i = 0; name[i] && o < (int)sizeof(title) - 1; i++) title[o++] = name[i];
    }
    title[o] = 0;
  }

  // Classify tracks: AY, FM (TFC/TFD/TFE), COP (SAA1099)
  const uint8_t *fm_ptr = NULL; uint32_t fm_sz = 0;
  const uint8_t *cop_ptr = NULL; uint32_t cop_sz = 0;
  const uint8_t *ay_ptr[2] = { NULL, NULL };
  uint32_t ay_sz[2] = { 0, 0 };
  int ay_fmt[2] = { -1, -1 };
  int nay = 0;

  for (int i = 0; i < ntracks; i++) {
    if (!fm_ptr && is_tfm_payload(tr_data[i], tr_len[i])) {
      fm_ptr = tr_data[i]; fm_sz = tr_len[i];
    } else if (!cop_ptr && is_cop_payload(tr_data[i], tr_len[i])) {
      cop_ptr = tr_data[i]; cop_sz = tr_len[i];
    } else if (nay < 2) {
      int f = ay_engine_detect_fmt(tr_data[i], tr_len[i], NULL);
      if (f >= 0) {
        ay_ptr[nay] = tr_data[i];
        ay_sz[nay] = tr_len[i];
        ay_fmt[nay] = f;
        nay++;
      } else if (!fm_ptr && tr_len[i] >= 80u && tr_data[i][1] >= 1u && tr_data[i][1] <= 15u && tr_data[i][2] <= 0x40u) {
        // Fallback: legacy TFM Music Maker v0.1-1.2 (.tf0/.tfe) without magic signature
        fm_ptr = tr_data[i]; fm_sz = tr_len[i];
      }
    }
  }

  // Dispatch to the best matching engine!
  if (fm_ptr) {
    return tfm_fpga_start_mtc(fm_ptr, fm_sz,
                              ay_fmt[0], ay_ptr[0], ay_sz[0],
                              ay_fmt[1], ay_ptr[1], ay_sz[1],
                              size, title);
  }
  if (nay > 0) {
    return ay_start_pair(ay_fmt[0], ay_ptr[0], ay_sz[0],
                         ay_fmt[1], ay_ptr[1], ay_sz[1],
                         size, title);
  }
  if (cop_ptr) {
    play_src_t ms;
    memset(&ms, 0, sizeof(ms));
    ms.mem = cop_ptr;
    return cop_fpga_start(&ms, cop_sz, NULL);
  }

  set_err("MTC: unsupported subtrack");
  return -1;
}

static const char *err_ts_mtc(void) {
  if (C_err[0]) return C_err;
  const char *e = pt3_error();
  if (e && e[0]) return e;
  e = tfm_fpga_error();
  if (e && e[0]) return e;
  return cop_fpga_error();
}

const fmt_module_t fmt_ts  = { "ts",  "ts",  detect_ts,  play_ts,  err_ts_mtc };
const fmt_module_t fmt_mtc = { "mtc", "mtc", detect_mtc, play_mtc, err_ts_mtc };
