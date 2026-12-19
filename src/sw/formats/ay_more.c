// AY-family format wrappers. All of them feed the AY engine and the two hardware YM2149s.
#include <string.h>
#include "../fmt.h"
#include "../fpga.h"

static int yes(const uint8_t *p, uint32_t n) { (void) p; (void) n; return 1; }
static int detect_vt2_hdr(const uint8_t *p, uint32_t n) {
  if (!p || n < 16u) return 0;
  uint32_t i = 0;
  if (n >= 3u && p[0] == 0xEF && p[1] == 0xBB && p[2] == 0xBF) i = 3u;
  while (i < n && i < 64u && (p[i] == ' ' || p[i] == '\t' || p[i] == '\r' || p[i] == '\n')) i++;
  return (n - i >= 8u) && memcmp(p + i, "[Module]", 8) == 0;
}
static int detect_fym_hdr(const uint8_t *p, uint32_t n) {
  if (!p || n < 16u) return 0;
  if ((p[0] & 0x0Fu) != 8u || (p[0] >> 4) > 7u || (p[1] & 0x20u)) return 0;
  uint16_t hdr = (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
  return (hdr % 31u) == 0;
}
static const char *err(void) { return pt3_error(); }
static int play_pt1(const play_src_t *s, uint32_t n, play_progress_t p) { return pt1_start(s, n, p); }
static int play_asc(const play_src_t *s, uint32_t n, play_progress_t p) { return asc_start(s, n, p); }
static int play_psc(const play_src_t *s, uint32_t n, play_progress_t p) { return psc_start(s, n, p); }
static int play_sqt(const play_src_t *s, uint32_t n, play_progress_t p) { return sqt_start(s, n, p); }
static int play_stp(const play_src_t *s, uint32_t n, play_progress_t p) { return stp_start(s, n, p); }
static int play_vtx(const play_src_t *s, uint32_t n, play_progress_t p) { return vtx_start(s, n, p); }
static int play_psg(const play_src_t *s, uint32_t n, play_progress_t p) { return psg_start(s, n, p); }
static int play_vt2(const play_src_t *s, uint32_t n, play_progress_t p) { return vt2_start(s, n, p); }
static int play_ftc(const play_src_t *s, uint32_t n, play_progress_t p) { return ftc_start(s, n, p); }
static int play_gtr(const play_src_t *s, uint32_t n, play_progress_t p) { return gtr_start(s, n, p); }
static int play_st3(const play_src_t *s, uint32_t n, play_progress_t p) { return st3_start(s, n, p); }
static int play_fym(const play_src_t *s, uint32_t n, play_progress_t p) { return fym_start(s, n, p); }
static int play_st1(const play_src_t *s, uint32_t n, play_progress_t p) { return st1_start(s, n, p); }
static int play_ayc(const play_src_t *s, uint32_t n, play_progress_t p) { return ayc_start(s, n, p); }

const fmt_module_t fmt_pt1 = { "pt1", "pt1", yes, play_pt1, err };
const fmt_module_t fmt_asc = { "asc", "asc", yes, play_asc, err };
const fmt_module_t fmt_psc = { "psc", "psc", yes, play_psc, err };
const fmt_module_t fmt_sqt = { "sqt", "sqt", yes, play_sqt, err };
const fmt_module_t fmt_stp = { "stp", "stp", yes, play_stp, err };
const fmt_module_t fmt_vtx = { "vtx", "vtx", yes, play_vtx, err };
const fmt_module_t fmt_psg = { "psg", "psg", yes, play_psg, err };
const fmt_module_t fmt_vt2 = { "vt2", "vt2", detect_vt2_hdr, play_vt2, err };
const fmt_module_t fmt_txt = { "txt", "txt", detect_vt2_hdr, play_vt2, err };
const fmt_module_t fmt_ftc = { "ftc", "ftc", yes, play_ftc, err };
const fmt_module_t fmt_gtr = { "gtr", "gtr", yes, play_gtr, err };
const fmt_module_t fmt_st3 = { "st3", "st3", yes, play_st3, err };
const fmt_module_t fmt_fym = { "fym", "fym", detect_fym_hdr, play_fym, err };
const fmt_module_t fmt_st1 = { "st1", "st1", yes, play_st1, err };
const fmt_module_t fmt_ayc = { "ayc", "ayc", yes, play_ayc, err };
