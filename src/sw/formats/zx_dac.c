// Format registry wrappers for all 7 ZX Spectrum Digital Trackers (CHI, DMM, DST, PDT, SQD, STR, ET1)
#include <string.h>
#include "../fmt.h"
#include "../zx_dac_fpga.h"

static int det_chi(const uint8_t *p, uint32_t n) { return p && n >= 1024u && memcmp(p, "CHIPv", 5) == 0; }
static int det_dmm(const uint8_t *p, uint32_t n) {
  if (!p || n < 0x160u) return 0;
  uint8_t ps = p[0x0C];
  return (ps == 64 || ps == 48 || ps == 32 || ps == 24) && p[0x40] >= 1 && p[0x40] <= 30 && p[0x43] < 50;
}
static int det_dst(const uint8_t *p, uint32_t n) { return p && n >= 0x1B200u && p[0x65] >= 1 && p[0x65] <= 99; }
static int det_pdt(const uint8_t *p, uint32_t n) { return p && n >= 0x8300u && p[0xEF] >= 1 && p[0xEF] <= 240; }
static int det_sqd(const uint8_t *p, uint32_t n) { return p && n >= 0x4400u && p[0x210] >= 1 && p[0x210] <= 32; }
static int det_str(const uint8_t *p, uint32_t n) { return p && n >= 0x19B0u && p[0xCB] >= 2 && p[0xCB] <= 128 && (p[0xCB] & 1) == 0; }
static int det_et1(const uint8_t *p, uint32_t n) { return p && n >= 0x7C00u && p[1] >= 1 && p[1] <= 30; }

static int play_chi(const play_src_t *s, uint32_t n, play_progress_t p) { return zx_dac_start(ZXDAC_FMT_CHI, s, n, p); }
static int play_dmm(const play_src_t *s, uint32_t n, play_progress_t p) { return zx_dac_start(ZXDAC_FMT_DMM, s, n, p); }
static int play_dst(const play_src_t *s, uint32_t n, play_progress_t p) { return zx_dac_start(ZXDAC_FMT_DST, s, n, p); }
static int play_pdt(const play_src_t *s, uint32_t n, play_progress_t p) { return zx_dac_start(ZXDAC_FMT_PDT, s, n, p); }
static int play_sqd(const play_src_t *s, uint32_t n, play_progress_t p) { return zx_dac_start(ZXDAC_FMT_SQD, s, n, p); }
static int play_str(const play_src_t *s, uint32_t n, play_progress_t p) { return zx_dac_start(ZXDAC_FMT_STR, s, n, p); }
static int play_et1(const play_src_t *s, uint32_t n, play_progress_t p) { return zx_dac_start(ZXDAC_FMT_ET1, s, n, p); }

const fmt_module_t fmt_chi = { "chi", "chi", det_chi, play_chi, zx_dac_error };
const fmt_module_t fmt_dmm = { "dmm", "dmm", det_dmm, play_dmm, zx_dac_error };
const fmt_module_t fmt_dst = { "dst", "dst", det_dst, play_dst, zx_dac_error };
const fmt_module_t fmt_pdt = { "pdt", "pdt", det_pdt, play_pdt, zx_dac_error };
const fmt_module_t fmt_sqd = { "sqd", "sqd", det_sqd, play_sqd, zx_dac_error };
const fmt_module_t fmt_str = { "str", "str", det_str, play_str, zx_dac_error };
const fmt_module_t fmt_et1 = { "et1", "et1", det_et1, play_et1, zx_dac_error };
