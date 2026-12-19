// AdLib / OPL2 / OPL3 format modules (DRO, RAW, IMF/WLF, CMF, HSC, RAD, AMD, SA2, SAT, LDS, D00, A2M)
#include <string.h>
#include "../fmt.h"
#include "../adlib_fpga.h"
#include "../xmp_fpga.h"

static int det_dro(const uint8_t *p, uint32_t n) { return p && n >= 8 && memcmp(p, "DBRAWOPL", 8) == 0; }
static int det_raw(const uint8_t *p, uint32_t n) { return p && n >= 8 && memcmp(p, "RAWADATA", 8) == 0; }
static int det_cmf(const uint8_t *p, uint32_t n) { return p && n >= 4 && memcmp(p, "CTMF", 4) == 0; }
static int det_rad(const uint8_t *p, uint32_t n) { return p && n >= 16 && memcmp(p, "RAD by REALiTY!!", 16) == 0; }
static int det_sa2(const uint8_t *p, uint32_t n) { return p && n >= 5 && memcmp(p, "SAdT", 4) == 0 && p[4] >= 8 && p[4] <= 9; }
static int det_sat(const uint8_t *p, uint32_t n) { return p && n >= 5 && memcmp(p, "SAdT", 4) == 0 && p[4] >= 1 && p[4] <= 9; }
static int det_d00(const uint8_t *p, uint32_t n) { return p && n >= 12 && memcmp(p, "JCH\x26\x02\x66", 6) == 0; }
static int det_a2m(const uint8_t *p, uint32_t n) { return p && n >= 16 && memcmp(p, "_A2module_", 10) == 0; }

static int play_dro(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_DRO, pr); }
static int play_raw(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_RAW, pr); }
static int play_wlf(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_WLF, pr); }
static int play_cmf(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_CMF, pr); }
static int play_hsc(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_HSC, pr); }
static int play_rad(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_RAD, pr); }
static int play_amd(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_AMD, pr); }
static int play_sa2(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_SA2, pr); }
static int play_sat(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_SAT, pr); }
static int play_lds(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_LDS, pr); }
static int play_d00(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_D00, pr); }
static int play_a2m(const play_src_t *s, uint32_t sz, play_progress_t pr) { return adlib_fpga_start(s, sz, ADLIB_A2M, pr); }

// Smart .imf dispatcher: Imago Orpheus tracker ("IM10" @ 0x3C) -> libxmp, else id Software AdLib IMF
static int play_imf(const play_src_t *s, uint32_t sz, play_progress_t pr) {
  if (s && sz >= 64) {
    uint8_t hdr[64];
    UINT got = 0;
    if (s->f) {
      if (src_read((play_src_t *)s, 0, hdr, 64, &got) == 0 && got == 64 && memcmp(hdr + 0x3C, "IM10", 4) == 0)
        return xmp_fpga_start(s, sz, pr);
    } else if (s->mem && memcmp(s->mem + 0x3C, "IM10", 4) == 0) {
      return xmp_fpga_start(s, sz, pr);
    }
  }
  return adlib_fpga_start(s, sz, ADLIB_IMF, pr);
}

static const char *adlib_err(void) {
  const char *e = adlib_fpga_error();
  return (e && e[0]) ? e : xmp_fpga_error();
}

const fmt_module_t fmt_dro = { "dro", "dro", det_dro, play_dro, adlib_err };
const fmt_module_t fmt_raw = { "raw", "raw", det_raw, play_raw, adlib_err };
const fmt_module_t fmt_imf = { "imf", "imf", NULL,    play_imf, adlib_err };
const fmt_module_t fmt_wlf = { "wlf", "wlf", NULL,    play_wlf, adlib_err };
const fmt_module_t fmt_cmf = { "cmf", "cmf", det_cmf, play_cmf, adlib_err };
const fmt_module_t fmt_hsc = { "hsc", "hsc", NULL,    play_hsc, adlib_err };
const fmt_module_t fmt_rad = { "rad", "rad", det_rad, play_rad, adlib_err };
const fmt_module_t fmt_amd = { "amd", "amd", NULL,    play_amd, adlib_err };
const fmt_module_t fmt_sa2 = { "sa2", "sa2", det_sa2, play_sa2, adlib_err };
const fmt_module_t fmt_sat = { "sat", "sat", det_sat, play_sat, adlib_err };
const fmt_module_t fmt_lds = { "lds", "lds", NULL,    play_lds, adlib_err };
const fmt_module_t fmt_d00 = { "d00", "d00", det_d00, play_d00, adlib_err };
const fmt_module_t fmt_a2m = { "a2m", "a2m", det_a2m, play_a2m, adlib_err };
