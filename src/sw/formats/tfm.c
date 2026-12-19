// TurboSound FM format modules: .tfc, .tfd, .tfm, .tf0, .tfe
#include <string.h>
#include "../fmt.h"
#include "../tfm_fpga.h"

static int detect_tfc(const uint8_t *p, uint32_t n) {
  return p && n >= 10 && memcmp(p, "TFMcom", 6) == 0;
}

static int detect_tfd(const uint8_t *p, uint32_t n) {
  return p && n >= 8 && memcmp(p, "TFMD", 4) == 0;
}

static int detect_tf0(const uint8_t *p, uint32_t n) {
  // TF0 / legacy TFE (TFM Music Maker v0.1-1.2) has no magic signature: sanity-check header
  return p && n >= 80 && p[1] >= 1 && p[1] <= 15 && p[2] <= 0x40;
}

static int detect_tfe(const uint8_t *p, uint32_t n) {
  if (!p || n < 16) return 0;
  if (memcmp(p, "TFMfmtV2", 8) == 0) return 1;
  return detect_tf0(p, n);
}

static int detect_tfm(const uint8_t *p, uint32_t n) {
  return detect_tfc(p, n) || detect_tfd(p, n) || detect_tfe(p, n);
}

static int play_tfm(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return tfm_fpga_start(src, size, progress);
}

static const char *err_tfm(void) { return tfm_fpga_error(); }

const fmt_module_t fmt_tfc = { "tfc", "tfc", detect_tfc, play_tfm, err_tfm };
const fmt_module_t fmt_tfd = { "tfd", "tfd", detect_tfd, play_tfm, err_tfm };
const fmt_module_t fmt_tfm = { "tfm", "tfm", detect_tfm, play_tfm, err_tfm };
const fmt_module_t fmt_tf0 = { "tf0", "tf0", detect_tf0, play_tfm, err_tfm };
const fmt_module_t fmt_tfe = { "tfe", "tfe", detect_tfe, play_tfm, err_tfm };
