// E-Tracker (.cop) SAA1099 format module
#include <string.h>
#include "../fmt.h"
#include "../cop_fpga.h"

static int detect_cop(const uint8_t *p, uint32_t n) {
  return p && n >= 0x1Eu && memcmp(p + 0x0A, "ETracker (C) BY ESI.", 20) == 0;
}

static int play_cop(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return cop_fpga_start(src, size, progress);
}

static const char *err_cop(void) { return cop_fpga_error(); }

const fmt_module_t fmt_cop = { "cop", "cop", detect_cop, play_cop, err_cop };
const fmt_module_t fmt_etc = { "cop", "etc", detect_cop, play_cop, err_cop };
