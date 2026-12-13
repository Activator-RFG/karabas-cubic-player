// VGM & VGZ format modules
#include <string.h>
#include "../fmt.h"
#include "../vgm_fpga.h"

static int detect_vgm(const uint8_t *p, uint32_t n) {
  return p && n >= 4 && memcmp(p, "Vgm ", 4) == 0;
}

static int detect_vgz(const uint8_t *p, uint32_t n) {
  return p && n >= 3 && p[0] == 0x1Fu && p[1] == 0x8Bu && p[2] == 0x08u;
}

static int play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return vgm_fpga_start(src, size, progress);
}

static const char *error(void) { return vgm_fpga_error(); }

const fmt_module_t fmt_vgm = { "vgm", "vgm", detect_vgm, play, error };
const fmt_module_t fmt_vgz = { "vgz", "vgz", detect_vgz, play, error };
