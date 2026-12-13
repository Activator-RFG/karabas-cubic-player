// FLAC lossless audio format module (.flac)
#include <string.h>
#include "../fmt.h"
#include "../flac_fpga.h"

static int detect(const uint8_t *p, uint32_t n) {
  return p && n >= 4 && memcmp(p, "fLaC", 4) == 0;
}

static int play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return flac_fpga_start(src, size, progress);
}

static const char *error(void) { return flac_fpga_error(); }

const fmt_module_t fmt_flac = { "flac", "flac", detect, play, error };
