// Impulse Tracker modules: "IMPM" at offset 0. New full IT parser/replayer + fastmix.
// With the IT_HW_MIX build flag (sw/Makefile HW_MIX=1, bitstream HW_MIXER=1) the
// same player is mixed by the FPGA and this file does not change: the choice is
// inside it_fpga_start()/it_fpga_service() and falls back to fastmix as a whole.
#include <string.h>
#include "../fmt.h"
#include "../it_fpga.h"

static int detect(const uint8_t *p, uint32_t n) {
  return p && n >= 4 && !memcmp(p, "IMPM", 4);
}

static int play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return it_fpga_start(src, size, progress);
}

static const char *error(void) { return it_fpga_error(); }

const fmt_module_t fmt_it = { "it", "it", detect, play, error };
