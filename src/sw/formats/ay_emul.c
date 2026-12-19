// Project AY (.ay ZXAYEMUL) format module
#include <string.h>
#include "../fmt.h"
#include "../ay_emul_fpga.h"

static int ay_detect(const uint8_t *p, uint32_t n) {
  return p && n >= 20u && memcmp(p, "ZXAYEMUL", 8) == 0;
}

static int ay_play(const play_src_t *s, uint32_t n, play_progress_t p) {
  return ay_emul_start(s, n, p);
}

const fmt_module_t fmt_ay = {
  "ay", "ay", ay_detect, ay_play, ay_emul_error
};
