// PCM WAV format module
#include <string.h>
#include "../fmt.h"
#include "../wav_fpga.h"

static int detect(const uint8_t *p, uint32_t n) {
  return p && n >= 12 && memcmp(p, "RIFF", 4) == 0 && memcmp(p + 8, "WAVE", 4) == 0;
}
static int play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return wav_fpga_start(src, size, progress);
}
static const char *error(void) { return wav_fpga_error(); }

const fmt_module_t fmt_wav = { "wav", "wav", detect, play, error };
