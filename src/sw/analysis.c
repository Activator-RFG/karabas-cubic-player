// Stereo DAC tap ring buffer for Open Cubic Player's integer FFT, scopes, and phase graph.
#include <string.h>
#include "analysis.h"

int16_t an_buf[AN_N];
int16_t an_buf_l[AN_N];
int16_t an_buf_r[AN_N];
uint16_t an_wr;
static int an_enabled = 1;

void analysis_set_enabled(int on) { an_enabled = on ? 1 : 0; }
int analysis_enabled(void) { return an_enabled; }

void analysis_bands(uint8_t *out, int n) {
  if (out && n > 0) memset(out, 0, (size_t)n);
}
