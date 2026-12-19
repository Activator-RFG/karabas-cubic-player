// Minimal player_api.h stub for Karabas Cubic Player (zero floats).
#pragma once
#include <stdint.h>

struct player_loader {
  void *ctx;
  uint8_t *(*fetch)(void *ctx, const char *name, uint32_t *out_len);
};

struct player_api {
  const char *name;
  const char **extensions;
  void *(*init)(void *data, uint32_t len, int32_t sample_rate);
  void  (*free)(void *state);
  void  (*get_audio)(void *state, float *output, int32_t frames);
  void *(*init_ex)(void *data, uint32_t len, int32_t sample_rate, struct player_loader *loader);
};
