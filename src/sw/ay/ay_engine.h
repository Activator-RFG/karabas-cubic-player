// One AY/YM register-stream engine. The replayers come from libayfly
// (AY-3-8910/12 Emulator, S.V. Bulba; GPLv2, see ay/COPYING).
#pragma once
#include <stdint.h>

enum {
  AYF_PT1 = 0,
  AYF_PT2,
  AYF_PT3,
  AYF_STC,
  AYF_ASC,
  AYF_PSC,
  AYF_SQT,
  AYF_STP,
  AYF_VTX,
  AYF_PSG,
  AYF_VT2,
  AYF_FTC,
  AYF_GTR,
  AYF_ST3,
  AYF_FYM,
  AYF_ST1,
  AYF_AYC
};

#ifdef __cplusplus
extern "C" {
#endif
int ay_engine_start(int fmt, const uint8_t *data, uint32_t size);
int ay_engine_start_pair(int fmt0, const uint8_t *d0, uint32_t sz0,
                         int fmt1, const uint8_t *d1, uint32_t sz1);
int ay_engine_detect_fmt(const uint8_t *data, uint32_t size, const char *tag4);
void ay_engine_tick(void);
void ay_engine_stop(void);
int ay_engine_active(void);
int ay_engine_channels(void);
int ay_engine_int_freq(void);
int ay_engine_position(void);
int ay_engine_length(void);
const char *ay_engine_title(void);
#ifdef __cplusplus
}
#endif

// implemented in ay_players.cpp: the shared two-chip register file
#ifdef __cplusplus
extern "C" {
#endif
void ayp_write_reg(int chip, int reg, int val);
int ayp_read_reg(int chip, int reg);
#ifdef __cplusplus
}
#endif
