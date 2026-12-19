// Whole replayers from libayfly: PT1/PT2/PT3, STC, ASC, PSC, SQT, STP, VTX, PSG.
// They only produce YM2149 register writes, which go to our two RTL chips.
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

#include "ay_engine.h"
extern "C" {
#include "../lha_dec.h"
}
#ifndef abs
#define abs(x) ((x) < 0 ? -(x) : (x))
#endif

struct AYSongInfo {
  unsigned char *module, *module1, *file_data;
  unsigned long module_len, file_len;
  unsigned long Length, Loop;
  void *data, *data1;
  bool is_ts;
  bool ts_single;       // one PT3 module holds both chips (mirrored patterns)
  bool no_internal_ts;  // container already supplies separate chip 0 / chip 1 tracks
  unsigned int ts_mode; // mirrored-pattern base from the PT3 3.7 Mode byte
  unsigned char chip_type;
  int int_freq;         // interrupt/frame rate in Hz (default 50)
  const char *Name, *Author, *TrackName, *CompName, *PrgName;
};


// newlib-nano without libstdc++: the replayers only use new/delete for their state.
extern "C" void *malloc(size_t); extern "C" void *calloc(size_t, size_t); extern "C" void free(void *);
void *operator new(size_t n) { return malloc(n); }
void *operator new[](size_t n) { return malloc(n); }
void operator delete(void *p) noexcept { free(p); }
void operator delete[](void *p) noexcept { free(p); }
void operator delete(void *p, size_t) noexcept { free(p); }
void operator delete[](void *p, size_t) noexcept { free(p); }

static AYSongInfo ayi, ayi2;
static int ay_ticks, ay_total;
static void (*ay_play_fn)(AYSongInfo&);
static void (*ay_cleanup_fn)(AYSongInfo&);
static void (*ay_play_fn2)(AYSongInfo&);
static void (*ay_cleanup_fn2)(AYSongInfo&);

unsigned short ay_sys_getword(unsigned char *p) {
  return (unsigned short) (p[0] | (p[1] << 8));
}
unsigned long ay_sys_getdword(unsigned char *p) {
  return (unsigned long) (p[0] | (p[1] << 8) | (p[2] << 16) | ((unsigned long) p[3] << 24));
}
void ay_sys_writeword(unsigned char *p, unsigned short v) {
  p[0] = (unsigned char) v;
  p[1] = (unsigned char) (v >> 8);
}
static char ay_strbuf[4][64];
static int ay_strn;
const char *ay_sys_getstr(const unsigned char *p, unsigned long n) {
  char *d = ay_strbuf[ay_strn++ & 3];
  if (n > 63) n = 63;
  memcpy(d, p, n);
  d[n] = 0;
  for (int i = (int) n - 1; i >= 0 && d[i] == ' '; i--) d[i] = 0;
  return d;
}
void ay_setchiptype(AYSongInfo *, int) {}
void ay_setayfreq(AYSongInfo *, int) {}
int ay_sys_decodelha(AYSongInfo &info, unsigned long offset) {
  if (!info.file_data || !info.module || offset >= info.file_len) return 0;
  uint32_t out_len = info.module_len / 2; // VTX_Init allocates VTX_UnpackSize * 2
  if (out_len == 0) return 0;
  return lha_decode_raw(info.file_data + offset, (uint32_t)(info.file_len - offset),
                        info.module, out_len, 13) > 0 ? 1 : 0;
}

void ay_resetay(AYSongInfo *info, int chip = 0) {
  if (info == &ayi2) chip = 1;
  for (int r = 0; r < 16; r++) ayp_write_reg(chip, r, r == 7 ? 0xff : 0);
}
void ay_writeay(AYSongInfo *info, int reg, int val, int chip = 0) {
  if (info == &ayi2) chip = 1;
  if (reg >= 0 && reg < 16) ayp_write_reg(chip, reg, val);
}
int ay_readay(AYSongInfo *info, int reg) {
  int chip = (info == &ayi2) ? 1 : 0;
  return (reg >= 0 && reg < 16) ? ayp_read_reg(chip, reg) : 0;
}

#define AY_CHNL_A_FINE 0
#define AY_CHNL_A_COARSE 1
#define AY_CHNL_B_FINE 2
#define AY_CHNL_B_COARSE 3
#define AY_CHNL_C_FINE 4
#define AY_CHNL_C_COARSE 5
#define AY_NOISE_PERIOD 6
#define AY_MIXER 7
#define AY_CHNL_A_VOL 8
#define AY_CHNL_B_VOL 9
#define AY_CHNL_C_VOL 10
#define AY_ENV_FINE 11
#define AY_ENV_COARSE 12
#define AY_ENV_SHAPE 13

#include "players/PT1Play.h"
#include "players/PT2Play.h"
#include "players/PT3Play.h"
#include "players/STCPlay.h"
#include "players/ASCPlay.h"
#include "players/PSCPlay.h"
#include "players/SQTPlay.h"
#include "players/STPPlay.h"
#include "players/VTXPlay.h"
#include "players/PSGPlay.h"
#include "players/FYMPlay.h"
#include "players/GTRPlay.h"
#include "players/ST3Play.h"
#include "players/ST1Play.h"
#include "players/AYCPlay.h"
#include "players/FTCPlay.h"
#include "players/VT2Play.h"

static int start_slot(AYSongInfo &slot, int fmt, const uint8_t *data, uint32_t size,
                      bool no_internal_ts,
                      void (**out_play)(AYSongInfo&), void (**out_clean)(AYSongInfo&)) {
  if (!data || size < 16) return -1;
  memset(&slot, 0, sizeof(slot));
  slot.module = (unsigned char *) data;
  slot.file_data = (unsigned char *) data;
  slot.module_len = slot.file_len = size;
  slot.no_internal_ts = no_internal_ts;
  slot.int_freq = 50;
  *out_play = 0; *out_clean = 0;
  switch (fmt) {
    case AYF_PT1: PT1_Init(slot); *out_play = PT1_Play; *out_clean = PT1_Cleanup; PT1_GetInfo(slot); break;
    case AYF_PT2: PT2_Init(slot); *out_play = PT2_Play; *out_clean = PT2_Cleanup; PT2_GetInfo(slot); break;
    case AYF_PT3: PT3_Init(slot); *out_play = PT3_Play; *out_clean = PT3_Cleanup; PT3_GetInfo(slot); break;
    case AYF_STC: STC_Init(slot); *out_play = STC_Play; *out_clean = STC_Cleanup; STC_GetInfo(slot); break;
    case AYF_ASC: ASC_Init(slot); *out_play = ASC_Play; *out_clean = ASC_Cleanup; ASC_GetInfo(slot); break;
    case AYF_PSC: PSC_Init(slot); *out_play = PSC_Play; *out_clean = PSC_Cleanup; PSC_GetInfo(slot); break;
    case AYF_SQT: SQT_Init(slot); *out_play = SQT_Play; *out_clean = SQT_Cleanup; SQT_GetInfo(slot); break;
    case AYF_STP: STP_Init(slot); *out_play = STP_Play; *out_clean = STP_Cleanup; STP_GetInfo(slot); break;
    case AYF_VTX: VTX_Init(slot); *out_play = VTX_Play; *out_clean = VTX_Cleanup; VTX_GetInfo(slot); break;
    case AYF_PSG: PSG_Init(slot); *out_play = PSG_Play; *out_clean = PSG_Cleanup; PSG_GetInfo(slot); break;
    case AYF_VT2: VT2_Init(slot); if (!slot.data) return -1; *out_play = VT2_Play; *out_clean = VT2_Cleanup; VT2_GetInfo(slot); break;
    case AYF_FTC: FTC_Init(slot); if (!slot.data) return -1; *out_play = FTC_Play; *out_clean = FTC_Cleanup; FTC_GetInfo(slot); break;
    case AYF_GTR: GTR_Init(slot); if (!slot.data) return -1; *out_play = GTR_Play; *out_clean = GTR_Cleanup; GTR_GetInfo(slot); break;
    case AYF_ST3: ST3_Init(slot); if (!slot.data) return -1; *out_play = ST3_Play; *out_clean = ST3_Cleanup; ST3_GetInfo(slot); break;
    case AYF_FYM: FYM_Init(slot); if (!slot.data) return -1; *out_play = FYM_Play; *out_clean = FYM_Cleanup; FYM_GetInfo(slot); break;
    case AYF_ST1: ST1_Init(slot); if (!slot.data) return -1; *out_play = ST3_Play; *out_clean = ST3_Cleanup; ST3_GetInfo(slot); break;
    case AYF_AYC: AYC_Init(slot); if (!slot.data) return -1; *out_play = AYC_Play; *out_clean = AYC_Cleanup; AYC_GetInfo(slot); break;
    default: return -1;
  }
  return *out_play ? 0 : -1;
}

extern "C" int ay_engine_detect_fmt(const uint8_t *d, uint32_t sz, const char *tag4) {
  if (!d || sz < 16) return -1;
  unsigned char *m = (unsigned char *) d;
  if (tag4) {
    if (memcmp(tag4, "PT3", 3) == 0 || memcmp(tag4, "pt3", 3) == 0) return AYF_PT3;
    if (memcmp(tag4, "PT2", 3) == 0 || memcmp(tag4, "pt2", 3) == 0) return AYF_PT2;
    if (memcmp(tag4, "PT1", 3) == 0 || memcmp(tag4, "pt1", 3) == 0) return AYF_PT1;
    if (memcmp(tag4, "STC", 3) == 0 || memcmp(tag4, "stc", 3) == 0) return AYF_STC;
    if (memcmp(tag4, "ASC", 3) == 0 || memcmp(tag4, "asc", 3) == 0) return AYF_ASC;
    if (memcmp(tag4, "PSC", 3) == 0 || memcmp(tag4, "psc", 3) == 0) return AYF_PSC;
    if (memcmp(tag4, "SQT", 3) == 0 || memcmp(tag4, "sqt", 3) == 0) return AYF_SQT;
    if (memcmp(tag4, "STP", 3) == 0 || memcmp(tag4, "stp", 3) == 0) return AYF_STP;
    if (memcmp(tag4, "VTX", 3) == 0 || memcmp(tag4, "vtx", 3) == 0) return AYF_VTX;
    if (memcmp(tag4, "PSG", 3) == 0 || memcmp(tag4, "psg", 3) == 0) return AYF_PSG;
    if (memcmp(tag4, "VT2", 3) == 0 || memcmp(tag4, "vt2", 3) == 0) return AYF_VT2;
    if (memcmp(tag4, "FTC", 3) == 0 || memcmp(tag4, "ftc", 3) == 0) return AYF_FTC;
    if (memcmp(tag4, "GTR", 3) == 0 || memcmp(tag4, "gtr", 3) == 0) return AYF_GTR;
    if (memcmp(tag4, "ST3", 3) == 0 || memcmp(tag4, "st3", 3) == 0) return AYF_ST3;
    if (memcmp(tag4, "FYM", 3) == 0 || memcmp(tag4, "fym", 3) == 0) return AYF_FYM;
    if (memcmp(tag4, "ST1", 3) == 0 || memcmp(tag4, "st1", 3) == 0) return AYF_ST1;
    if (memcmp(tag4, "AYC", 3) == 0 || memcmp(tag4, "ayc", 3) == 0) return AYF_AYC;
  }
  // Exact magic headers first, then validated *_Detect() checks
  if (sz >= 14 && (memcmp(d, "ProTracker 3.", 13) == 0 || memcmp(d, "Vortex Tracker", 14) == 0)) return AYF_PT3;
  if (VT2_Detect(m, sz)) return AYF_VT2;
  if (PSG_Detect(m, sz)) return AYF_PSG;
  if (VTX_Detect(m, sz)) return AYF_VTX;
  if (PSC_Detect(m, sz)) return AYF_PSC;
  if (FTC_Detect(m, sz)) return AYF_FTC;
  if (GTR_Detect(m, sz)) return AYF_GTR;
  if (PT3_Detect(m, sz)) return AYF_PT3;
  if (ASC_Detect(m, sz)) return AYF_ASC;
  if (STP_Detect(m, sz)) return AYF_STP;
  if (ST3_Detect(m, sz)) return AYF_ST3;
  if (PT2_Detect(m, sz)) return AYF_PT2;
  if (PT1_Detect(m, sz)) return AYF_PT1;
  if (STC_Detect(m, sz)) return AYF_STC;
  if (SQT_Detect(m, sz)) return AYF_SQT;
  if (FYM_Detect(m, sz)) return AYF_FYM;
  if (AYC_Detect(m, sz)) return AYF_AYC;
  if (ST1_Detect(m, sz)) return AYF_ST1;
  return -1;
}

extern "C" int ay_engine_start(int fmt, const uint8_t *data, uint32_t size) {
  ay_engine_stop();
  if (start_slot(ayi, fmt, data, size, false, &ay_play_fn, &ay_cleanup_fn) != 0) return -1;
  ay_ticks = 0;
  ay_total = (int) ayi.Length;
  return 0;
}

extern "C" int ay_engine_start_pair(int fmt0, const uint8_t *d0, uint32_t sz0,
                                    int fmt1, const uint8_t *d1, uint32_t sz1) {
  ay_engine_stop();
  bool has_second = (d1 && sz1 >= 16 && fmt1 >= 0);
  if (start_slot(ayi, fmt0, d0, sz0, has_second, &ay_play_fn, &ay_cleanup_fn) != 0) return -1;
  ay_ticks = 0;
  ay_total = (int) ayi.Length;
  if (has_second) {
    if (start_slot(ayi2, fmt1, d1, sz1, true, &ay_play_fn2, &ay_cleanup_fn2) == 0) {
      // Do NOT set ayi.is_ts = true! ayi and ayi2 are independent slots; setting ayi.is_ts
      // would make PT3_Play(ayi) dereference NULL ayi.data1/ayi.module1!
      if ((int) ayi2.Length > ay_total) ay_total = (int) ayi2.Length;
    }
  }
  return 0;
}

extern "C" void ay_engine_tick(void) {
  if (!ay_play_fn) return;
  ay_play_fn(ayi);
  if (ay_play_fn2) ay_play_fn2(ayi2);
  ay_ticks++;
}
extern "C" void ay_engine_stop(void) {
  if (ay_cleanup_fn) ay_cleanup_fn(ayi);
  if (ay_cleanup_fn2) ay_cleanup_fn2(ayi2);
  ay_play_fn = 0; ay_cleanup_fn = 0;
  ay_play_fn2 = 0; ay_cleanup_fn2 = 0;
  memset(&ayi, 0, sizeof(ayi));
  memset(&ayi2, 0, sizeof(ayi2));
}
extern "C" int ay_engine_active(void) { return ay_play_fn != 0; }
extern "C" int ay_engine_channels(void) { return (ayi.is_ts || ay_play_fn2) ? 6 : 3; }
extern "C" int ay_engine_int_freq(void) { return (ayi.int_freq >= 10 && ayi.int_freq <= 400) ? ayi.int_freq : 50; }
extern "C" int ay_engine_position(void) { return ay_ticks; }
extern "C" int ay_engine_length(void) { return ay_total; }
extern "C" const char *ay_engine_title(void) { return ayi.Name ? ayi.Name : ""; }
