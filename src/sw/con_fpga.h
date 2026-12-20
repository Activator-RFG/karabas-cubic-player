// Unified Console Chiptune Engine (Stage 5) for Cubic Player (Karabas Edition):
//   .gym  - Sega Genesis / Mega Drive (YM2612 + SN76489, raw / GYMX / zlib-GYMX)
//   .kss  - MSX / Master System / Game Gear (Z80 + AY + SN76489 + SCC/SCC+ + YM2413 OPLL)
//   .nsf / .nsfe - Nintendo NES (6502 + full RP2A03 APU + VRC6 + FDS + MMC5 + Sunsoft 5B)
//   .sap  - Atari 8-bit XL/XE (6502 + Mono/Stereo Dual-POKEY, Types B/C/D/S)
//   .gbs  - Nintendo Game Boy / GBC (Sharp SM83 + full DMG APU)
//   .hes  - PC Engine / TurboGrafx-16 (HuC6280 65C02-ext + MPR + Timer + 6-ch PSG)
//   .spc  - Super Nintendo SNES (SPC700 + S-DSP 8-ch BRR ADPCM + Gaussian + Echo FIR)
#pragma once
#include <stdint.h>
#include "fmt.h"

#define CON_SR              24000u
#define CON_BLK             32
#define CON_MAX_CALL_PAIRS  128     // 256 48 kHz samples (~5.3 ms/call, fits 100% in 256-sample HW audio_tap!)
#define CON_FILE_MAX        (4u * 1024u * 1024u)
#define CON_UNP_BASE        (0x10800000u) // upper SDRAM scratch for inflated GYM / ROM banks

enum {
  CON_NONE = 0,
  CON_GYM,
  CON_KSS,
  CON_NSF,
  CON_SAP,
  CON_GBS,
  CON_HES,
  CON_SPC,
  CON_S98,
  CON_AHX,
  CON_MDX,
  CON_SNDH,
  CON_FC,
  CON_BP,
  CON_TFMX,
  CON_SC68,
  CON_DAW
};

typedef struct {
  int  (*start)(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap);
  int  (*render)(int32_t *bl, int32_t *br, int n);
  void (*stop)(void);
  void (*get_info)(fmt_info_t *o);
  void (*get_vu)(uint8_t *vu, int max_ch);
  int  (*get_pos)(uint32_t *cur_s, uint32_t *tot_s);
  int  (*get_subsong)(int *cur0, int *total);
} con_backend_t;

// Shared 64 KB SRAM work buffer (only one console engine is active at a time)
extern uint8_t con_ram[65536 + 256];
// Optional 0-based subsong override (-1 = file default) used during con_subsong() re-init
extern int con_req_subsong;

extern const con_backend_t con_be_gym;
extern const con_backend_t con_be_kss;
extern const con_backend_t con_be_nsf;
extern const con_backend_t con_be_sap;
extern const con_backend_t con_be_gbs;
extern const con_backend_t con_be_hes;
extern const con_backend_t con_be_spc;
extern const con_backend_t con_be_s98;
extern const con_backend_t con_be_ahx;
extern const con_backend_t con_be_mdx;
extern const con_backend_t con_be_sndh;
extern const con_backend_t con_be_fc;
extern const con_backend_t con_be_bp;
extern const con_backend_t con_be_tfmx;
extern const con_backend_t con_be_sc68;
extern const con_backend_t con_be_daw;

// Public engine API (called from formats/console.c, fpga.c, player.c)
int  con_start(int kind, const play_src_t *src, uint32_t size, play_progress_t progress);
int  con_subsong(int delta, int *cur1, int *total);
void con_service(void);
int  con_active(void);
int  con_finished(void);
void con_stop(void);
int  con_pause(int on);
int  con_volume(void);
int  con_set_volume(int v);
const char *con_title(void);
const char *con_error(void);
int  con_position(uint32_t *cur, uint32_t *total);
void con_info(fmt_info_t *o);
void con_audio(fmt_audio_t *o);
int  con_inst_name(int idx1, char *dst, int cap);
int  con_chan_state(fmt_chan_state_t *out, int max_ch);
int  con_chan_scope(int ch, int16_t *out, int n);
