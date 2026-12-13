// SoundFont 2 (.sf2) 32-voice hardware wavetable synthesizer on Karabas Go FPGA HW_MIXER.
// Pure 32/64-bit integer arithmetic (zero floats), zero heap allocations, 24 MB SDRAM bank window.
#pragma once
#include <stdint.h>
#include "fmt.h"

#define SF2_SDRAM_BASE (0x10000000u + 0x00200000u) // 0x10200000: above 2 MB MIDI file buffer
#define SF2_SDRAM_END  (0x10000000u + 0x01A00000u) // 0x11A00000: below 2 MB OPL4 ROM cache
#define SF2_MAX_BYTES  (23u * 1024u * 1024u)       // up to 23 MB .sf2 (+ >=1 MB meta/decimation)
#define SF2_VOICES     32

// Bank management (cached in SDRAM across MIDI tracks; auto-reloads if SDRAM was reused)
void sf2_set_saved_path(const char *path);
int  sf2_load_file(const char *path, play_progress_t progress);
int  sf2_parse_sdram(uint32_t file_size);
int  sf2_ensure_loaded(play_progress_t progress);
int  sf2_is_loaded(void);
int  sf2_has_path(void);

const char *sf2_bank_path(void);
const char *sf2_bank_name(void);
uint32_t    sf2_bank_size(void);
int         sf2_preset_count(void);
int         sf2_sample_count(void);
int         sf2_decim_count(void);
int         sf2_active_voices(void);
const char *sf2_error(void);

// Hardware mixer lifecycle & real-time MIDI playback
void sf2_hw_start(int master_vol64);
void sf2_hw_stop(void);
void sf2_hw_pause(int paused);
void sf2_set_master_volume(int vol64);
void sf2_midi_event(uint8_t status, uint8_t d0, uint8_t d1);
void sf2_sync_hw(void);
void sf2_tick_5ms(void);
void sf2_get_channel_vu(uint8_t vu16[16]);
int  sf2_inst_name(int bank, int prog, char *dst, int cap);
