// Hardware General MIDI player (SMF .mid/.midi, RIFF .rmi, DMX .mus, Miles .xmi)
// Supports onboard SAM2695 (R_MIDI) and SoundFont 2 (.sf2) on 32-voice FPGA HW_MIXER.
#pragma once
#include <stdint.h>
#include "fmt.h"

int midi_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void midi_fpga_service(void);
int midi_fpga_active(void);
int midi_fpga_finished(void);
void midi_fpga_stop(void);
int midi_fpga_subsong(int delta, int *cur1, int *total);
const char *midi_fpga_error(void);
const char *midi_fpga_title(void);
int midi_fpga_position(uint32_t *cur, uint32_t *total);
void midi_fpga_info(fmt_info_t *o);
void midi_fpga_audio(fmt_audio_t *o);
int midi_fpga_get_volume(void);
int midi_fpga_set_volume(int v);
int midi_fpga_pause(int on);
int midi_fpga_inst_name(int idx1, char *dst, int cap);
int midi_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int midi_fpga_chan_scope(int ch, int16_t *dst, int n);
int midi_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);

// Synth backend selector: 0 = SAM2695, 1 = SF2 (HW_MIXER)
void midi_fpga_set_synth_mode(int sf2_en);
int  midi_fpga_get_synth_mode(void);
int  midi_fpga_using_sf2(void);
