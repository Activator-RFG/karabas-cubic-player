// The stereo audio FIFO of menu_soc (0x70 / 0x74): the FPGA mixer writes 48 kHz samples; the
// top takes them to the DAC and HDMI.
#pragma once
#include <stdint.h>

#define AUDIO_CAP 8192

int audio_free(void);                     // the free entries of the FIFO
void audio_write(int16_t l, int16_t r);   // one sample (left, right)
void audio_note_written(int n);          // count samples produced by the RTL AY pair
int audio_rate_test(void);                // measure the real drain rate (Hz), -1 on a timeout
uint32_t audio_written(void);             // samples written since the start (for the MIX diagnostic)
int audio_rate(void);                     // the measured drain rate (48000 if the test failed)
uint16_t audio_drop(void);
int      audio_tap_present(void); // 1 when bitstream has the DAC tap (0x11c magic)
int      audio_tap_count(void);   // the output tap: frames waiting (0 when absent)
uint32_t audio_tap_read(void);    // { L, R } of the next frame
void     audio_tap_drain(void);   // push the waiting frames into the analyzer                // writes attempted while the FIFO was full
uint16_t audio_under(void);               // audio ticks with an empty FIFO
void audio_reset_stats(void);
void audio_hw_mixer_reset(void);          // soft-reset the TDM mixer (0xF0 bit 1)
int  audio_hw_mixer_enabled(void);        // 1=HW FPGA tracker mixer (default), 0=SW CPU mixer
void audio_set_hw_mixer(int on);
