// Hardware General MIDI (.mid/.midi/.rmi) player for Karabas Go onboard SAM2695 synth.
// Supports SMF Type 0 / Type 1 (up to 64 tracks) and RIFF-wrapped .rmi files.
// Uses a 2048-byte non-blocking TX ring paced to exact 31,250 baud (320 us/byte) so
// kg_midi_tx never overflows, supports full 24-bit SMF tempos (up to 16.77s/qn, e.g. AY->MIDI),
// and exports live 16-ch OCP telemetry + centered 64-row Track View (T)!
#include <string.h>
#include <stdint.h>
#include "midi_fpga.h"
#include "mmio.h"
#include "sound.h"
#include "audio.h"
#include "player_info.h"
#include "analysis.h"
#include "sf2_synth.h"

#define MIDI_MAX_TRACKS 64
#define MIDI_MAX_CH     16
#define MIDI_FILE_MAX   (2u * 1024u * 1024u) // below SF2_SDRAM_BASE (0x10200000)
#define MIDI_TX_Q_SIZE  2048u
#define MIDI_TX_Q_MASK  (MIDI_TX_Q_SIZE - 1u)
#define MIDI_BYTE_US    330u    // 31,250 baud = 320 us/byte (+10 us safety margin)

// Authentic General MIDI Level 1 instrument names (1..128)
static const char *const gm_names[128] = {
  "Acoustic Grand Piano", "Bright Acoustic Piano", "Electric Grand Piano", "Honky-tonk Piano",
  "Electric Piano 1", "Electric Piano 2", "Harpsichord", "Clavinet",
  "Celesta", "Glockenspiel", "Music Box", "Vibraphone",
  "Marimba", "Xylophone", "Tubular Bells", "Dulcimer",
  "Drawbar Organ", "Percussive Organ", "Rock Organ", "Church Organ",
  "Reed Organ", "Accordion", "Harmonica", "Tango Accordion",
  "Acoustic Guitar nylon", "Acoustic Guitar steel", "Electric Guitar jazz", "Electric Guitar clean",
  "Electric Guitar muted", "Overdriven Guitar", "Distortion Guitar", "Guitar Harmonics",
  "Acoustic Bass", "Electric Bass finger", "Electric Bass pick", "Fretless Bass",
  "Slap Bass 1", "Slap Bass 2", "Synth Bass 1", "Synth Bass 2",
  "Violin", "Viola", "Cello", "Contrabass",
  "Tremolo Strings", "Pizzicato Strings", "Orchestral Harp", "Timpani",
  "String Ensemble 1", "String Ensemble 2", "Synth Strings 1", "Synth Strings 2",
  "Choir Aahs", "Voice Oohs", "Synth Choir", "Orchestra Hit",
  "Trumpet", "Trombone", "Tuba", "Muted Trumpet",
  "French Horn", "Brass Section", "Synth Brass 1", "Synth Brass 2",
  "Soprano Sax", "Alto Sax", "Tenor Sax", "Baritone Sax",
  "Oboe", "English Horn", "Bassoon", "Clarinet",
  "Piccolo", "Flute", "Recorder", "Pan Flute",
  "Blown Bottle", "Shakuhachi", "Whistle", "Ocarina",
  "Lead 1 (square)", "Lead 2 (sawtooth)", "Lead 3 (calliope)", "Lead 4 (chiff)",
  "Lead 5 (charang)", "Lead 6 (voice)", "Lead 7 (fifths)", "Lead 8 (bass+lead)",
  "Pad 1 (new age)", "Pad 2 (warm)", "Pad 3 (polysynth)", "Pad 4 (choir)",
  "Pad 5 (bowed)", "Pad 6 (metallic)", "Pad 7 (halo)", "Pad 8 (sweep)",
  "FX 1 (rain)", "FX 2 (soundtrack)", "FX 3 (crystal)", "FX 4 (atmosphere)",
  "FX 5 (brightness)", "FX 6 (goblins)", "FX 7 (echoes)", "FX 8 (sci-fi)",
  "Sitar", "Banjo", "Shamisen", "Koto",
  "Kalimba", "Bagpipe", "Fiddle", "Shanai",
  "Tinkle Bell", "Agogo", "Steel Drums", "Woodblock",
  "Taiko Drum", "Melodic Tom", "Synth Drum", "Reverse Cymbal",
  "Guitar Fret Noise", "Breath Noise", "Seashore", "Bird Tweet",
  "Telephone Ring", "Helicopter", "Applause", "Gunshot"
};

typedef struct {
  const uint8_t *start;
  const uint8_t *end;
  const uint8_t *pos;
  uint32_t next_tick;
  uint8_t running_status;
  uint8_t done;
} midi_trk_t;

typedef struct {
  uint8_t prog;       // 0..127
  uint8_t vol;        // CC7: 0..127
  uint8_t expr;       // CC11: 0..127
  uint8_t pan;        // CC10: 0..127
  uint8_t mod;        // CC1: 0..127
  uint8_t notes_on;
  uint8_t last_note;
  uint8_t fx_kind;
  uint8_t vu;         // 0..255 decaying display VU
  int16_t bend;       // -8192..8191
} midi_ch_t;

static midi_trk_t M_trk[MIDI_MAX_TRACKS];
static int M_ntrk = 0;
static uint16_t M_div = 480;
static uint32_t M_tempo_us = 500000u;   // default 120 BPM (24-bit SMF: up to 16,777,215 us!)
static uint32_t M_init_tempo = 500000u; // first tempo seen in prescan (for Track View grid)
static uint32_t M_row_ticks = 120u;     // ticks per Track View row (~125 ms)
static uint32_t M_cur_tick = 0;
static uint32_t M_total_ticks = 0;
static uint32_t M_elapsed_ms = 0;
static uint32_t M_total_ms = 1000u;
static uint32_t M_last_us = 0;
static uint64_t M_tick_rem_us = 0;
static uint32_t M_ms_rem_us = 0;
static uint32_t M_file_size = 0;
static int M_active = 0;
static int M_ended = 0;
static int M_paused = 0;
static int M_vol = 64;
static int M_sf2_pref = 0;     // 0 = SAM2695, 1 = SF2 (HW_MIXER)
static int M_sf2_active = 0;   // 1 if current song is running on SF2 HW_MIXER
static uint32_t M_sf2_us = 0;  // 5 ms SF2 envelope tick timer
static uint32_t M_tail_ms = 0; // release tail countdown after all tracks end
static char M_err[48];
static char M_title[64];
static midi_ch_t M_ch[MIDI_MAX_CH];
static uint32_t M_decay_us = 0;
static uint32_t M_phase[MIDI_MAX_CH];
static uint32_t M_rng = 0x13579BDFu;
static int32_t  M_prev_noise = 0;

// 64-entry signed sine table (-127..+127) for pitch-accurate MIDI analyzer waveform synthesis
static const int8_t midi_sin64[64] = {
    0,  12,  25,  37,  49,  60,  71,  81,  90,  98, 106, 112, 117, 122, 125, 126,
  127, 126, 125, 122, 117, 112, 106,  98,  90,  81,  71,  60,  49,  37,  25,  12,
    0, -12, -25, -37, -49, -60, -71, -81, -90, -98,-106,-112,-117,-122,-125,-126,
 -127,-126,-125,-122,-117,-112,-106, -98, -90, -81, -71, -60, -49, -37, -25, -12
};

// Exact 32-bit phase increments at 48 kHz for MIDI notes 0..11 (C-1..B-1); shift left by octave
static const uint32_t midi_note_inc[12] = {
   731535u,  775034u,  821118u,  869943u,  921671u,  976475u,
  1034538u, 1096053u, 1161226u, 1230274u, 1303428u, 1380932u
};

static uint32_t midi_pitch_inc(uint8_t note) {
  int oct = note / 12;
  int semi = note % 12;
  if (oct > 9) oct = 9;
  return midi_note_inc[semi] << oct;
}

static void midi_clear_an_buf(void) {
  if (audio_tap_present()) {
    int n = audio_tap_count();
    while (n-- > 0) (void)audio_tap_read();
  }
  memset(an_buf, 0, sizeof(an_buf));
  memset(an_buf_l, 0, sizeof(an_buf_l));
  memset(an_buf_r, 0, sizeof(an_buf_r));
  an_wr = 0;
}

// Synthesize 256 live stereo samples into an_buf_l/r matching active MIDI notes, pan, volume & drums.
// Because SAM2695 analog audio enters PCM1808 ADC outside menu_soc's DAC tap, this drives
// OCP's stereo FFT, Waterfall, Master Oscilloscope, Phase Graph, and Wurfel live for MIDI!
static void midi_synth_analyzer(void) {
  if (!M_active || M_paused) {
    for (int i = 0; i < 256; i++) analysis_push(0, 0);
    return;
  }

  typedef struct {
    int ch;
    uint32_t inc;
    int32_t gl, gr;
    uint8_t drum; // 0=melodic, 1=kick, 2=snare/tom, 3=hat/cymbal
  } vox_t;
  vox_t act[MIDI_MAX_CH];
  int nact = 0;

  int mvol = M_vol > 0 ? M_vol : 1;
  for (int c = 0; c < MIDI_MAX_CH; c++) {
    int vu = M_ch[c].vu;
    if (vu <= 4) continue;
    int amp = (vu * mvol) >> 6; // 0..255
    if (amp <= 2) continue;
    int pan = M_ch[c].pan; // 0..127
    vox_t *v = &act[nact++];
    v->ch = c;
    v->gl = (amp * (160 - pan)) >> 7; // stereo L gain
    v->gr = (amp * (33 + pan)) >> 7;  // stereo R gain
    if (c == 9) {
      uint8_t dn = M_ch[c].last_note;
      if (dn <= 36) { v->drum = 1; v->inc = 6263494u; }      // ~70 Hz punchy kick
      else if (dn == 42 || dn == 44 || dn == 46 || dn == 49 || dn >= 51) {
        v->drum = 3; v->inc = 0;                             // bright hi-hat / cymbal
      } else {
        v->drum = 2; v->inc = 19684384u;                     // ~220 Hz snare/tom + noise
      }
    } else {
      v->drum = 0;
      v->inc = midi_pitch_inc(M_ch[c].last_note ? M_ch[c].last_note : 60);
    }
  }

  if (nact == 0) {
    for (int i = 0; i < 256; i++) analysis_push(0, 0);
    return;
  }

  uint32_t rng = M_rng;
  int32_t pn = M_prev_noise;
  for (int i = 0; i < 256; i++) {
    int32_t sl = 0, sr = 0;
    for (int k = 0; k < nact; k++) {
      int ch = act[k].ch;
      int32_t w;
      if (act[k].drum == 0) {
        uint32_t ph = M_phase[ch];
        M_phase[ch] = ph + act[k].inc;
        uint32_t idx = ph >> 26;
        // Rich 1st + 2nd + 3rd harmonic waveform for musical FFT & smooth scopes
        w = (int32_t)midi_sin64[idx]
          + ((int32_t)midi_sin64[(idx * 2u) & 63u] >> 1)
          + ((int32_t)midi_sin64[(idx * 3u) & 63u] >> 2);
      } else if (act[k].drum == 1) {
        uint32_t ph = M_phase[ch];
        M_phase[ch] = ph + act[k].inc;
        uint32_t idx = ph >> 26;
        w = (int32_t)midi_sin64[idx] + ((int32_t)midi_sin64[(idx * 2u) & 63u] >> 1);
      } else {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        int32_t n = (int32_t)(int8_t)(rng & 0xFFu);
        if (act[k].drum == 3) {
          w = n - pn; // high-pass noise for cymbals/hi-hats
        } else {
          uint32_t ph = M_phase[ch];
          M_phase[ch] = ph + act[k].inc;
          w = (int32_t)midi_sin64[ph >> 26] + (n >> 1);
        }
        pn = n;
      }
      sl += w * act[k].gl;
      sr += w * act[k].gr;
    }
    sl >>= 2;
    sr >>= 2;
    if (sl > 32767) sl = 32767; else if (sl < -32767) sl = -32767;
    if (sr > 32767) sr = 32767; else if (sr < -32767) sr = -32767;
    analysis_push((int16_t)sl, (int16_t)sr);
  }
  M_rng = rng;
  M_prev_noise = pn;
}

// ---- Paced 31,250 baud TX ring buffer (prevents overflowing kg_midi_tx UART FIFO!) ----
static uint8_t  sam_q[MIDI_TX_Q_SIZE];
static uint32_t sam_rd = 0, sam_wr = 0;
static uint32_t sam_next_tx_us = 0;

static void sam_q_reset(void) {
  sam_rd = sam_wr = 0;
  sam_next_tx_us = R_US;
}

static void sam_tx_pump(void) {
  uint32_t now = R_US;
  int burst = 0;
  while (sam_rd != sam_wr && (int32_t)(now - sam_next_tx_us) >= 0 && burst < 4) {
    if (R_MIDI & 1u) break; // menu_midi_mux FIFO momentarily full
    R_MIDI = sam_q[sam_rd & MIDI_TX_Q_MASK];
    sam_rd++;
    // Pace strictly at 330 us/byte so kg_midi_tx 31,250 baud UART never overflows
    if ((int32_t)(now - sam_next_tx_us) > 2000) sam_next_tx_us = now + MIDI_BYTE_US;
    else sam_next_tx_us += MIDI_BYTE_US;
    burst++;
  }
}

static void sam_enqueue(const uint8_t *msg, int len) {
  if (sam_wr - sam_rd + (uint32_t)len > MIDI_TX_Q_SIZE) {
    // Queue near full: pump a few bytes first
    sam_tx_pump();
    if (sam_wr - sam_rd + (uint32_t)len > MIDI_TX_Q_SIZE) return; // drop whole message cleanly rather than corrupting framing
  }
  for (int i = 0; i < len; i++) {
    sam_q[sam_wr & MIDI_TX_Q_MASK] = msg[i];
    sam_wr++;
  }
  sam_tx_pump();
}

// Synchronous paced send used only during init/stop/pause (never overflows UART!)
static void sam_send_sync(const uint8_t *msg, int len) {
  for (int i = 0; i < len; i++) {
    uint32_t t0 = R_US;
    while ((R_MIDI & 1u) && (uint32_t)(R_US - t0) < 5000u) { }
    R_MIDI = msg[i];
    uint32_t w0 = R_US;
    while ((uint32_t)(R_US - w0) < MIDI_BYTE_US) { }
  }
}

static void sam_master_volume(int vol64, int sync) {
  if (vol64 < 0) vol64 = 0;
  if (vol64 > 64) vol64 = 64;
  uint8_t v7 = (uint8_t)((vol64 * 127) / 64);
  uint8_t syx[8] = { 0xF0, 0x7F, 0x7F, 0x04, 0x01, 0x00, v7, 0xF7 };
  if (sync) sam_send_sync(syx, 8);
  else sam_enqueue(syx, 8);
}

static void sam_gm_reset(void) {
  sam_q_reset();
  // Send GM System On and wait 50 ms for SAM2695 DSP to complete reset before any Program Change!
  static const uint8_t gm_on[6] = { 0xF0, 0x7E, 0x7F, 0x09, 0x01, 0xF7 };
  sam_send_sync(gm_on, 6);
  uint32_t t0 = R_US;
  while ((uint32_t)(R_US - t0) < 50000u) { }
  sam_master_volume(M_vol, 1);
  sam_next_tx_us = R_US;
}

static void sam_all_notes_off(void) {
  sam_q_reset();
  for (int c = 0; c < MIDI_MAX_CH; c++) {
    uint8_t m1[3] = { (uint8_t)(0xB0 | c), 120, 0 }; // All Sound Off
    uint8_t m2[3] = { (uint8_t)(0xB0 | c), 123, 0 }; // All Notes Off
    sam_send_sync(m1, 3);
    sam_send_sync(m2, 3);
  }
  sam_next_tx_us = R_US;
}

static void midi_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(M_err) - 1; i++) M_err[i] = s[i];
  M_err[i] = 0;
}

static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t be32(const uint8_t *p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static uint32_t le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t read_vlq(const uint8_t **pp, const uint8_t *end) {
  uint32_t v = 0;
  for (int i = 0; i < 4 && *pp < end; i++) {
    uint8_t b = *(*pp)++;
    v = (v << 7) | (b & 0x7Fu);
    if (!(b & 0x80u)) break;
  }
  return v;
}

static void midi_reset_channels(void) {
  memset(M_ch, 0, sizeof(M_ch));
  for (int c = 0; c < MIDI_MAX_CH; c++) {
    M_ch[c].vol = 100;
    M_ch[c].expr = 127;
    M_ch[c].pan = 64;
  }
}

// Compute duration (ms), total ticks, initial tempo & title by dry-run scanning all tracks
static void midi_prescan(void) {
  midi_trk_t sc[MIDI_MAX_TRACKS];
  for (int i = 0; i < M_ntrk; i++) sc[i] = M_trk[i];

  uint32_t cur_tick = 0;
  uint32_t tempo = 500000u;
  uint64_t total_us = 0;
  int title_found = 0;
  int got_init_tempo = 0;
  M_init_tempo = 500000u;

  for (int iter = 0; iter < 500000; iter++) {
    int best = -1;
    uint32_t min_t = 0xFFFFFFFFu;
    for (int i = 0; i < M_ntrk; i++) {
      if (!sc[i].done && sc[i].next_tick < min_t) {
        min_t = sc[i].next_tick;
        best = i;
      }
    }
    if (best < 0) break;

    if (min_t > cur_tick) {
      uint32_t dt = min_t - cur_tick;
      total_us += ((uint64_t)dt * (uint64_t)tempo) / (uint64_t)M_div;
      cur_tick = min_t;
    }

    midi_trk_t *t = &sc[best];
    if (t->pos >= t->end) { t->done = 1; continue; }
    uint8_t st = *t->pos;
    if (st & 0x80u) {
      t->pos++;
      if (st < 0xF0u) t->running_status = st;
    } else {
      st = t->running_status;
      if (!st) { t->done = 1; continue; }
    }

    if (st == 0xFFu) {
      if (t->pos >= t->end) { t->done = 1; continue; }
      uint8_t meta = *t->pos++;
      uint32_t len = read_vlq(&t->pos, t->end);
      if (t->pos + len > t->end) { t->done = 1; continue; }
      if (meta == 0x2Fu) { t->done = 1; continue; }
      if (meta == 0x51u && len == 3) {
        // Full 24-bit SMF tempo (10,000 .. 16,777,215 us/qn — covers AY-to-MIDI 5.28s/qn!)
        uint32_t nt = ((uint32_t)t->pos[0] << 16) | ((uint32_t)t->pos[1] << 8) | t->pos[2];
        if (nt >= 10000u && nt <= 16777215u) {
          tempo = nt;
          if (!got_init_tempo) { M_init_tempo = nt; got_init_tempo = 1; }
        }
      } else if (meta == 0x03u && !title_found && len > 0) {
        int n = (int)len < (int)sizeof(M_title) - 1 ? (int)len : (int)sizeof(M_title) - 1;
        int out = 0;
        for (int k = 0; k < n; k++) {
          uint8_t c = t->pos[k];
          if (c >= 0x20 && c < 0x7F) M_title[out++] = (char)c;
        }
        while (out > 0 && M_title[out - 1] == ' ') out--;
        M_title[out] = 0;
        if (out > 0) title_found = 1;
      }
      t->pos += len;
    } else if (st == 0xF0u || st == 0xF7u) {
      uint32_t len = read_vlq(&t->pos, t->end);
      if (t->pos + len > t->end) { t->done = 1; continue; }
      t->pos += len;
    } else {
      uint8_t hi = st & 0xF0u;
      int dlen = (hi == 0xC0u || hi == 0xD0u) ? 1 : 2;
      if (t->pos + dlen > t->end) { t->done = 1; continue; }
      t->pos += dlen;
    }

    if (t->pos >= t->end) t->done = 1;
    else t->next_tick += read_vlq(&t->pos, t->end);
  }

  M_total_ticks = cur_tick > 0 ? cur_tick : 1;
  M_total_ms = (uint32_t)(total_us / 1000ull);
  if (M_total_ms < 1000u) M_total_ms = 1000u;

  // Choose Track View row spacing = ~125 ms per row (classic 120 BPM 16th-note tracker feel)
  uint32_t rt = (uint32_t)(((uint64_t)125000u * (uint64_t)M_div + (M_init_tempo >> 1)) / (uint64_t)M_init_tempo);
  M_row_ticks = rt >= 1u ? rt : 1u;
}

static void midi_dispatch_track(midi_trk_t *t) {
  if (t->pos >= t->end) { t->done = 1; return; }
  uint8_t st = *t->pos;
  if (st & 0x80u) {
    t->pos++;
    if (st < 0xF0u) t->running_status = st;
  } else {
    st = t->running_status;
    if (!st) { t->done = 1; return; }
  }

  if (st == 0xFFu) {
    if (t->pos >= t->end) { t->done = 1; return; }
    uint8_t meta = *t->pos++;
    uint32_t len = read_vlq(&t->pos, t->end);
    if (t->pos + len > t->end) { t->done = 1; return; }
    if (meta == 0x2Fu) { t->done = 1; return; }
    if (meta == 0x51u && len == 3) {
      uint32_t nt = ((uint32_t)t->pos[0] << 16) | ((uint32_t)t->pos[1] << 8) | t->pos[2];
      if (nt >= 10000u && nt <= 16777215u) M_tempo_us = nt;
    }
    t->pos += len;
  } else if (st == 0xF0u || st == 0xF7u) {
    uint32_t len = read_vlq(&t->pos, t->end);
    if (t->pos + len > t->end) { t->done = 1; return; }
    if (st == 0xF0u && len > 0 && len <= 32 && t->pos[len - 1] == 0xF7u) {
      if (!M_sf2_active) {
        uint8_t buf[33];
        buf[0] = 0xF0u;
        memcpy(buf + 1, t->pos, len);
        sam_enqueue(buf, (int)len + 1);
      }
    }
    t->pos += len;
  } else {
    uint8_t hi = st & 0xF0u;
    int ch = st & 0x0Fu;
    int dlen = (hi == 0xC0u || hi == 0xD0u) ? 1 : 2;
    if (t->pos + dlen > t->end) { t->done = 1; return; }
    uint8_t d0 = t->pos[0];
    uint8_t d1 = (dlen == 2) ? t->pos[1] : 0;
    t->pos += dlen;

    if (M_sf2_active) {
      sf2_midi_event(st, d0, d1);
    } else {
      uint8_t msg[3] = { st, d0, d1 };
      sam_enqueue(msg, dlen + 1);
    }

    midi_ch_t *mc = &M_ch[ch];
    if (hi == 0x90u && d1 > 0) {
      if (mc->notes_on < 32) mc->notes_on++;
      mc->last_note = d0;
      int eff_vol = ((int)d1 * (int)mc->vol) >> 7;
      uint8_t vu = (uint8_t)(eff_vol >= 127 ? 255 : eff_vol * 2);
      if (vu > mc->vu) mc->vu = vu;
      int ins_id = (ch == 9) ? 99 : (mc->prog < 98 ? mc->prog + 1 : 98);
      int note_ocp = d0 < 120 ? (int)d0 : 119;
      info_note(ch, note_ocp, ins_id, (eff_vol + 1) >> 1);
    } else if (hi == 0x80u || (hi == 0x90u && d1 == 0)) {
      if (mc->notes_on > 0) mc->notes_on--;
    } else if (hi == 0xC0u) {
      mc->prog = d0 & 0x7Fu;
    } else if (hi == 0xB0u) {
      if (d0 == 7) {
        uint8_t nv = d1 & 0x7Fu;
        mc->fx_kind = nv > mc->vol ? FMT_FX_VOLSL_UP : nv < mc->vol ? FMT_FX_VOLSL_DN : mc->fx_kind;
        mc->vol = nv;
      } else if (d0 == 11) {
        mc->expr = d1 & 0x7Fu;
      } else if (d0 == 10) {
        mc->pan = d1 & 0x7Fu;
        mc->fx_kind = FMT_FX_PAN;
      } else if (d0 == 1) {
        mc->mod = d1 & 0x7Fu;
        if (mc->mod > 8) mc->fx_kind = FMT_FX_VIBRATO;
      } else if (d0 == 120 || d0 == 123) {
        mc->notes_on = 0;
      }
    } else if (hi == 0xE0u) {
      int16_t b = (int16_t)(((int)(d1 & 0x7Fu) << 7) | (d0 & 0x7Fu)) - 8192;
      mc->bend = b;
      if (b > 256) mc->fx_kind = FMT_FX_PORTA_UP;
      else if (b < -256) mc->fx_kind = FMT_FX_PORTA_DN;
      else mc->fx_kind = FMT_FX_NONE;
    }
  }

  if (t->pos >= t->end) t->done = 1;
  else t->next_tick += read_vlq(&t->pos, t->end);
}

void midi_fpga_stop(void) {
  if (M_sf2_active) {
    sf2_hw_stop();
    M_sf2_active = 0;
  } else if (M_active) {
    sam_all_notes_off();
  }
  sam_q_reset();
  M_active = 0;
  M_ended = 0;
  M_paused = 0;
  M_ntrk = 0;
  M_tail_ms = 0;
  midi_reset_channels();
  memset(M_phase, 0, sizeof(M_phase));
  midi_clear_an_buf();
}

int midi_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  midi_fpga_stop();
  if (!src || size < 14) { midi_set_err("MIDI: file too small"); return -1; }
  if (size > MIDI_FILE_MAX) { midi_set_err("MIDI: over 2 MB"); return -1; }

  const uint8_t *buf = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { midi_set_err("MIDI: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        midi_set_err("MIDI: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    buf = dst;
  } else {
    buf = src->mem;
  }

  // Unwrap RIFF .RMI container if present
  const uint8_t *p = buf;
  uint32_t rem = size;
  if (rem >= 20 && memcmp(p, "RIFF", 4) == 0 && memcmp(p + 8, "RMID", 4) == 0) {
    uint32_t pos = 12;
    int found = 0;
    while (pos + 8 <= rem) {
      uint32_t clen = le32(p + pos + 4);
      if (memcmp(p + pos, "data", 4) == 0 && pos + 8 + clen <= rem) {
        p = p + pos + 8;
        rem = clen;
        found = 1;
        break;
      }
      pos += 8 + ((clen + 1u) & ~1u);
    }
    if (!found) { midi_set_err("RMI: no data chunk"); return -1; }
  }

  if (rem < 14 || memcmp(p, "MThd", 4) != 0) {
    midi_set_err("MIDI: bad MThd header");
    return -1;
  }
  uint32_t hdr_len = be32(p + 4);
  if (hdr_len < 6 || 8 + hdr_len > rem) {
    midi_set_err("MIDI: bad header size");
    return -1;
  }
  uint16_t ntrks = be16(p + 10);
  uint16_t div = be16(p + 12);
  if (div & 0x8000u) {
    int fps = -(int8_t)(div >> 8);
    int tpf = div & 0xFF;
    M_div = (uint16_t)(fps * tpf > 0 ? fps * tpf : 480);
  } else {
    M_div = div > 0 ? div : 480;
  }

  uint32_t off = 8 + hdr_len;
  M_ntrk = 0;
  for (int i = 0; i < (int)ntrks && off + 8 <= rem; i++) {
    uint32_t clen = be32(p + off + 4);
    if (off + 8 + clen > rem) clen = rem - (off + 8);
    if (memcmp(p + off, "MTrk", 4) == 0 && M_ntrk < MIDI_MAX_TRACKS) {
      midi_trk_t *t = &M_trk[M_ntrk++];
      t->start = p + off + 8;
      t->end = t->start + clen;
      t->pos = t->start;
      t->running_status = 0;
      t->done = (clen == 0);
      t->next_tick = t->done ? 0 : read_vlq(&t->pos, t->end);
    }
    off += 8 + clen;
  }
  if (M_ntrk == 0) { midi_set_err("MIDI: no tracks"); return -1; }

  M_title[0] = 0;
  M_file_size = size;
  M_tempo_us = 500000u;
  M_cur_tick = 0;
  M_elapsed_ms = 0;
  M_tick_rem_us = 0;
  M_ms_rem_us = 0;
  midi_reset_channels();
  memset(M_phase, 0, sizeof(M_phase));
  info_begin();
  midi_clear_an_buf();
  midi_prescan();

  M_sf2_active = 0;
  if (M_sf2_pref && sf2_has_path()) {
    if (sf2_ensure_loaded(progress) == 0) {
      M_sf2_active = 1;
      sf2_hw_start(M_vol);
    }
  }
  if (!M_sf2_active) {
    sam_gm_reset();
  }

  // Dispatch tick 0 setup events (tempo, program changes, pan, volume) immediately
  for (int s = 0; s < 256; s++) {
    int best = -1;
    for (int i = 0; i < M_ntrk; i++) {
      if (!M_trk[i].done && M_trk[i].next_tick == 0) { best = i; break; }
    }
    if (best < 0) break;
    midi_dispatch_track(&M_trk[best]);
  }
  if (M_sf2_active) sf2_tick_5ms();

  M_last_us = R_US;
  M_decay_us = M_last_us;
  M_sf2_us = M_last_us;
  M_tail_ms = 0;
  M_active = 1;
  M_ended = 0;
  M_paused = 0;
  M_err[0] = 0;
  return 0;
}

void midi_fpga_service(void) {
  if (!M_active || M_ended) return;
  if (!M_sf2_active) sam_tx_pump();
  uint32_t now = R_US;
  if (M_paused) {
    M_last_us = now;
    M_sf2_us = now;
    return;
  }

  uint32_t dt_us = now - M_last_us;
  if (dt_us > 100000u) dt_us = 100000u;
  M_last_us = now;

  // Advance elapsed time & MIDI ticks using exact 64-bit integer arithmetic
  M_tick_rem_us += (uint64_t)dt_us * (uint64_t)M_div;
  uint32_t add_ticks = (uint32_t)(M_tick_rem_us / (uint64_t)M_tempo_us);
  M_tick_rem_us %= (uint64_t)M_tempo_us;
  M_cur_tick += add_ticks;

  M_ms_rem_us += dt_us;
  if (M_ms_rem_us >= 1000u) {
    uint32_t dms = M_ms_rem_us / 1000u;
    M_elapsed_ms += dms;
    M_ms_rem_us %= 1000u;
    if (M_tail_ms > 0) M_tail_ms = (M_tail_ms > dms) ? (M_tail_ms - dms) : 0;
  }

  // Dispatch all events due at or before M_cur_tick
  int dispatched = 0;
  for (int safety = 0; safety < 256; safety++) {
    int best = -1;
    uint32_t min_t = M_cur_tick + 1u;
    for (int i = 0; i < M_ntrk; i++) {
      if (!M_trk[i].done && M_trk[i].next_tick < min_t) {
        min_t = M_trk[i].next_tick;
        best = i;
      }
    }
    if (best < 0) break;
    midi_dispatch_track(&M_trk[best]);
    dispatched++;
  }
  if (M_sf2_active) {
    int ticks = 0;
    while ((uint32_t)(now - M_sf2_us) >= 5000u && ticks < 8) {
      M_sf2_us += 5000u;
      sf2_tick_5ms();
      ticks++;
    }
    if (ticks == 0 && dispatched > 0) sf2_sync_hw();
  } else {
    sam_tx_pump();
  }

  // Smooth VU decay (~30 Hz)
  if ((uint32_t)(now - M_decay_us) >= 33000u) {
    M_decay_us = now;
    if (M_sf2_active) {
      uint8_t svu[16];
      sf2_get_channel_vu(svu);
      for (int c = 0; c < MIDI_MAX_CH; c++) {
        if (svu[c] > M_ch[c].vu) M_ch[c].vu = svu[c];
        else if (M_ch[c].vu > svu[c] + 12) M_ch[c].vu -= 12;
        else M_ch[c].vu = svu[c];
      }
    } else {
      for (int c = 0; c < MIDI_MAX_CH; c++) {
        uint8_t floor_v = M_ch[c].notes_on ? (uint8_t)((M_ch[c].vol * 2) / 3) : 0;
        if (M_ch[c].vu > floor_v + 10) M_ch[c].vu -= 10;
        else M_ch[c].vu = floor_v;
      }
    }
  }

  // Check if all tracks finished
  int any = 0;
  for (int i = 0; i < M_ntrk; i++) if (!M_trk[i].done) { any = 1; break; }
  if (!any) {
    if (M_sf2_active) {
      if (M_tail_ms == 0 && sf2_active_voices() > 0) {
        // Let final release tails ring out naturally up to 1.2s
        M_tail_ms = 1200u;
      }
      if (sf2_active_voices() == 0 || M_tail_ms <= 1u) {
        sf2_hw_stop();
        M_sf2_active = 0;
        M_ended = 1;
        M_active = 0;
      }
    } else if (sam_rd == sam_wr) {
      sam_all_notes_off();
      M_ended = 1;
      M_active = 0;
    }
  }
}

int midi_fpga_active(void) { return M_active; }
int midi_fpga_finished(void) { return M_ended; }
const char *midi_fpga_error(void) { return M_err; }
const char *midi_fpga_title(void) { return M_title; }

int midi_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!M_active) return 0;
  if (cur) *cur = M_elapsed_ms / 1000u;
  if (total) *total = M_total_ms / 1000u;
  return 2;
}

void midi_fpga_info(fmt_info_t *o) {
  uint32_t rt = M_row_ticks ? M_row_ticks : 1u;
  uint32_t abs_row = M_cur_tick / rt;
  uint32_t total_pats = (M_total_ticks / rt) / 64u + 1u;
  o->channels = MIDI_MAX_CH;
  o->samples = 99;
  o->order = (int)(abs_row / 64u);
  o->pattern = (int)(abs_row / 64u);
  o->row = (int)(abs_row & 63u);
  o->song_len = (int)(total_pats > 255u ? 255u : total_pats);
  o->speed = 6;
  o->bpm = M_tempo_us ? (int)(60000000u / M_tempo_us) : 120;
  if (o->bpm < 1) o->bpm = 1;
  o->size = M_file_size;
}

void midi_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  int32_t sum_l = 0, sum_r = 0;
  memset(o->vu, 0, sizeof(o->vu));
  for (int c = 0; c < MIDI_MAX_CH; c++) {
    o->vu[c] = M_ch[c].vu;
    info_channel(c, M_ch[c].vu);
    int p = M_ch[c].pan * 2;
    sum_l += ((int32_t)M_ch[c].vu * (255 - p)) >> 2;
    sum_r += ((int32_t)M_ch[c].vu * p) >> 2;
  }
  if (sum_l > 28000) sum_l = 28000;
  if (sum_r > 28000) sum_r = 28000;
  o->level_l = sum_l;
  o->level_r = sum_r;
  if (M_sf2_active) {
    uint32_t lv = MIX_LEVEL;
    int32_t pl = (int32_t)(lv & 0xFFFFu);
    int32_t pr = (int32_t)((lv >> 16) & 0xFFFFu);
    o->peak_l = pl ? pl : sum_l;
    o->peak_r = pr ? pr : sum_r;
  } else {
    o->peak_l = sum_l;
    o->peak_r = sum_r;
  }
  midi_synth_analyzer();
  analysis_bands(o->bands, FMT_BANDS);
  o->volume = M_vol;
  o->paused = M_paused;
}

int midi_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!M_active || M_paused || ch < 0 || ch >= MIDI_MAX_CH || !dst || n <= 0) return 0;
  int vu = M_ch[ch].vu;
  if (vu <= 4) return 0;
  int gain = (vu * (M_vol > 0 ? M_vol : 1)) >> 6; // 0..255
  if (gain <= 2) return 0;
  uint32_t ph = M_phase[ch];
  if (ch == 9) {
    uint8_t dn = M_ch[ch].last_note;
    uint32_t inc = dn <= 36 ? 6263494u : 19684384u;
    uint32_t rng = M_rng ^ (uint32_t)(ch * 0x9E3779B9u);
    for (int i = 0; i < n; i++) {
      int32_t w;
      if (dn <= 36) {
        w = midi_sin64[ph >> 26];
        ph += inc;
      } else {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        w = (int32_t)(int8_t)(rng & 0xFFu);
      }
      int32_t s = (w * gain) >> 1;
      if (s > 32767) s = 32767; else if (s < -32767) s = -32767;
      dst[i] = (int16_t)s;
    }
  } else {
    uint32_t inc = midi_pitch_inc(M_ch[ch].last_note ? M_ch[ch].last_note : 60);
    for (int i = 0; i < n; i++) {
      uint32_t idx = ph >> 26;
      int32_t w = (int32_t)midi_sin64[idx]
                + ((int32_t)midi_sin64[(idx * 2u) & 63u] >> 1)
                + ((int32_t)midi_sin64[(idx * 3u) & 63u] >> 2);
      ph += inc;
      int32_t s = (w * gain) >> 1;
      if (s > 32767) s = 32767; else if (s < -32767) s = -32767;
      dst[i] = (int16_t)s;
    }
  }
  return n;
}

int midi_fpga_get_volume(void) { return M_vol; }
int midi_fpga_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  M_vol = v;
  if (M_active) {
    if (M_sf2_active) sf2_set_master_volume(M_vol);
    else sam_master_volume(M_vol, 0);
  }
  return M_vol;
}

int midi_fpga_pause(int on) {
  if (on < 0) M_paused = !M_paused;
  else M_paused = on ? 1 : 0;
  if (M_active) {
    if (M_sf2_active) sf2_hw_pause(M_paused);
    else if (M_paused) sam_all_notes_off();
  }
  M_last_us = R_US;
  M_sf2_us = M_last_us;
  return M_paused;
}

int midi_fpga_inst_name(int idx1, char *dst, int cap) {
  if (!dst || cap <= 0) return 0;
  if (M_sf2_active && sf2_is_loaded()) {
    int bank = (idx1 == 99) ? 128 : 0;
    int prog = (idx1 == 99) ? 0 : (idx1 - 1);
    if (prog >= 0 && prog < 128 && sf2_inst_name(bank, prog, dst, cap) > 0) return (int)strlen(dst);
  }
  const char *s = "";
  if (idx1 == 99) s = "GM Drum Kit (Ch 10)";
  else if (idx1 >= 1 && idx1 <= 128) s = gm_names[idx1 - 1];
  int i = 0;
  for (; s[i] && i < cap - 1; i++) dst[i] = s[i];
  dst[i] = 0;
  return i;
}

void midi_fpga_set_synth_mode(int sf2_en) {
  int want = sf2_en ? 1 : 0;
  M_sf2_pref = want;
  if (!M_active) return;
  if (want && !M_sf2_active) {
    if (sf2_ensure_loaded(NULL) == 0) {
      sam_all_notes_off();
      M_sf2_active = 1;
      sf2_hw_start(M_vol);
      for (int c = 0; c < MIDI_MAX_CH; c++) {
        sf2_midi_event((uint8_t)(0xC0 | c), M_ch[c].prog, 0);
        sf2_midi_event((uint8_t)(0xB0 | c), 7, M_ch[c].vol);
        sf2_midi_event((uint8_t)(0xB0 | c), 11, M_ch[c].expr);
        sf2_midi_event((uint8_t)(0xB0 | c), 10, M_ch[c].pan);
      }
      M_sf2_us = R_US;
    }
  } else if (!want && M_sf2_active) {
    sf2_hw_stop();
    M_sf2_active = 0;
    sam_gm_reset();
    for (int c = 0; c < MIDI_MAX_CH; c++) {
      uint8_t m0[2] = { (uint8_t)(0xC0 | c), M_ch[c].prog };
      uint8_t m1[3] = { (uint8_t)(0xB0 | c), 7, M_ch[c].vol };
      uint8_t m2[3] = { (uint8_t)(0xB0 | c), 10, M_ch[c].pan };
      sam_enqueue(m0, 2); sam_enqueue(m1, 3); sam_enqueue(m2, 3);
    }
  }
}

int midi_fpga_get_synth_mode(void) { return M_sf2_pref; }
int midi_fpga_using_sf2(void)      { return M_sf2_active; }

int midi_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!M_active) return 0;
  int n = MIDI_MAX_CH < max_ch ? MIDI_MAX_CH : max_ch;
  for (int i = 0; i < n; i++) {
    const midi_ch_t *mc = &M_ch[i];
    out[i].active = (uint8_t)(mc->notes_on > 0 || mc->vu > 8);
    out[i].pan = (uint8_t)(mc->pan * 2 > 255 ? 255 : mc->pan * 2);
    out[i].vol = (uint8_t)((mc->vol + 1) >> 1);
    out[i].ins = (uint8_t)(i == 9 ? 99 : (mc->prog < 98 ? mc->prog + 1 : 98));
    out[i].fx_kind = mc->fx_kind;
    out[i].eff = 0;
    out[i].par = 0;
    out[i].pad = 0;
  }
  return n;
}

// Quantize the current 64-row MIDI pattern into tracker cells for centered OCP Track View (T)!
int midi_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!M_active || M_ntrk <= 0) return 0;
  int rows = 64 < max_rows ? 64 : max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));

  uint32_t rt = M_row_ticks ? M_row_ticks : 1u;
  uint32_t cur_pat = (M_cur_tick / rt) / 64u;
  uint32_t tick_lo = cur_pat * 64u * rt;
  uint32_t tick_hi = tick_lo + (uint32_t)rows * rt;

  uint8_t prog[MIDI_MAX_CH];
  memset(prog, 0, sizeof(prog));

  for (int ti = 0; ti < M_ntrk; ti++) {
    sam_tx_pump();
    const uint8_t *p = M_trk[ti].start;
    const uint8_t *end = M_trk[ti].end;
    uint32_t tick = 0;
    uint8_t rs = 0;
    if (p >= end) continue;
    tick = read_vlq(&p, end);
    while (p < end && tick < tick_hi) {
      uint8_t st = *p;
      if (st & 0x80u) {
        p++;
        if (st < 0xF0u) rs = st;
      } else {
        st = rs;
        if (!st) break;
      }

      if (st == 0xFFu) {
        if (p >= end) break;
        uint8_t meta = *p++;
        uint32_t len = read_vlq(&p, end);
        if (p + len > end) break;
        if (meta == 0x2Fu) break;
        p += len;
      } else if (st == 0xF0u || st == 0xF7u) {
        uint32_t len = read_vlq(&p, end);
        if (p + len > end) break;
        p += len;
      } else {
        uint8_t hi = st & 0xF0u;
        int ch = st & 0x0Fu;
        int dlen = (hi == 0xC0u || hi == 0xD0u) ? 1 : 2;
        if (p + dlen > end) break;
        uint8_t d0 = p[0];
        uint8_t d1 = (dlen == 2) ? p[1] : 0;
        p += dlen;

        if (hi == 0xC0u) {
          prog[ch] = d0 & 0x7Fu;
        }
        if (tick >= tick_lo && ch >= ch_off && ch < ch_off + max_ch) {
          int r = (int)((tick - tick_lo) / rt);
          if (r >= 0 && r < rows) {
            fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
            if (hi == 0x90u && d1 > 0) {
              int n = d0 < 120 ? (int)d0 + 1 : 120;
              o->note = (uint8_t)n;
              o->ins = (uint8_t)(ch == 9 ? 99 : (prog[ch] < 98 ? prog[ch] + 1 : 98));
              o->vol = (uint8_t)(((d1 + 1) >> 1) + 1);
            } else if (hi == 0xE0u && o->eff == 0) {
              o->eff = 'E';
              o->par = d1;
            } else if (hi == 0xB0u && o->eff == 0) {
              if (d0 == 10) { o->eff = 'P'; o->par = d1; }
              else if (d0 == 7) { o->eff = 'V'; o->par = d1; }
            }
          }
        }
      }
      if (p < end) tick += read_vlq(&p, end);
    }
  }
  return rows;
}
