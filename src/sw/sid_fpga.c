// PSID/RSID parser and replayer: runs 6502 code, writes to SID registers via MMIO
#include <string.h>
#include <stdlib.h>
#include "sid_fpga.h"
#include "sid_cpu.h"
#ifdef HOST
#include <stdio.h>
#endif
#include "mmio.h"
#include "audio.h"
#include "mixer.h"
#include "analysis.h"
#include "fmt.h"

typedef struct {
  uint8_t magic[4];
  uint16_t version;
  uint16_t data_offset;
  uint16_t load_addr;
  uint16_t init_addr;
  uint16_t play_addr;
  uint16_t songs;
  uint16_t start_song;
  uint32_t speed;
  char title[32];
  char author[32];
  char released[32];
  uint16_t flags;
  uint8_t startpage;
  uint8_t pagesize;
  uint8_t reserved[2];
} psid_hdr_t;

/* A SID has no length: if it does not loop exactly, assume this listening time. */
#define SID_FALLBACK_LEN 180u

#define SID_OUT_CHUNK 256
#define SID_OUT_MAX   512

typedef struct {
  const uint8_t *data;
  uint32_t size;
  m6502_t *cpu;
  uint16_t init_addr;
  uint16_t play_addr;
  uint16_t songs;
  uint16_t cur_song;
  uint16_t speed;
  uint16_t flags;
  
  int active, finished, paused;
  int rsid;
  uint32_t irq_acc;
  char err[48];
  int vol;
  int32_t last_l, last_r, peak_l, peak_r;
  uint32_t last_tap;
  uint8_t vu[FMT_CHANNELS];
  uint8_t gate[3];
  uint8_t ad[3], sr[3];
  uint8_t env_state[3];       /* 0 off, 1 attack, 2 decay, 3 sustain, 4 release */
  uint32_t env[3];
  uint32_t sample_acc;
  uint32_t samples_per_tick;
  int hz;
  uint32_t last_us;
  uint64_t time_acc;
  uint32_t sid_regs_written;
  uint32_t play_calls;
  char title[32];
  char warn[48];
  uint32_t vol_writes;
  /* loop detection: the tune is a 6502 program that normally loops forever */
  uint8_t shadow[25];
  uint32_t tick, tick_writes, tick_hash, loop_ticks, loop_end_tick, start_us;
  int loop_found;
  uint32_t ring[8192];
  uint32_t wrbits[8192 / 32];
  uint32_t map_hash[4096], map_tick[4096];
} sid_state_t;

extern uint8_t shared_arena2[];
#define sid (*(sid_state_t *)(void *)shared_arena2)
static void sid_hw_on(void);
static int16_t sid_out[SID_OUT_CHUNK * 2];
static int sid_service_active;

static void sid_set_warn(const char *w) {
  int i = 0;
  for (; w && w[i] && i < (int) sizeof(sid.warn) - 1; i++) sid.warn[i] = w[i];
  sid.warn[i] = 0;
}

static int sid_req_song = -1;

static void sid_error(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(sid.err) - 1; i++) sid.err[i] = s[i];
  sid.err[i] = 0;
}

static uint16_t rd16be(const uint8_t *p) {
  return (p[0] << 8) | p[1];
}

static uint32_t rd32be(const uint8_t *p) {
  return (p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3];
}

#ifdef HOST
void sid_host_reg_write(uint32_t reg, uint32_t val);
#endif

static void sid_wr(uint32_t reg, uint32_t val) {
#ifdef HOST
  sid_host_reg_write(reg, val);
#endif
  MMIO(0xc8) = ((reg & 0x1f) << 8) | (val & 0xff);
  sid.sid_regs_written++;
}

static void sid_tick_update(void) {
  /* Hash exactly what the tune wrote during this tick: the register state alone repeats
   * at musical phrases, but an identical write stream over a whole window means a loop. */
  uint32_t h = sid.tick_hash;
  uint32_t t = sid.tick++;
  sid.ring[t & 8191] = h;
  if (sid.tick_writes) sid.wrbits[(t >> 5) & 255] |= 1u << (t & 31);
  else sid.wrbits[(t >> 5) & 255] &= ~(1u << (t & 31));
  sid.tick_writes = 0;
  sid.tick_hash = 2166136261u;

  int slot = (int) ((h ^ (h >> 16)) & 4095);
  uint32_t prev = sid.map_tick[slot];
  if (sid.map_hash[slot] == h && prev < t && !sid.loop_found) {
    uint32_t d = t - prev;
    if (d >= 100 && d <= 8191) {
      int ok = 1, writes = 0;
      for (int k = 0; k < 64; k++) {
        uint32_t a = (t - k) & 8191, b = (prev - k) & 8191;
        if (sid.ring[a] != sid.ring[b]) { ok = 0; break; }
        writes += (int) ((sid.wrbits[(a >> 5) & 255] >> (a & 31)) & 1);
      }
      if (ok && writes >= 8 && d >= 200) {
        /* A repeated 64-tick run can be a phrase, not the loop: require the whole
         * period to match, tick hash by tick hash. */
        int full = 1;
        for (uint32_t k = 0; k < d; k++)
          if (sid.ring[(t - k) & 8191] != sid.ring[(prev - k) & 8191]) { full = 0; break; }
        if (!full) goto no_loop;
        sid.loop_found = 1;
        sid.loop_ticks = d;
        sid.loop_end_tick = t + d;      /* one more full loop, then the track is done */
#ifdef HOST
        fprintf(stderr, "[sid] loop detected: %u ticks\n", d);
#endif
      }
    }
  }
no_loop:
  sid.map_hash[slot] = h;
  sid.map_tick[slot] = t;
}

/* The FPGA does not expose the voices, so the channel meters follow a model of the
 * ADSR envelope built from the registers the tune writes (a level, not just the gate). */
static uint32_t sid_env_step(uint8_t nibble) {
  static const uint16_t ms[16] = { 2, 8, 16, 24, 38, 56, 68, 80,
                                   100, 250, 500, 800, 1000, 3000, 5000, 8000 };
  uint32_t t = ms[nibble & 15];
  uint32_t hz = sid.hz > 0 ? (uint32_t) sid.hz : 50u;
  return (65535u * 1000u) / (t * hz);
}

static void sid_env_tick(void) {
  for (int v = 0; v < 3; v++) {
    uint32_t sus = (uint32_t) (sid.sr[v] >> 4) * 4369u;   /* 0..65535 */
    uint32_t atk = sid_env_step(sid.ad[v] >> 4);
    uint32_t dec = sid_env_step(sid.ad[v] & 15);
    uint32_t rel = sid_env_step(sid.sr[v] & 15);
    switch (sid.env_state[v]) {
      case 1:
        sid.env[v] += atk;
        if (sid.env[v] >= 65535u) { sid.env[v] = 65535u; sid.env_state[v] = 2; }
        break;
      case 2:
        if (sid.env[v] > sus + dec) sid.env[v] -= dec;
        else { sid.env[v] = sus; sid.env_state[v] = 3; }
        break;
      case 3:
        sid.env[v] = sus;
        break;
      case 4:
        if (sid.env[v] > rel) sid.env[v] -= rel;
        else { sid.env[v] = 0; sid.env_state[v] = 0; }
        break;
      default:
        sid.env[v] = 0;
        break;
    }
  }
}

static void sid_io_write(uint16_t addr, uint8_t val) {
  uint32_t r = addr - 0xd400;
  if (r < 25) sid.shadow[r] = val;
  sid.tick_writes++;
  sid.tick_hash = (sid.tick_hash ^ ((r << 8) | (uint32_t) val)) * 16777619u;
  if (r == 0x18) sid.vol_writes++;
  if (r == 0x04 || r == 0x0b || r == 0x12) {
    int v = (r == 0x04) ? 0 : (r == 0x0b) ? 1 : 2;
    if ((val & 1) && !sid.gate[v]) { sid.env_state[v] = 1; sid.env[v] = 0; }
    else if (!(val & 1) && sid.gate[v]) sid.env_state[v] = 4;
    sid.gate[v] = val & 1;
  } else if (r == 0x05 || r == 0x0c || r == 0x13) {
    sid.ad[(r == 0x05) ? 0 : (r == 0x0c) ? 1 : 2] = val;
  } else if (r == 0x06 || r == 0x0d || r == 0x14) {
    sid.sr[(r == 0x06) ? 0 : (r == 0x0d) ? 1 : 2] = val;
  }
  sid_wr(r, val);
}

static uint8_t sid_io_read(uint16_t addr) {
  uint32_t r = addr - 0xd400;
  if (r == 0x1b) {                 /* OSC3: a random byte, as the noise source */
    static uint32_t lfsr = 0x1d872b41u;
    uint32_t bit = ((lfsr >> 22) ^ (lfsr >> 17) ^ lfsr) & 1u;
    lfsr = (lfsr << 1) | bit;
    return (uint8_t) (lfsr >> 8);
  }
  if (r == 0x1c)                   /* ENV3: crude gate-derived envelope */
    return sid.gate[2] ? 0xff : 0x00;
  return 0;
}

int sid_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  (void)progress;
  
  if (size < 0x76) {
    sid_error("file too short");
    return -1;
  }

  const uint8_t *data;
  if (src->f) {
    uint8_t *buf = (uint8_t *) SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *) src, off, buf + off, n, &got) != 0 || got == 0) {
        sid_error("read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    data = buf;
  } else {
    data = src->mem;
  }

  /* The PSID header is read at its fixed offsets: relying on a struct layout broke
   * on the compiler's padding (sizeof became 0x7d and the image loaded shifted). */
  uint16_t version    = rd16be(data + 0x04);
  uint16_t data_off   = rd16be(data + 0x06);
  uint16_t load_field = rd16be(data + 0x08);
  uint16_t init_addr  = rd16be(data + 0x0a);
  uint16_t play_addr  = rd16be(data + 0x0c);
  uint16_t songs      = rd16be(data + 0x0e);
  uint16_t start_song = rd16be(data + 0x10);
  uint32_t speed      = rd32be(data + 0x12);
  uint16_t flags      = (version >= 2 && size >= 0x78) ? rd16be(data + 0x76) : 0;

  if (start_song < 1) start_song = 1;
  if (sid_req_song >= 1 && sid_req_song <= (int)(songs ? songs : 1)) start_song = (uint16_t)sid_req_song;
  sid.cur_song = start_song;
  if (version < 1 || version > 4) {
    sid_error("unsupported PSID version");
    return -1;
  }

  uint32_t offset = data_off ? data_off : (version == 1 ? 0x76 : 0x7c);
  if (offset < 0x76) offset = 0x76;
  if (offset >= size) {
    sid_error("data offset out of range");
    return -1;
  }

  if (!sid.cpu) {
    sid.cpu = m6502_new();
    if (sid.cpu) { sid.cpu->io_write = sid_io_write; sid.cpu->io_read = sid_io_read; }
    if (!sid.cpu) {
      sid_error("malloc failed");
      return -1;
    }
  }

  m6502_reset(sid.cpu);
  memset(sid.cpu->mem, 0, 65536);

  int is_rsid = (data[0] == 'R' && data[1] == 'S' && data[2] == 'I' && data[3] == 'D');
  int has_load = (load_field == 0);
  uint16_t load_addr = load_field;
  if (has_load) {
    if (offset + 2 > size) {
      sid_error("truncated load address");
      return -1;
    }
    load_addr = (data[offset + 1] << 8) | data[offset];
  }

  const uint8_t *img = data + offset + (has_load ? 2 : 0);
  if ((uint32_t) (img - data) > size) {
    sid_error("truncated image");
    return -1;
  }
  uint32_t img_len = size - (uint32_t)(img - data);
  if ((uint64_t) load_addr + img_len > 65536u) img_len = 65536u - load_addr;

  memcpy(sid.cpu->mem + load_addr, img, img_len);
  memcpy(sid.title, data + 0x16, 31);
  sid.title[31] = 0;

#ifdef HOST
  fprintf(stderr, "[sid] has_load=%d img0=%02x %02x load=%04x\n", has_load, data[offset], data[offset+1], load_addr);
  fprintf(stderr, "[sid] v=%d off=%04x load=%04x init=%04x play=%04x songs=%d start=%d speed=%08x\n",
          version, data_off, load_addr, init_addr, play_addr,
          songs, start_song, (unsigned) speed);
  fprintf(stderr, "[sid] code at init: %02x %02x %02x %02x %02x %02x\n",
          sid.cpu->mem[init_addr], sid.cpu->mem[init_addr+1], sid.cpu->mem[init_addr+2],
          sid.cpu->mem[init_addr+3], sid.cpu->mem[init_addr+4], sid.cpu->mem[init_addr+5]);
#endif
  sid.init_addr = init_addr;
  sid.play_addr = play_addr;
  sid.songs = songs ? songs : 1;
  sid.speed = speed;
  sid.flags = flags;
  sid.rsid = is_rsid;
  sid.irq_acc = 0;
  sid.data = data;
  sid.size = size;
  sid.vol_writes = 0;
  memset(sid.shadow, 0, sizeof(sid.shadow));
  memset(sid.ring, 0, sizeof(sid.ring));
  memset(sid.wrbits, 0, sizeof(sid.wrbits));
  memset(sid.map_hash, 0, sizeof(sid.map_hash));
  memset(sid.map_tick, 0, sizeof(sid.map_tick));
  sid.tick = 0; sid.tick_writes = 0; sid.tick_hash = 2166136261u; sid.loop_found = 0; sid.loop_ticks = 0; sid.loop_end_tick = 0;
  sid.start_us = R_US;
  if (is_rsid) sid_set_warn("RSID: real C64 environment, partial");
  else if (((flags >> 4) & 3) == 1) sid_set_warn("made for the 6581, playing the 8580");
  else sid_set_warn("");
  

  sid.vol = 64;
  sid.last_l = sid.last_r = 0;
  sid.peak_l = sid.peak_r = 0;
  memset(sid.vu, 0, sizeof(sid.vu));
  /* PSID flags bits 2-3: 1 PAL, 2 NTSC. */
  int hz = (((flags >> 2) & 3) == 2) ? 60 : 50;
  if (is_rsid) hz = 60;                /* the RSID environment is CIA timer A at 60 Hz */
  sid.samples_per_tick = (uint32_t) ((48000 + hz / 2) / hz);
  sid.hz = hz;
  sid.last_us = R_US;
  sid.time_acc = 0;
  sid.sample_acc = 0;
  sid.sid_regs_written = 0;
  sid.play_calls = 0;
  sid.last_tap = 0;
  memset(sid.gate, 0, sizeof(sid.gate));
  memset(sid.ad, 0, sizeof(sid.ad));
  memset(sid.sr, 0, sizeof(sid.sr));
  memset(sid.env_state, 0, sizeof(sid.env_state));
  memset(sid.env, 0, sizeof(sid.env));
  sid.active = 1;
  sid.finished = 0;
  sid.paused = 0;

  if (init_addr && is_rsid) {
    /* RSID: the tune installs its own IRQ vector ($0314) and runs by itself. Start it
     * and warm up briefly; the service keeps the CPU going in real time. */
    sid.cpu->a = 0;
    sid.cpu->x = 0;
    sid.cpu->y = 0;
    sid.cpu->s = 0xff;
    sid.cpu->p = 0x04;
    sid.cpu->pc = init_addr;
    for (int i = 0; i < 50000; i++) if (m6502_step(sid.cpu)) break;
  } else if (init_addr) {
    /* JSR-style call with a return address of $FFFE on the stack */
    sid.cpu->a = (start_song - 1) & 0xff;
    sid.cpu->x = 0;
    sid.cpu->y = 0;
    sid.cpu->mem[0x01fd] = 0xff;
    sid.cpu->mem[0x01fc] = 0xfd;
    sid.cpu->s = 0xfb;
    sid.cpu->pc = init_addr;
    int steps = 0;
    for (; steps < 2000000; steps++) if (m6502_step(sid.cpu)) break;
#ifdef HOST
    fprintf(stderr, "[sid] init steps=%d pc=%04x writes=%u\n", steps, sid.cpu->pc, (unsigned) sid.sid_regs_written);
#endif
  }

  /* A CIA-timed song programs timer A; the latch tells the real interrupt rate.
   * Without this every such tune played at a flat 60 Hz (wrong tempo). */
  if (start_song >= 1 && start_song <= 32 && (speed & (1u << (start_song - 1)))) {
    uint16_t latch = (uint16_t) (sid.cpu->mem[0xdc04] | (sid.cpu->mem[0xdc05] << 8));
    int hz2 = latch ? (int) (985248u / ((uint32_t) latch + 1u)) : 60;
    if (hz2 < 1) hz2 = 1;
    if (hz2 > 400) hz2 = 400;
    sid.hz = hz2;
    sid.samples_per_tick = (uint32_t) ((48000 + hz2 / 2) / hz2);
#ifdef HOST
    fprintf(stderr, "[sid] CIA latch=%04x rate=%d Hz\n", latch, hz2);
#endif
    if (!latch && !sid.warn[0]) sid_set_warn("CIA rate unknown, using 60 Hz");
  }

  sid.vol = 64;
  sid_hw_on();

  return 0;
}

static void sid_hw_on(void) {
  MMIO(0xcc) = 1u | ((uint32_t) (sid.vol * 2) << 8);   /* 0..64 -> gain 0..128 */
}

void sid_fpga_service(void) {
  if (!sid.active || sid.paused || sid_service_active) return;
  sid_service_active = 1;

  /* The sound is written to the output FIFO by the FPGA on its own tick. The CPU only
   * reads the tap: a late redraw may cost a few meter samples, never the audio.
   * Draining a big backlog sample by sample was a trap: a thousand MMIO reads per
   * pass slowed the player down to ~90 passes a second. Reading the usual chunk
   * catches up within a few passes instead. */
  int n = 0;
  while (n < SID_OUT_CHUNK && (MMIO(0xdc) & 0x3ff)) {
    uint32_t sample = MMIO(0xd8);
    sid.last_tap = sample;
    int16_t l = (int16_t)(sample >> 16);
    int16_t r = (int16_t)(sample & 0xffff);
    int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
    if (al > sid.peak_l) sid.peak_l = al;
    if (ar > sid.peak_r) sid.peak_r = ar;
    sid.last_l = l;
    sid.last_r = r;
#ifdef HOST
    sid_out[n * 2] = (int16_t)((int32_t) l * sid.vol / 64);
    sid_out[n * 2 + 1] = (int16_t)((int32_t) r * sid.vol / 64);
#else
    analysis_push(l, r);
    audio_note_written(1);              /* the MIX indicator counts the played samples */
#endif
    n++;
  }

  /* The same wall-clock pacing on the board and on the host bench (the bench answers
   * R_US from the samples it has written), so the timing is verified before flashing. */
  uint32_t now = R_US;
  uint32_t dt = (uint32_t) (now - sid.last_us);
  sid.last_us = now;
  /* Keep the sub-tick remainder: without it every 1-2 ms pass truncated to zero
   * ticks and the tune stood still. */
  sid.time_acc += (uint64_t) dt * (uint32_t) sid.hz;
  uint32_t advance = (uint32_t) (sid.time_acc / 1000000u);
  sid.time_acc -= (uint64_t) advance * 1000000u;
  uint32_t rsid_steps = dt / 3;        /* ~330k instructions/s, as a 1 MHz 6502 */
  if (rsid_steps > 8000) rsid_steps = 8000;
  if (advance > 4) advance = 4;

  if (!sid.loop_found &&
      (uint32_t) ((R_US - sid.start_us) / 1000000u) >= SID_FALLBACK_LEN) {
    sid.finished = 1;
    sid_service_active = 0;
    return;
  }

  if (sid.rsid) {
    for (uint32_t i = 0; i < rsid_steps; i++) {
      if (sid.cpu->pc >= 0xfffe) sid.cpu->pc = sid.init_addr;
      if (m6502_step(sid.cpu)) break;
    }

    while (advance > 0) {
      advance--;
      sid_env_tick();
      if (!(sid.cpu->p & 0x04)) {             /* I flag clear */
        uint16_t vec = (uint16_t) (sid.cpu->mem[0x0314] | (sid.cpu->mem[0x0315] << 8));
        if (!vec || vec == 0xffff)
          vec = (uint16_t) (sid.cpu->mem[0xfffe] | (sid.cpu->mem[0xffff] << 8));
        if (vec && vec != 0xffff) {
          /* Return through a sentinel instead of the interrupted address: RTI then
           * stops the handler loop at once, and the main loop resumes where it was
           * (before, the handler "finished" only after 20000 main-loop instructions). */
          uint16_t back = sid.cpu->pc;
          sid.cpu->mem[0x100 + sid.cpu->s] = 0xff; sid.cpu->s--;
          sid.cpu->mem[0x100 + sid.cpu->s] = 0xfd; sid.cpu->s--;
          sid.cpu->mem[0x100 + sid.cpu->s] = (uint8_t) (sid.cpu->p & ~0x10); sid.cpu->s--;
          sid.cpu->p |= 0x04;
          sid.cpu->pc = vec;
          for (int i = 0; i < 20000; i++) if (m6502_step(sid.cpu)) break;
          sid.cpu->pc = back;
        }
      }
    }
  } else if (sid.play_addr) {
    uint32_t ticks = advance;     /* one play call per VBI/CIA tick, advance is a tick count */
    while (ticks > 0) {
      sid.cpu->mem[0x01fd] = 0xff;
      sid.cpu->mem[0x01fc] = 0xfd;
      sid.cpu->s = 0xfb;
      sid.cpu->pc = sid.play_addr;
      sid.cpu->x = 0;
      sid.cpu->y = 0;
      for (int steps = 0; steps < 50000; steps++) if (m6502_step(sid.cpu)) break;
      sid_tick_update();
      sid_env_tick();
      sid.play_calls++;
      ticks--;
      if (sid.loop_found && sid.tick >= sid.loop_end_tick) { sid.finished = 1; break; }
    }
  }

#ifdef HOST
  for (int i = 0; i < n; i++) mixer_write(sid_out[i * 2], sid_out[i * 2 + 1]);
#endif

  /* A tune that only streams the volume register is a digi trick the 8580 model in
   * this core cannot reproduce (volume is a multiplier here, not a DAC). */
  if (!sid.warn[0] && sid.play_calls > 200 && sid.sid_regs_written &&
      sid.vol_writes * 10 > sid.sid_regs_written * 9)
    sid_set_warn("digi via volume: silent on this core");
  else if (!sid.warn[0] && sid.play_calls > 150 && sid.sid_regs_written == 0)
    sid_set_warn("tune writes no SID registers");

  memset(sid.vu, 0, sizeof sid.vu);
  for (int vch = 0; vch < 3; vch++) {
    uint32_t lv = sid.env[vch] >> 8;               /* 0..255 */
    if (lv > 255) lv = 255;
    sid.vu[vch] = (uint8_t) lv;
  }

  sid_service_active = 0;
}

int sid_fpga_active(void) { return sid.active; }
int sid_fpga_finished(void) { return sid.finished; }

void sid_fpga_stop(void) {
  sid.active = 0;
  sid.finished = 1;
  MMIO(0xcc) = 0;
  
  if (sid.cpu) {
    m6502_free(sid.cpu);
    sid.cpu = NULL;
  }
}

const char *sid_fpga_warning(void) {
  return sid.warn;
}

const char *sid_fpga_error(void) {
  return sid.err;
}

const char *sid_fpga_title(void) {
  return sid.title;
}

/* A SID has no length. If the tune repeats exactly we know its loop; otherwise assume a
 * listening length, show it on the progress bar and move on (the usual behaviour of
 * players that have no song-length database). */
int sid_fpga_position(uint32_t *cur, uint32_t *total) {
  uint32_t el = (uint32_t) ((R_US - sid.start_us) / 1000000u);
  if (sid.loop_found && sid.loop_ticks && sid.hz) {
    uint32_t len = (uint32_t) ((uint64_t) sid.loop_ticks * 1000000u / (uint32_t) sid.hz);
    if (len) {
      if (cur) *cur = el % len;
      if (total) *total = len;
      return 2;
    }
  }
  if (cur) *cur = el < SID_FALLBACK_LEN ? el : SID_FALLBACK_LEN;
  if (total) *total = SID_FALLBACK_LEN;
  return 2;
}

void sid_fpga_info(fmt_info_t *o) {
  if (!o) return;
  o->channels = 3;
  o->samples = 0;
  o->order = sid.cur_song > 0 ? (sid.cur_song - 1) : 0;
  o->pattern = 0;
  o->row = 0;
  o->song_len = sid.songs;
  o->speed = 50;
  o->bpm = 0;
  o->size = sid.size;
}

void sid_fpga_audio(fmt_audio_t *o) {
  if (!o) return;
  o->level_l = sid.last_l;
  o->level_r = sid.last_r;
  o->peak_l = sid.peak_l;
  o->peak_r = sid.peak_r;
  sid.peak_l = sid.peak_r = 0;
  memcpy(o->vu, sid.vu, sizeof(o->vu));
  analysis_bands(o->bands, FMT_BANDS);
  o->volume = sid.vol;
  o->paused = sid.paused;
}

int sid_fpga_get_volume(void) {
  return sid.vol;
}

int sid_fpga_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  sid.vol = v;
  if (sid.active && !sid.paused) sid_hw_on();   /* the gain lives in the FPGA now */
  return v;
}

int sid_fpga_pause(int on) {
  if (on < 0) sid.paused ^= 1;
  else sid.paused = on;
  /* The FPGA feeds the output FIFO by itself, so the flag alone is not enough:
   * disable the hardware path, otherwise the tune keeps sounding while "paused". */
  if (sid.paused) MMIO(0xcc) = 0;
  else if (sid.active) { sid.last_us = R_US; sid.time_acc = 0; sid_hw_on(); }
  return sid.paused;
}

int sid_fpga_subsong(int delta, int *cur1, int *total) {
  if (!sid.active || !sid.data || sid.songs <= 1) return 0;
  int tot = (int)sid.songs;
  int cur = (int)(sid.cur_song >= 1 ? sid.cur_song : 1);
  if (delta == 0) {
    if (cur1) *cur1 = cur;
    if (total) *total = tot;
    return 1;
  }
  int nxt = ((cur - 1 + delta) % tot);
  if (nxt < 0) nxt += tot;
  nxt += 1;
  play_src_t ms;
  ms.f = NULL;
  ms.mem = sid.data;
  sid_req_song = nxt;
  int rc = sid_fpga_start(&ms, sid.size, NULL);
  sid_req_song = -1;
  if (rc != 0) return 0;
  if (cur1) *cur1 = (int)sid.cur_song;
  if (total) *total = (int)sid.songs;
  return 1;
}
