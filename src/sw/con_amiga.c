// Amiga Synth Replayer Pack for Cubic Player (Karabas Edition):
//   - Future Composer 1.0..1.4 (.fc, .fc13, .fc14, .smod)
//   - Brian Postma's SoundMon 1.1 / 2.0 / 2.2 (.bp, .bp3)
//   - Chris Huelsbeck TFMX 1.5 / Pro / 7-Voice (.tfmx, .mdat + auto companion .smpl, subsongs!)
// Pure 32-bit integer Q16 Paula mixing (zero floats), zero SRAM heap (SDRAM arena).
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "con_fpga.h"
#include "fs.h"

extern const char *player_cur_path(void);

// Redirect all replayer allocations into our zero-fragmentation 8 MB SDRAM arena
#include "amiga/paula.h"
#define malloc(sz)      amiga_malloc(sz)
#define calloc(n, sz)   amiga_calloc(n, sz)
#define realloc(p, sz)  amiga_realloc(p, sz)
#define free(p)         amiga_free(p)

#include "amiga/futurecomposer.h"
#include "amiga/soundmon.h"
#include "amiga/tfmx.h"

#undef malloc
#undef calloc
#undef realloc
#undef free

static void amiga_copy_ascii(char *dst, int cap, const uint8_t *src, int max_n) {
  int o = 0;
  for (int i = 0; i < max_n && src[i] && o < cap - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20u && c < 0x7Fu) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

// ============================================================================
// 1. Future Composer 1.0..1.4 (.fc, .fc13, .fc14, .smod)
// ============================================================================
static struct futurecomposer_state *G_fc = NULL;
static uint32_t G_fc_samps = 0;
static uint32_t G_fc_fsize = 0;

static int fc_be_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  amiga_arena_reset();
  G_fc = futurecomposer_init((void *)raw, size, (int32_t)CON_SR);
  if (!G_fc) { strcpy(err, "FC: invalid SMOD/FC14 file"); return -1; }
  G_fc_samps = 0;
  G_fc_fsize = size;
  const char *lbl = (size >= 4 && memcmp(raw, "SMOD", 4) == 0) ? "Future Composer 1.3" : "Future Composer 1.4";
  amiga_copy_ascii(title, title_cap, (const uint8_t *)lbl, 32);
  return 0;
}

static int fc_be_render(int32_t *bl, int32_t *br, int n) {
  if (!G_fc) return 1;
  int done = 0;
  while (done < n) {
    int32_t rem = G_fc->paula.samples_per_tick - G_fc->paula.tick_offset;
    if (rem <= 0) rem = 1;
    int chunk = (n - done) < rem ? (n - done) : (int)rem;
    paula_mix_i32(&G_fc->paula, bl + done, br + done, chunk);
    G_fc->paula.tick_offset += chunk;
    done += chunk;
    if (G_fc->paula.tick_offset >= G_fc->paula.samples_per_tick) {
      G_fc->paula.tick_offset = 0;
      fc_tick(G_fc);
    }
  }
  G_fc_samps += (uint32_t)n;
  return 0;
}

static void fc_be_stop(void) { G_fc = NULL; amiga_arena_reset(); }

static void fc_be_info(fmt_info_t *o) {
  o->channels = 4;
  o->samples  = G_fc ? (G_fc->num_samples + G_fc->num_waves) : 10;
  o->order    = G_fc ? (int)G_fc->voices[0].song_pos : 0;
  o->song_len = G_fc ? (int)G_fc->num_sequences : 1;
  o->pattern  = (G_fc && G_fc->sequences && G_fc->voices[0].song_pos < G_fc->num_sequences)
                ? (int)G_fc->sequences[G_fc->voices[0].song_pos].pattern[0] : 0;
  o->row      = G_fc ? (int)G_fc->voices[0].pattern_pos : 0;
  o->speed    = G_fc ? (int)G_fc->rep_spd : 4;
  o->bpm      = 125;
  o->size     = G_fc_fsize;
}

static void fc_be_vu(uint8_t *vu, int max_ch) {
  int n = max_ch < 4 ? max_ch : 4;
  for (int i = 0; i < n; i++) vu[i] = G_fc ? G_fc->paula.ch[i].vu : 0;
}

static int fc_be_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = G_fc_samps / CON_SR;
  if (tot_s) *tot_s = 0;
  return 2;
}

const con_backend_t con_be_fc = {
  fc_be_start, fc_be_render, fc_be_stop, fc_be_info, fc_be_vu, fc_be_pos, NULL
};

// ============================================================================
// 2. Brian Postma's SoundMon 1.1 / 2.0 / 2.2 (.bp, .bp3)
// ============================================================================
static struct soundmon_state *G_bp = NULL;
static uint32_t G_bp_samps = 0;
static uint32_t G_bp_fsize = 0;

static int bp_be_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  amiga_arena_reset();
  G_bp = soundmon_init((void *)raw, size, (int32_t)CON_SR);
  if (!G_bp) { strcpy(err, "SoundMon: invalid BP/BP3 file"); return -1; }
  G_bp_samps = 0;
  G_bp_fsize = size;
  amiga_copy_ascii(title, title_cap, raw, 26);
  if (!title[0]) {
    const char *lbl = (G_bp->module_type == SOUNDMON_TYPE_22) ? "SoundMon 2.2" : "SoundMon 2.0";
    amiga_copy_ascii(title, title_cap, (const uint8_t *)lbl, 24);
  }
  return 0;
}

static int bp_be_render(int32_t *bl, int32_t *br, int n) {
  if (!G_bp) return 1;
  int done = 0;
  while (done < n) {
    int32_t rem = G_bp->paula.samples_per_tick - G_bp->paula.tick_offset;
    if (rem <= 0) rem = 1;
    int chunk = (n - done) < rem ? (n - done) : (int)rem;
    paula_mix_i32(&G_bp->paula, bl + done, br + done, chunk);
    G_bp->paula.tick_offset += chunk;
    done += chunk;
    if (G_bp->paula.tick_offset >= G_bp->paula.samples_per_tick) {
      G_bp->paula.tick_offset = 0;
      soundmon_bp_play(G_bp);
    }
  }
  G_bp_samps += (uint32_t)n;
  return 0;
}

static void bp_be_stop(void) { G_bp = NULL; amiga_arena_reset(); }

static void bp_be_info(fmt_info_t *o) {
  o->channels = 4;
  o->samples  = SOUNDMON_NUM_INSTR;
  o->order    = G_bp ? (int)G_bp->bp_step : 0;
  o->song_len = G_bp ? (int)G_bp->step_num : 1;
  o->pattern  = G_bp ? (int)G_bp->bp_step : 0;
  o->row      = G_bp ? (int)G_bp->bp_pat_count : 0;
  o->speed    = G_bp ? (int)G_bp->bp_delay : 6;
  o->bpm      = 125;
  o->size     = G_bp_fsize;
}

static void bp_be_vu(uint8_t *vu, int max_ch) {
  int n = max_ch < 4 ? max_ch : 4;
  for (int i = 0; i < n; i++) vu[i] = G_bp ? G_bp->paula.ch[i].vu : 0;
}

static int bp_be_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = G_bp_samps / CON_SR;
  if (tot_s) *tot_s = 0;
  return 2;
}

const con_backend_t con_be_bp = {
  bp_be_start, bp_be_render, bp_be_stop, bp_be_info, bp_be_vu, bp_be_pos, NULL
};

// ============================================================================
// 3. Chris Huelsbeck TFMX 1.5 / Pro / 7-Voice (.tfmx, .mdat + companion .smpl)
// ============================================================================
static struct tfmx_state *G_tfmx = NULL;
static uint32_t G_tfmx_samps = 0;
static uint32_t G_tfmx_fsize = 0;
static int      G_tfmx_cur_sub = 0;

// Try loading companion smpl file on SD2 when opening a standalone .mdat / mdat.* file
static char G_tfmx_path[FS_PATH_MAX + FS_NAME_MAX + 8];

static uint8_t *tfmx_open_and_pack(const char *smpl_path, const uint8_t *mdat, uint32_t mdat_len, uint32_t *out_len) {
  FIL f;
  if (fs_open(smpl_path, &f) != 0) return NULL;
  uint32_t slen = (uint32_t)f_size(&f);
  if (slen == 0 || slen >= 2u * 1024u * 1024u) { f_close(&f); return NULL; }
  // Pack as TFHD 32-byte container: "TFHD", hdr=32, ver=0, mdat_size, smpl_size
  uint32_t tot = 32u + mdat_len + slen;
  uint8_t *buf = (uint8_t *)amiga_malloc(tot);
  if (!buf) { f_close(&f); return NULL; }
  memset(buf, 0, 32);
  buf[0] = 'T'; buf[1] = 'F'; buf[2] = 'H'; buf[3] = 'D';
  buf[7] = 32u; // BE32 hdr size
  buf[10] = (uint8_t)(mdat_len >> 24); buf[11] = (uint8_t)(mdat_len >> 16);
  buf[12] = (uint8_t)(mdat_len >> 8);  buf[13] = (uint8_t)(mdat_len & 0xFFu);
  buf[14] = (uint8_t)(slen >> 24);     buf[15] = (uint8_t)(slen >> 16);
  buf[16] = (uint8_t)(slen >> 8);      buf[17] = (uint8_t)(slen & 0xFFu);
  memcpy(buf + 32u, mdat, mdat_len);
  uint32_t off = 0;
  int ok = 1;
  while (off < slen) {
    UINT rd = 0;
    uint32_t chunk = (slen - off > 4096u) ? 4096u : (slen - off);
    if (f_read(&f, buf + 32u + mdat_len + off, chunk, &rd) != FR_OK || rd == 0) { ok = 0; break; }
    off += rd;
  }
  f_close(&f);
  if (!ok) return NULL;
  *out_len = tot;
  return buf;
}

static uint8_t *tfmx_try_load_companion(const uint8_t *mdat, uint32_t mdat_len, uint32_t *out_len) {
  const char *path = player_cur_path();
  if (!path || !path[0]) return NULL;

  size_t plen = strlen(path);
  if (plen + 8 >= sizeof(G_tfmx_path)) return NULL;

  const char *slash = strrchr(path, '/');
  size_t dir_len = slash ? (size_t)(slash - path + 1) : 0;
  const char *base = path + dir_len;
  const char *dot = strrchr(base, '.');

  // Pattern A: xxx.mdat -> xxx.smpl (also try .SMPL)
  if (dot && (dot - base) > 0) {
    size_t stem_len = (size_t)(dot - path);
    memcpy(G_tfmx_path, path, stem_len);
    strcpy(G_tfmx_path + stem_len, ".smpl");
    uint8_t *r = tfmx_open_and_pack(G_tfmx_path, mdat, mdat_len, out_len);
    if (r) return r;
    strcpy(G_tfmx_path + stem_len, ".SMPL");
    r = tfmx_open_and_pack(G_tfmx_path, mdat, mdat_len, out_len);
    if (r) return r;
  }
  // Pattern B: mdat.xxx -> smpl.xxx (also try SMPL.xxx)
  if (plen - dir_len > 5 &&
      (base[0] == 'm' || base[0] == 'M') && (base[1] == 'd' || base[1] == 'D') &&
      (base[2] == 'a' || base[2] == 'A') && (base[3] == 't' || base[3] == 'T') &&
      base[4] == '.') {
    memcpy(G_tfmx_path, path, dir_len);
    strcpy(G_tfmx_path + dir_len, "smpl");
    strcpy(G_tfmx_path + dir_len + 4, base + 4);
    uint8_t *r = tfmx_open_and_pack(G_tfmx_path, mdat, mdat_len, out_len);
    if (r) return r;
    memcpy(G_tfmx_path + dir_len, "SMPL", 4);
    r = tfmx_open_and_pack(G_tfmx_path, mdat, mdat_len, out_len);
    if (r) return r;
  }
  return NULL;
}

static int tfmx_be_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  amiga_arena_reset();

  const uint8_t *use_buf = raw;
  uint32_t use_len = size;
  // If naked mdat (no TFHD/TFMXPAK/TFMX-MOD), try loading sibling .smpl on SD2
  if (size >= 16u && memcmp(raw, "TFHD", 4) != 0 && memcmp(raw, "TFMXPAK", 7) != 0 &&
      memcmp(raw, "TFMX-MOD", 8) != 0) {
    uint32_t merged_len = 0;
    uint8_t *merged = tfmx_try_load_companion(raw, size, &merged_len);
    if (!merged) { strcpy(err, "TFMX: missing companion .smpl"); return -1; }
    use_buf = merged;
    use_len = merged_len;
  }

  G_tfmx = tfmx_init((void *)use_buf, use_len, (int32_t)CON_SR);
  if (!G_tfmx) { strcpy(err, "TFMX: invalid or missing smpl"); return -1; }

  int nsub = G_tfmx->v_songs_count > 0 ? (int)G_tfmx->v_songs_count : 1;
  int sub = (con_req_subsong >= 0 && con_req_subsong < nsub) ? con_req_subsong : 0;
  G_tfmx_cur_sub = sub;
  if (sub > 0) {
    G_tfmx->player_info.admin.start_song = sub;
    tfmx_restart(G_tfmx);
  }

  G_tfmx_samps = 0;
  G_tfmx_fsize = use_len;

  // TFMX header stores 6x40-char ASCII comment lines at header + 0x10
  title[0] = 0;
  uint32_t h = G_tfmx->offsets.header;
  if (h + 0x38u <= G_tfmx->input.len) {
    amiga_copy_ascii(title, title_cap, G_tfmx->input.buf + h + 0x10u, 40);
  }
  if (!title[0]) {
    const char *lbl = (G_tfmx->voice_count >= 7) ? "TFMX 7-Voice" : "TFMX Pro";
    amiga_copy_ascii(title, title_cap, (const uint8_t *)lbl, 24);
  }
  return 0;
}

static int tfmx_be_render(int32_t *bl, int32_t *br, int n) {
  if (!G_tfmx) return 1;
  int produced = 0;
  while (produced < n) {
    if (G_tfmx->frames_until_tick_fp == 0) {
      tfmx_run(G_tfmx);
      if (G_tfmx->voice_count >= 7) tfmx_softmix_refill(G_tfmx);
      G_tfmx->frames_until_tick_fp = G_tfmx->frames_per_tick_fp;
    }
    int32_t avail = (int32_t)(G_tfmx->frames_until_tick_fp >> 16);
    if (avail <= 0) avail = 1;
    int chunk = (n - produced) < avail ? (n - produced) : (int)avail;
    paula_mix_i32(&G_tfmx->paula, bl + produced, br + produced, chunk);
    produced += chunk;
    uint32_t cons_fp = (uint32_t)chunk << 16;
    if (cons_fp >= G_tfmx->frames_until_tick_fp) G_tfmx->frames_until_tick_fp = 0;
    else G_tfmx->frames_until_tick_fp -= cons_fp;
  }
  G_tfmx_samps += (uint32_t)n;
  return 0;
}

static void tfmx_be_stop(void) { G_tfmx = NULL; amiga_arena_reset(); }

static void tfmx_be_info(fmt_info_t *o) {
  o->channels = (G_tfmx && G_tfmx->voice_count >= 7) ? 7 : 4;
  o->samples  = 32;
  int first = G_tfmx ? (int)G_tfmx->player_info.sequencer.step.first : 0;
  int last  = G_tfmx ? (int)G_tfmx->player_info.sequencer.step.last : 0;
  int cur   = G_tfmx ? (int)G_tfmx->player_info.sequencer.step.current : 0;
  o->order    = (cur >= first) ? (cur - first) : 0;
  o->song_len = (last >= first) ? (last - first + 1) : 1;
  o->pattern  = G_tfmx ? (int)G_tfmx->player_info.track[0].pt : 0;
  o->row      = G_tfmx ? ((int)G_tfmx->player_info.track[0].pattern.step & 63) : 0;
  o->speed    = G_tfmx ? (int)G_tfmx->player_info.admin.speed : 6;
  o->bpm      = 125;
  o->size     = G_tfmx_fsize;
}

static void tfmx_be_vu(uint8_t *vu, int max_ch) {
  int n = max_ch < 4 ? max_ch : 4;
  for (int i = 0; i < n; i++) vu[i] = G_tfmx ? G_tfmx->paula.ch[i].vu : 0;
  if (G_tfmx && G_tfmx->voice_count >= 7 && max_ch >= 7) {
    // Also mirror 7-voice soft-mixed channels onto VU 4..6 for live visualizer
    for (int i = 4; i < 7; i++) vu[i] = G_tfmx->paula.ch[3].vu;
  }
}

static int tfmx_be_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = G_tfmx_samps / CON_SR;
  if (tot_s) *tot_s = 0;
  return 2;
}

static int tfmx_be_subsong(int *cur0, int *total) {
  if (!G_tfmx) return 0;
  if (cur0) *cur0 = G_tfmx_cur_sub;
  if (total) *total = G_tfmx->v_songs_count > 0 ? (int)G_tfmx->v_songs_count : 1;
  return 1;
}

const con_backend_t con_be_tfmx = {
  tfmx_be_start, tfmx_be_render, tfmx_be_stop, tfmx_be_info, tfmx_be_vu, tfmx_be_pos, tfmx_be_subsong
};
