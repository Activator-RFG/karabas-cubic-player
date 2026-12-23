// Authentic Open Cubic Player (OCP / DOS Cubic Player v2.6) skin for Karabas Go (800x600 = 100x50).
// True OCP visual accuracy:
//   - Fast 256-point integer Radix-2 Stereo FFT directly on 48 kHz DAC tap (an_buf_l / an_buf_r):
//     96-128 crisp independent frequency bins for Left & Right channels with real linear OCP dynamics!
//   - Pixel-crisp OCP drawbar() bars (1px gap between columns, horizontal LED ticks, stereo L/R split!)
//   - Authentic OCP xmchan.c bidirectional 16+16 square volume meters (6x6 px crisp squares:
//     6x DarkBlue -> 4x LightBlue -> 4x LightCyan -> 2x White) scaled so normal notes reach Cyan/White!
//   - Modes: [F]iles  [C]hannels(long/short)  [T]rack  [I]nstr  [N]oteDots  [G]Graph  [O]Scope  [P]hase  [W]urfel
//   - [A] cycles OCP color sets (COLSET0 green/cyan/blue -> COLSET1 green/yellow/red -> Fire / Gray+Red)
#include <string.h>
#include <stdint.h>
#include "ui_skin.h"
#include "ui.h"
#include "mmio.h"
#include "player_info.h"
#include "analysis.h"
#include "fpga.h"
#include "vga_font.h"
#include "esp_net.h"

#define COLS 100
#define ROWS_SCR 50
#define AREA_ROW 5
#define AREA_ROWS 44
#define AREA_Y (AREA_ROW * VGA_FH)        // 60
#define AREA_H (AREA_ROWS * VGA_FH)       // 528
#define FOOT_ROW 49
#define FILE_LIST_ROWS 40

enum {
  C_BLK = 0, C_BLU = 1, C_GRN = 2, C_CYN = 3,
  C_RED = 4, C_MAG = 5, C_BRN = 6, C_LGRAY = 7,
  C_DGRAY = 8, C_LBLU = 9, C_LGRN = 10, C_LCYN = 11,
  C_LRED = 12, C_LMAG = 13, C_YEL = 14, C_WHT = 15,
};

#define PAL_FIRE_BASE  16   // 64 entries: OCP cpigraph.c Fire (black->blue->magenta->red->yellow)
#define PAL_CYAN_BASE  80   // 64 entries: OCP cpigraph.c Cyan (black->blue->green->cyan->white)
#define PAL_GRAY_BASE  144  // 64 entries: OCP cpigraph.c Gray + Red peak
#define PAL_GRAD_N     64
#define PAL_DOT_BASE   208  // 16 hues x 2 shades

enum {
  MODE_FILES = 0,
  MODE_CHANNELS,
  MODE_TRACK,
  MODE_INSTR,
  MODE_NOTEDOTS,
  MODE_SPECTRUM,
  MODE_SCOPE,
  MODE_PHASE,
  MODE_WURFEL,
  MODE_COUNT
};

static int cur_mode = MODE_FILES;
static int mode_dirty = 1;
static int area_precleared = 0;
static void (*cur_idle)(void) = 0;
static int pal_loaded[2] = { 0, 0 };

static int chan_short = 0;     // C toggles long (16ch) / short (32ch)
static int trk_ch_off = 0;     // T cycles channel page (0, 8, 16, 24) when > 8 channels
static int dots_style = 0;     // N toggles dots / stereo cones / bars
static int graph_mode = 0;     // G toggles 0=OCP Waterfall / 1=OCP Stereo 128-bin FFT
static int scope_mode = 0;     // O toggles 0=OCP Per-Channel Scopes / 1=Master Stereo Scope
static int phase_mode = 0;     // P toggles 0=OCP Dual Phase (s vs ds/dt) / 1=Stereo Lissajous (L vs R)
static int graph_pal = 0;      // A cycles OCP COLSET0 / COLSET1 / COLSET2 / COLSET3 (and Fire/Cyan/Gray)

static volatile uint8_t *cfb = FB0;
static int cbank = 0;
static uint32_t scr_cells[2][ROWS_SCR][COLS];

// ---- Fast 256-point Integer Radix-2 FFT (Left & Right, 128 real bins each!) ----
#define FFT_N 256
#define FFT_BINS 128
static uint8_t fft_l[FFT_BINS];
static uint8_t fft_r[FFT_BINS];
static int16_t prev_bar_l[128];
static int16_t prev_bar_r[128];
static int16_t prev_bar_m[128];
static int stripe_x = 0;

// ---- Per-channel & per-instrument state ----
#define MAX_CH 32
#define MAX_INS 99
#define PAT_MAX_ROWS 256
#define TRK_COLS 8

typedef struct {
  uint8_t note, ins, vol;
  uint8_t vu, vu_l, vu_r;
  uint8_t pan;
  uint8_t fx_kind, fx_hold;
  uint16_t age;
  uint8_t active;
} ch_info_t;

typedef struct {
  uint8_t last_note, last_ch;
  uint8_t level;
  uint16_t hits;
} ins_info_t;

static ch_info_t ch_st[MAX_CH];
static ins_info_t ins_st[MAX_INS];
static char ins_names[MAX_INS][29];
static int ins_names_loaded = 0;
static int has_live_chan = 0;
static fmt_pat_cell_t pat_cache[PAT_MAX_ROWS * TRK_COLS];
static int pat_cache_rows = 0;
static int pat_cache_ord = -1, pat_cache_pat = -1, pat_cache_choff = -1;
static int trk_drawn_ord = -1, trk_drawn_row = -1;
static uint32_t last_note_seq = 0;

// Cached pixel bar states (avoid redrawing unchanged bidir bars!)
static int8_t prev_bidir_l[MAX_CH + MAX_INS + 2];
static int8_t prev_bidir_r[MAX_CH + MAX_INS + 2];

static int vu_l_disp = 0, vu_r_disp = 0;
static int last_now = -1;
static int last_loading = 0;
static char last_title[128];
static int last_top = -1, last_sel = -1;
static char last_path[128];
static uint32_t last_list_gen;
static int last_user_play = -1;
static uint32_t marq_t0 = 0;
static int marq_off = 0;

static int16_t dot_prev_x[MAX_CH];
static int16_t dot_prev_r[MAX_CH];

#define SCOPE_N 192
static int16_t scope_prev_l[SCOPE_N];
static int16_t scope_prev_r[SCOPE_N];
static int scope_has_prev = 0;

#define CH_SCOPE_PTS 96
static int16_t ch_scope_prev[MAX_CH][CH_SCOPE_PTS];
static uint8_t ch_scope_drawn[MAX_CH];

#define PHASE_TRAILS 5
#define PHASE_PTS 220
static int16_t phase_x[PHASE_TRAILS][PHASE_PTS];
static int16_t phase_y[PHASE_TRAILS][PHASE_PTS];
static int16_t phase_rx[PHASE_TRAILS][PHASE_PTS];
static int16_t phase_ry[PHASE_TRAILS][PHASE_PTS];
static uint8_t phase_valid[PHASE_TRAILS];
static int phase_wr = 0;

#define WURF_TRAILS 6
static int16_t wurf_ox[WURF_TRAILS][8], wurf_oy[WURF_TRAILS][8];
static int16_t wurf_ix[WURF_TRAILS][8], wurf_iy[WURF_TRAILS][8];
static uint8_t wurf_valid[WURF_TRAILS];
static int wurf_wr = 0;
static int w_ax = 0, w_ay = 32, w_az = 64;

// 256-entry sine table in Q10 (-1024..1024) — shared by FFT & 3D Wurfel!
static const int16_t sin256[256] = {
     0,   25,   50,   75,  100,  125,  150,  175,  200,  224,  249,  273,  297,  321,  345,  368,
   392,  415,  438,  461,  483,  505,  527,  549,  570,  591,  611,  631,  651,  670,  689,  707,
   724,  741,  758,  774,  790,  805,  820,  834,  848,  861,  873,  885,  897,  908,  918,  928,
   937,  946,  954,  961,  968,  974,  980,  985,  990,  994,  998, 1001, 1003, 1005, 1007, 1008,
  1024, 1008, 1007, 1005, 1003, 1001,  998,  994,  990,  985,  980,  974,  968,  961,  954,  946,
   937,  928,  918,  908,  897,  885,  873,  861,  848,  834,  820,  805,  790,  774,  758,  741,
   724,  707,  689,  670,  651,  631,  611,  591,  570,  549,  527,  505,  483,  461,  438,  415,
   392,  368,  345,  321,  297,  273,  249,  224,  200,  175,  150,  125,  100,   75,   50,   25,
     0,  -25,  -50,  -75, -100, -125, -150, -175, -200, -224, -249, -273, -297, -321, -345, -368,
  -392, -415, -438, -461, -483, -505, -527, -549, -570, -591, -611, -631, -651, -670, -689, -707,
  -724, -741, -758, -774, -790, -805, -820, -834, -848, -861, -873, -885, -897, -908, -918, -928,
  -937, -946, -954, -961, -968, -974, -980, -985, -990, -994, -998,-1001,-1003,-1005,-1007,-1008,
 -1024,-1008,-1007,-1005,-1003,-1001, -998, -994, -990, -985, -980, -974, -968, -961, -954, -946,
  -937, -928, -918, -908, -897, -885, -873, -861, -848, -834, -820, -805, -790, -774, -758, -741,
  -724, -707, -689, -670, -651, -631, -611, -591, -570, -549, -527, -505, -483, -461, -438, -415,
  -392, -368, -345, -321, -297, -273, -249, -224, -200, -175, -150, -125, -100,  -75,  -50,  -25,
};

// ---- Fast 256-point Integer Radix-2 FFT (~0.15 ms on 75 MHz RV32IM!) ----

static uint32_t isqrt32(uint32_t v) {
  uint32_t r = 0, bit = 1u << 30;
  while (bit > v) bit >>= 2;
  while (bit) {
    if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
    else r >>= 1;
    bit >>= 2;
  }
  return r;
}

static void run_fft256(const int16_t *ring, uint16_t wr, uint8_t out[FFT_BINS]) {
  int32_t re[FFT_N], im[FFT_N];
  int start = (int)((wr - FFT_N) & (AN_N - 1));

  // Bit-reversed load + Hann window via sin256 (0.5 * (1 - cos(2*pi*i/256)))
  for (int i = 0; i < FFT_N; i++) {
    uint32_t rev = 0;
    for (int b = 0; b < 8; b++) rev = (rev << 1) | ((i >> b) & 1);
    int32_t w = 1024 - sin256[(i + 64) & 255]; // 0..2048
    int32_t s = ring[(start + i) & (AN_N - 1)];
    re[rev] = (s * w) >> 13; // scale cleanly into +/-4096
    im[rev] = 0;
  }

  // Iterative Cooley-Tukey Radix-2 butterfly (8 stages)
  for (int len = 2; len <= FFT_N; len <<= 1) {
    int half = len >> 1;
    int step = FFT_N / len;
    for (int i = 0; i < FFT_N; i += len) {
      int ang = 0;
      for (int j = 0; j < half; j++) {
        int32_t wr_ = sin256[(ang + 64) & 255];
        int32_t wi_ = -sin256[ang & 255];
        int u = i + j;
        int v = u + half;
        int32_t tr = (re[v] * wr_ - im[v] * wi_) >> 10;
        int32_t ti = (re[v] * wi_ + im[v] * wr_) >> 10;
        re[v] = re[u] - tr;
        im[v] = im[u] - ti;
        re[u] += tr;
        im[u] += ti;
        ang += step;
      }
    }
  }

  // Convert linear magnitude to crisp OCP-style dynamic height (0..255):
  // Slight high-frequency tilt (+k/24) like OCP's fftanalyseall so highs sparkle cleanly!
  for (int k = 0; k < FFT_BINS; k++) {
    int32_t rr = re[k] >> 4;
    int32_t ii = im[k] >> 4;
    uint32_t mag = isqrt32((uint32_t)(rr * rr + ii * ii));
    // Gentle treble boost & linear-sqrt hybrid curve (noise floor = 0, real peaks shoot high!)
    uint32_t boosted = (mag * (uint32_t)(24 + (k >> 1))) >> 5;
    int val = (int)((isqrt32(boosted * 90u) * 255u) / 260u);
    if (k == 0) val >>= 2; // tame DC bin
    if (val < 6) val = 0;  // clean black silence floor
    if (val > 255) val = 255;
    // Fast attack, smooth OCP decay
    if (val >= out[k]) out[k] = (uint8_t)val;
    else if (out[k] > 18) out[k] = (uint8_t)(out[k] - 18);
    else out[k] = 0;
  }
}

// ---- Palettes ----

static void set_pal_rgb6(int bank, int idx, int r6, int g6, int b6) {
  if (r6 < 0) r6 = 0; else if (r6 > 63) r6 = 63;
  if (g6 < 0) g6 = 0; else if (g6 > 63) g6 = 63;
  if (b6 < 0) b6 = 0; else if (b6 > 63) b6 = 63;
  uint32_t r = (uint32_t)((r6 << 2) | (r6 >> 4));
  uint32_t g = (uint32_t)((g6 << 2) | (g6 >> 4));
  uint32_t b = (uint32_t)((b6 << 2) | (b6 >> 4));
  R_PAL(bank, idx) = 0xF0000000u | (r << 16) | (g << 8) | b;
}

/* ---- color themes: the 16 text colors (C_*) of the whole UI. Every screen paints by C_*
 * index, so a theme is these 16 RGB values: slot 0 is the background, 1 the bars and the
 * selector, 7 the text, 15 the strongest text. The monochrome ones keep the brightness order of
 * the DOS colors. A light theme turns it around (a white background, dark text on light bars),
 * and gets the analyzer gradients starting from white and darker note dots (entries 16+). ---- */
#define THEME_COUNT 7
static const char *const theme_names[THEME_COUNT] = {
  "Classic DOS", "Midnight", "Solarized", "Amber CRT", "Green CRT", "Paper White", "Light Modern"
};
static const uint8_t theme_light[THEME_COUNT] = { 0, 0, 0, 0, 0, 0, 1 };
static const uint32_t theme_rgb[THEME_COUNT][16] = {
  { 0x000000, 0x0000AA, 0x00AA00, 0x00AAAA, 0xAA0000, 0xAA00AA, 0xAA5500, 0xAAAAAA,
    0x555555, 0x5555FF, 0x55FF55, 0x55FFFF, 0xFF5555, 0xFF55FF, 0xFFFF55, 0xFFFFFF },
  { 0x0B0F1A, 0x1F3A5F, 0x2E8B57, 0x2A9D98, 0xB0413E, 0x8E4EA8, 0xB5832A, 0xB8C2CC,
    0x56606B, 0x5C9CF5, 0x7AD67A, 0x6FE3E3, 0xF07178, 0xD79AF5, 0xFFD866, 0xF5F7FA },
  { 0x002B36, 0x0F4C5C, 0x859900, 0x2AA198, 0xDC322F, 0xD33682, 0xB58900, 0x93A1A1,
    0x586E75, 0x268BD2, 0xB3CC33, 0x5FD7D7, 0xFF6E67, 0x8F94E0, 0xE6C94C, 0xFDF6E3 },
  { 0x000000, 0x3A2600, 0x7A5200, 0x8C5E00, 0x664400, 0x7A5200, 0x8C5E00, 0xB37800,
    0x6E4A00, 0x9E6A00, 0xD99100, 0xD99100, 0xB37800, 0xC28200, 0xF2A200, 0xFFB000 },
  { 0x000000, 0x0B3A16, 0x187A30, 0x1C8C38, 0x146628, 0x187A30, 0x1C8C38, 0x26B34A,
    0x176128, 0x209E40, 0x2ED957, 0x2ED957, 0x26B34A, 0x2AC250, 0x33F260, 0x40FF6A },
  { 0x101010, 0x34343A, 0x6E6E6E, 0x7E7E7E, 0x5C5C5C, 0x6E6E6E, 0x7E7E7E, 0xA8A8A8,
    0x5A5A5A, 0x909090, 0xD0D0D0, 0xD0D0D0, 0xA8A8A8, 0xBCBCBC, 0xE8E8E8, 0xFFFFFF },
  /* light, in the spirit of VS Code Light Modern: #3B3B3B text, #005FB8 accent */
  { 0xFFFFFF, 0xBFD9F2, 0x388A34, 0x0F7C80, 0xA1260D, 0xAF00DB, 0x795E26, 0x3B3B3B,
    0x767676, 0x005FB8, 0x2E7D32, 0x0E7490, 0xCD3131, 0x9C27B0, 0x9A6700, 0x1F1F1F },
};
static int theme = 0;

static void cp_load_palette(int bank) {
  for (int i = 0; i < 16; i++) R_PAL(bank, i) = 0xF0000000u | theme_rgb[theme][i];

  // OCP Fire palette (cpigraph.c plStripePal1 = 0)
  for (int i = 0; i < 16; i++) set_pal_rgb6(bank, PAL_FIRE_BASE + i, 0, 0, i * 2);
  for (int i = 0; i < 32; i++) set_pal_rgb6(bank, PAL_FIRE_BASE + 16 + i, i * 2, 0, 31 - i);
  for (int i = 0; i < 16; i++) set_pal_rgb6(bank, PAL_FIRE_BASE + 48 + i, 63, i * 4, 0);

  // OCP Cyan/Green/White palette (cpigraph.c plStripePal1 = 3)
  for (int i = 0; i < 16; i++) set_pal_rgb6(bank, PAL_CYAN_BASE + i, 0, 0, i * 2);
  for (int i = 0; i < 32; i++) set_pal_rgb6(bank, PAL_CYAN_BASE + 16 + i, 0, i * 2, 31 - i);
  for (int i = 0; i < 16; i++) set_pal_rgb6(bank, PAL_CYAN_BASE + 48 + i, i * 4, 63, i * 4);

  // OCP Gray + Red peak (cpigraph.c plStripePal1 = 5)
  for (int i = 0; i < 60; i++) set_pal_rgb6(bank, PAL_GRAY_BASE + i, i, i, i);
  for (int i = 60; i < 64; i++) set_pal_rgb6(bank, PAL_GRAY_BASE + i, 63, 0, 0);

  if (theme_light[theme]) {
    /* the quiet end of every gradient is the background: white fading into the ramp's blue
     * (Fire, Cyan), and the gray ramp runs from white to black */
    for (int i = 0; i < 16; i++) {
      int w = 63 - 63 * i / 16, bl = 63 - 32 * i / 16;
      set_pal_rgb6(bank, PAL_FIRE_BASE + i, w, w, bl);
      set_pal_rgb6(bank, PAL_CYAN_BASE + i, w, w, bl);
    }
    for (int i = 0; i < 60; i++) set_pal_rgb6(bank, PAL_GRAY_BASE + i, 63 - i, 63 - i, 63 - i);
  }

  static const uint32_t dot_rgb[16] = {
    0x55FFFF, 0x55FF55, 0xFFFF55, 0xFF5555,
    0xFF55FF, 0x5588FF, 0x00FFAA, 0xFFAA44,
    0xAAFF55, 0xFF66AA, 0x88AAFF, 0x44DDFF,
    0xFFDD66, 0xAA66FF, 0x66FF99, 0xFFFFFF,
  };
  for (int i = 0; i < 16; i++) {
    uint32_t c = dot_rgb[i];
    if (theme_light[theme]) {
      /* on white: the dot ~55 % as bright, its dim shade a pastel */
      R_PAL(bank, PAL_DOT_BASE + i * 2)     = 0xF0000000u | (((c >> 1) & 0x7F7F7Fu) + ((c >> 4) & 0x0F0F0Fu));
      R_PAL(bank, PAL_DOT_BASE + i * 2 + 1) = 0xF0000000u | (((c >> 1) & 0x7F7F7Fu) | 0x808080u);
    } else {
      R_PAL(bank, PAL_DOT_BASE + i * 2)     = 0xF0000000u | c;
      R_PAL(bank, PAL_DOT_BASE + i * 2 + 1) = 0xF0000000u | ((c >> 1) & 0x7F7F7Fu);
    }
  }
  pal_loaded[bank] = 1;
}

static uint8_t cur_grad_base(void) {
  int p = graph_pal % 3;
  return p == 0 ? PAL_FIRE_BASE : p == 1 ? PAL_CYAN_BASE : PAL_GRAY_BASE;
}

static void cp_target(int bank) {
  cbank = bank ? 1 : 0;
  cfb = cbank ? FB1 : FB0;
  gfx_target(cbank);
  if (!pal_loaded[cbank]) cp_load_palette(cbank);
}

static void invalidate_area_cells(int r0, int r1) {
  if (r0 < 0) r0 = 0;
  if (r1 >= ROWS_SCR) r1 = ROWS_SCR - 1;
  for (int r = r0; r <= r1; r++) memset(scr_cells[cbank][r], 0, sizeof(scr_cells[cbank][r]));
}

// ---- Fast 32-bit pixel & shadow-buffered text primitives ----

static inline void px_set(int x, int y, uint8_t c) {
  if ((unsigned)x < FB_W && (unsigned)y < FB_H) cfb[y * FB_W + x] = c;
}

static void px_fill(int x, int y, int w, int h, uint8_t c) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > FB_W) w = FB_W - x;
  if (y + h > FB_H) h = FB_H - y;
  if (w <= 0 || h <= 0) return;
  uint32_t c4 = (uint32_t)c * 0x01010101u;
  for (int j = 0; j < h; j++) {
    if (cur_idle && w >= 256 && (j & 31) == 31) cur_idle();
    volatile uint8_t *p = cfb + (y + j) * FB_W + x;
    int i = 0;
    for (; i < w && ((uintptr_t)(p + i) & 3); i++) p[i] = c;
    for (; i + 4 <= w; i += 4) *(volatile uint32_t *)(p + i) = c4;
    for (; i < w; i++) p[i] = c;
  }
}

static void px_line_clip(int x0, int y0, int x1, int y1, uint8_t c, int xmin, int ymin, int xmax, int ymax) {
  int dx = x1 - x0; if (dx < 0) dx = -dx;
  int dy = y1 - y0; if (dy < 0) dy = -dy;
  int sx = x0 < x1 ? 1 : -1;
  int sy = y0 < y1 ? 1 : -1;
  int err = dx - dy;
  for (;;) {
    if (x0 >= xmin && x0 <= xmax && y0 >= ymin && y0 <= ymax) cfb[y0 * FB_W + x0] = c;
    if (x0 == x1 && y0 == y1) break;
    int e2 = err << 1;
    if (e2 > -dy) { err -= dy; x0 += sx; }
    if (e2 < dx)  { err += dx; y0 += sy; }
  }
}

static const uint32_t nib_mask[16] = {
  0x00000000u, 0xFF000000u, 0x00FF0000u, 0xFFFF0000u,
  0x0000FF00u, 0xFF00FF00u, 0x00FFFF00u, 0xFFFFFF00u,
  0x000000FFu, 0xFF0000FFu, 0x00FF00FFu, 0xFFFF00FFu,
  0x0000FFFFu, 0xFF00FFFFu, 0x00FFFFFFu, 0xFFFFFFFFu,
};

static void cp_putc(int col, int row, uint16_t ch, uint8_t fg, uint8_t bg) {
  if ((unsigned)col >= COLS || (unsigned)row >= ROWS_SCR) return;
  if (ch >= VGA_CYR_BASE + VGA_CYR_COUNT) ch = '?';
  uint32_t packed = 0x80000000u | ((uint32_t)bg << 20) | ((uint32_t)fg << 12) | (uint32_t)ch;
  if (scr_cells[cbank][row][col] == packed) return;
  scr_cells[cbank][row][col] = packed;

  const uint8_t *g = (ch < 256u) ? vga_font_8x12[ch] : vga_cyr_8x12[ch - VGA_CYR_BASE];
  uint32_t fg4 = (uint32_t)fg * 0x01010101u;
  uint32_t bg4 = (uint32_t)bg * 0x01010101u;
  uint32_t xfg = fg4 ^ bg4;
  volatile uint32_t *p = (volatile uint32_t *)(cfb + (row * VGA_FH) * FB_W + col * VGA_FW);
  for (int j = 0; j < VGA_FH; j++) {
    uint8_t bits = g[j];
    p[0] = bg4 ^ (xfg & nib_mask[bits >> 4]);
    p[1] = bg4 ^ (xfg & nib_mask[bits & 15]);
    p += FB_W / 4;
  }
}

// Decode one UTF-8 character (with raw CP437 passthrough for non-UTF-8 UI bytes like 0xFA)
static uint16_t cp_utf8_next(const char **ps) {
  const uint8_t *p = (const uint8_t *)(*ps);
  uint8_t b0 = p[0];
  if (b0 < 0x80u) {
    *ps = (const char *)(p + 1);
    return b0;
  }
  uint32_t cp = 0;
  int adv = 0;
  if ((b0 & 0xE0u) == 0xC0u && (p[1] & 0xC0u) == 0x80u) {
    cp = (((uint32_t)b0 & 0x1Fu) << 6) | (p[1] & 0x3Fu);
    if (cp >= 0x80u) adv = 2;
  } else if ((b0 & 0xF0u) == 0xE0u && (p[1] & 0xC0u) == 0x80u && (p[2] & 0xC0u) == 0x80u) {
    cp = (((uint32_t)b0 & 0x0Fu) << 12) | (((uint32_t)p[1] & 0x3Fu) << 6) | (p[2] & 0x3Fu);
    if (cp >= 0x800u) adv = 3;
  } else if ((b0 & 0xF8u) == 0xF0u && (p[1] & 0xC0u) == 0x80u && (p[2] & 0xC0u) == 0x80u && (p[3] & 0xC0u) == 0x80u) {
    cp = (((uint32_t)b0 & 0x07u) << 18) | (((uint32_t)p[1] & 0x3Fu) << 12) | (((uint32_t)p[2] & 0x3Fu) << 6) | (p[3] & 0x3Fu);
    if (cp >= 0x10000u) adv = 4;
  }
  if (!adv) {
    *ps = (const char *)(p + 1);
    return b0; // raw CP437 UI glyph (e.g. 0xFA dot)
  }
  *ps = (const char *)(p + adv);

  if (cp >= 0x0410u && cp <= 0x044Fu) return (uint16_t)(VGA_CYR_BASE + (cp - 0x0410u));
  if (cp == 0x0401u) return (uint16_t)(VGA_CYR_BASE + 64u); // Ё
  if (cp == 0x0451u) return (uint16_t)(VGA_CYR_BASE + 65u); // ё
  switch (cp) {
    case 0x0404u: return 'E'; case 0x0454u: return 'e'; // Є/є
    case 0x0406u: case 0x0407u: return 'I';            // І/Ї
    case 0x0456u: case 0x0457u: return 'i';            // і/ї
    case 0x040Eu: return (uint16_t)(VGA_CYR_BASE + 19u); // Ў -> У
    case 0x045Eu: return (uint16_t)(VGA_CYR_BASE + 51u); // ў -> у
    case 0x0490u: return (uint16_t)(VGA_CYR_BASE + 3u);  // Ґ -> Г
    case 0x0491u: return (uint16_t)(VGA_CYR_BASE + 35u); // ґ -> г
    case 0x00A0u: return ' ';
    case 0x00ABu: return 0xAE; // «
    case 0x00BBu: return 0xAF; // »
    case 0x00C4u: return 0x8E; case 0x00E4u: return 0x84; // Ä/ä
    case 0x00D6u: return 0x99; case 0x00F6u: return 0x94; // Ö/ö
    case 0x00DCu: return 0x9A; case 0x00FCu: return 0x81; // Ü/ü
    case 0x00DFu: return 0xE1; // ß
    case 0x00C9u: return 0x90; case 0x00E9u: return 0x82; // É/é
    case 0x00E8u: return 0x8A; case 0x00EAu: return 0x88; // è/ê
    case 0x00E0u: return 0x85; case 0x00E1u: return 0xA0; case 0x00E2u: return 0x83;
    case 0x00D1u: return 0xA5; case 0x00F1u: return 0xA4; // Ñ/ñ
    case 0x00F3u: return 0xA2; case 0x00FAu: return 0xA3; case 0x00EDu: return 0xA1;
    case 0x2013u: case 0x2014u: case 0x2212u: return '-';
    case 0x2018u: case 0x2019u: return '\'';
    case 0x201Cu: case 0x201Du: return '"';
    case 0x2026u: return '.';
    case 0x2116u: return '#'; // №
    default: return '?';
  }
}

static int cp_utf8_len(const char *s) {
  int n = 0;
  if (!s) return 0;
  while (*s) { (void)cp_utf8_next(&s); n++; }
  return n;
}

static void cp_puts(int col, int row, const char *s, uint8_t fg, uint8_t bg) {
  if (!s) return;
  while (*s && col < COLS) cp_putc(col++, row, cp_utf8_next(&s), fg, bg);
}

static void cp_putn_off(int col, int row, const char *s, int skip, int n, uint8_t fg, uint8_t bg) {
  const char *p = s;
  if (p) {
    while (skip > 0 && *p) { (void)cp_utf8_next(&p); skip--; }
  }
  int i = 0;
  for (; i < n && p && *p && col + i < COLS; i++)
    cp_putc(col + i, row, cp_utf8_next(&p), fg, bg);
  for (; i < n && col + i < COLS; i++)
    cp_putc(col + i, row, ' ', fg, bg);
}

static void cp_putn(int col, int row, const char *s, int n, uint8_t fg, uint8_t bg) {
  cp_putn_off(col, row, s, 0, n, fg, bg);
}

static void cp_fill_cells(int col, int row, int n, uint16_t ch, uint8_t fg, uint8_t bg) {
  for (int i = 0; i < n && col + i < COLS; i++) cp_putc(col + i, row, ch, fg, bg);
}

static void cp_put_u(int col, int row, uint32_t v, int digits, uint8_t fg, uint8_t bg) {
  char b[16];
  u2s(b, v, digits);
  cp_puts(col, row, b, fg, bg);
}

static void cp_put_hex2(int col, int row, uint8_t v, uint8_t fg, uint8_t bg) {
  static const char hx[] = "0123456789ABCDEF";
  cp_putc(col, row, (uint8_t)hx[v >> 4], fg, bg);
  cp_putc(col + 1, row, (uint8_t)hx[v & 15], fg, bg);
}

static void cp_note_str(uint8_t note, char out[4]) {
  static const char *names[12] = {
    "C-", "C#", "D-", "D#", "E-", "F-", "F#", "G-", "G#", "A-", "A#", "B-"
  };
  if (note == 0 || note > 119) {
    out[0] = '.'; out[1] = '.'; out[2] = '.'; out[3] = 0;
    return;
  }
  int oct = note / 12;
  int semi = note % 12;
  out[0] = names[semi][0];
  out[1] = names[semi][1];
  out[2] = (char)('0' + (oct % 10));
  out[3] = 0;
}

static char *fmt_time(char *p, uint32_t sec) {
  p = u2s(p, sec / 60u, 2);
  *p++ = ':';
  p = u2s(p, sec % 60u, 2);
  return p;
}

static char *fmt_size(char *p, uint32_t sz) {
  if (sz >= 1048576u) {
    p = u2s(p, sz / 1048576u, 0);
    *p++ = '.';
    p = u2s(p, (sz % 1048576u) * 10u / 1048576u, 1);
    *p++ = 'M'; *p = 0;
  } else if (sz >= 1024u) {
    p = u2s(p, sz / 1024u, 0);
    *p++ = 'K'; *p = 0;
  } else {
    p = u2s(p, sz, 0);
    *p++ = 'B'; *p = 0;
  }
  return p;
}

static uint8_t ocp_file_color(const char *name) {
  if (!name) return C_LGRAY;
  const char *dot = NULL;
  for (const char *s = name; *s; s++) if (*s == '.') dot = s;
  if (!dot) return C_LGRAY;
  if (str_ieq(dot, ".mod") || str_ieq(dot, ".wow") || str_ieq(dot, ".nst") ||
      str_ieq(dot, ".m15") || str_ieq(dot, ".flt")) return C_LGRN;
  if (str_ieq(dot, ".xm")  || str_ieq(dot, ".mdl") || str_ieq(dot, ".rtm")) return C_YEL;
  if (str_ieq(dot, ".s3m") || str_ieq(dot, ".ptm") || str_ieq(dot, ".imf") ||
      str_ieq(dot, ".gdm") || str_ieq(dot, ".psm") || str_ieq(dot, ".j2b")) return C_LCYN;
  if (str_ieq(dot, ".it")  || str_ieq(dot, ".umx") || str_ieq(dot, ".dbm")) return C_LMAG;
  if (str_ieq(dot, ".stm") || str_ieq(dot, ".mtm") || str_ieq(dot, ".669") ||
      str_ieq(dot, ".ult") || str_ieq(dot, ".far") || str_ieq(dot, ".okt") ||
      str_ieq(dot, ".med") || str_ieq(dot, ".mmd0") || str_ieq(dot, ".mmd1") ||
      str_ieq(dot, ".mmd2") || str_ieq(dot, ".mmd3") || str_ieq(dot, ".amf") ||
      str_ieq(dot, ".stx") || str_ieq(dot, ".digi") || str_ieq(dot, ".sfx") ||
      str_ieq(dot, ".liq") || str_ieq(dot, ".dtm") || str_ieq(dot, ".emod") ||
      str_ieq(dot, ".fnk") || str_ieq(dot, ".sym") || str_ieq(dot, ".mgt") ||
      str_ieq(dot, ".xmf")) return C_GRN;
  if (str_ieq(dot, ".sid")) return C_LRED;
  if (str_ieq(dot, ".pt3") || str_ieq(dot, ".pt2") || str_ieq(dot, ".stc") ||
      str_ieq(dot, ".pt1") || str_ieq(dot, ".asc") ||
      str_ieq(dot, ".sqt") || str_ieq(dot, ".psc") || str_ieq(dot, ".stp") ||
      str_ieq(dot, ".vtx") || str_ieq(dot, ".psg") || str_ieq(dot, ".ym") ||
      str_ieq(dot, ".vt2") || str_ieq(dot, ".txt") || str_ieq(dot, ".ftc") ||
      str_ieq(dot, ".gtr") || str_ieq(dot, ".st3") || str_ieq(dot, ".fym") ||
      str_ieq(dot, ".ts")  || str_ieq(dot, ".mtc") || str_ieq(dot, ".ay") ||
      str_ieq(dot, ".daw")) return C_CYN;
  if (str_ieq(dot, ".tfc") || str_ieq(dot, ".tfd") || str_ieq(dot, ".tfm") ||
      str_ieq(dot, ".tf0") || str_ieq(dot, ".tfe")) return C_LCYN;
  if (str_ieq(dot, ".cop") || str_ieq(dot, ".fur") || str_ieq(dot, ".dmf")) return C_LGRN;
  if (str_ieq(dot, ".ahx") || str_ieq(dot, ".hvl")) return C_GRN;
  if (str_ieq(dot, ".nsf") || str_ieq(dot, ".nsfe") || str_ieq(dot, ".spc") ||
      str_ieq(dot, ".gbs") || str_ieq(dot, ".sap")  || str_ieq(dot, ".hes") ||
      str_ieq(dot, ".kss") || str_ieq(dot, ".gym")  || str_ieq(dot, ".mdx") ||
      str_ieq(dot, ".sndh") || str_ieq(dot, ".sc68") || str_ieq(dot, ".fc") ||
      str_ieq(dot, ".fc13") || str_ieq(dot, ".fc14") || str_ieq(dot, ".smod") ||
      str_ieq(dot, ".bp")   || str_ieq(dot, ".bp3")  || str_ieq(dot, ".tfmx") ||
      str_ieq(dot, ".mdat")) return C_LBLU;
  if (str_ieq(dot, ".vgm") || str_ieq(dot, ".vgz") || str_ieq(dot, ".s98") ||
      str_ieq(dot, ".dro") || str_ieq(dot, ".raw") || str_ieq(dot, ".wlf") ||
      str_ieq(dot, ".cmf") || str_ieq(dot, ".hsc") || str_ieq(dot, ".rad") ||
      str_ieq(dot, ".amd") || str_ieq(dot, ".sa2") || str_ieq(dot, ".sat") ||
      str_ieq(dot, ".lds") || str_ieq(dot, ".d00") || str_ieq(dot, ".a2m")) return C_YEL;
  if (str_ieq(dot, ".mid") || str_ieq(dot, ".midi") || str_ieq(dot, ".rmi") ||
      str_ieq(dot, ".mus") || str_ieq(dot, ".xmi")) return C_LRED;
  if (str_ieq(dot, ".sf2")) return C_LMAG;
  if (str_ieq(dot, ".rom")) return C_LCYN;
  if (str_ieq(dot, ".wav") || str_ieq(dot, ".mp3") || str_ieq(dot, ".flac") || str_ieq(dot, ".ogg")) return C_WHT;
  if (str_ieq(dot, ".m3u") || str_ieq(dot, ".ayl")) return C_LBLU;
  return C_LGRAY;
}

// ---- Crisp pixel-rendered OCP bidirectional volume bars (6x7 px squares, exact xmchan.c colors!) ----
// Exact xmchan.c drawlongvolbar color ramp (16 segments per side):
//   inner 6: C_BLU, next 4: C_LBLU, next 4: C_LCYN, outer 2: C_WHT
static uint8_t ocp_bar_color(int d, int half) {
  int pos16 = (d * 16) / half;
  if (pos16 < 5)  return C_BLU;
  if (pos16 < 10) return C_LBLU;
  if (pos16 < 14) return C_LCYN;
  return C_WHT;
}

static void ocp_draw_bidir_px(int slot, int cx_px, int row, int half, int lv, int rv, int full) {
  // Scale so normal musical volume reaches Cyan/White (0..200 -> 0..half)
  int nl = (lv * half + 95) / 190;
  int nr = (rv * half + 95) / 190;
  if (nl > half) nl = half;
  if (nr > half) nr = half;
  if (!full && (prev_bidir_l[slot] < 0 || prev_bidir_r[slot] < 0)) full = 1;
  if (!full && prev_bidir_l[slot] == nl && prev_bidir_r[slot] == nr) return;

  int y = row * VGA_FH + 3;
  int step = 8; // 6 px crisp square + 2 px clean black gap
  if (full) {
    px_fill(cx_px - half * step - 2, row * VGA_FH, (half * 2) * step + 6, VGA_FH, C_BLK);
    px_fill(cx_px, row * VGA_FH + 1, 1, VGA_FH - 2, C_DGRAY);
  }
  int pl = full ? 0 : prev_bidir_l[slot];
  int pr = full ? 0 : prev_bidir_r[slot];

  // Left side (grows leftward from cx_px)
  if (full) {
    for (int d = 0; d < half; d++) {
      int x = cx_px - 2 - (d + 1) * step + 2;
      px_fill(x, y, 6, 6, d < nl ? ocp_bar_color(d, half) : C_BLK);
    }
  } else if (nl > pl) {
    for (int d = pl; d < nl; d++) {
      int x = cx_px - 2 - (d + 1) * step + 2;
      px_fill(x, y, 6, 6, ocp_bar_color(d, half));
    }
  } else if (nl < pl) {
    for (int d = nl; d < pl; d++) {
      int x = cx_px - 2 - (d + 1) * step + 2;
      px_fill(x, y, 6, 6, C_BLK);
    }
  }

  // Right side (grows rightward from cx_px)
  if (full) {
    for (int d = 0; d < half; d++) {
      int x = cx_px + 3 + d * step;
      px_fill(x, y, 6, 6, d < nr ? ocp_bar_color(d, half) : C_BLK);
    }
  } else if (nr > pr) {
    for (int d = pr; d < nr; d++) {
      int x = cx_px + 3 + d * step;
      px_fill(x, y, 6, 6, ocp_bar_color(d, half));
    }
  } else if (nr < pr) {
    for (int d = nr; d < pr; d++) {
      int x = cx_px + 3 + d * step;
      px_fill(x, y, 6, 6, C_BLK);
    }
  }

  prev_bidir_l[slot] = (int8_t)nl;
  prev_bidir_r[slot] = (int8_t)nr;
}

// ---- Crisp pixel-rendered OCP Stereo FFT Analyzer (exact cpianal.c style with thin separated columns!) ----
// Upper half = Left channel (grows UP from middle baseline)
// Lower half = Right channel (grows DOWN mirrored from middle baseline — iconic OCP stereo analyzer!)
// Thin 6px bars with 2px black separation + 1px horizontal LED slots so it looks razor-sharp like DOS VGA!

// Exact OCP poutput-swtext.c swtext_drawbar() color thirds (COLSET0..COLSET3 from cpianal.c!)
static uint8_t ocp_spec_row_color(int y, int hmax) {
  int yh1 = (hmax + 2) / 3;
  int yh2 = (hmax * 2 + 1) / 3;
  int pal = graph_pal & 3;
  if (pal == 0) {
    // OCP COLSET0 = 0x090B0A: bottom LGRN, middle LCYN, top LBLU
    return y < yh1 ? C_LGRN : (y < yh2 ? C_LCYN : C_LBLU);
  } else if (pal == 1) {
    // OCP COLSET1 = 0x0C0E0A: bottom LGRN, middle YEL, top LRED
    return y < yh1 ? C_LGRN : (y < yh2 ? C_YEL : C_LRED);
  } else if (pal == 2) {
    // OCP COLSET2 = 0x070707: classic gray
    return C_LGRAY;
  } else {
    // OCP COLSET3 = 0x0A0A0A: classic green
    return C_LGRN;
  }
}

static void ocp_draw_bar_span(int x, int bar_w, int y0, int y1, int hmax, int origin, int dir) {
  int yh1 = (hmax + 2) / 3;
  int yh2 = (hmax * 2 + 1) / 3;
  int bounds[4] = { 0, yh1, yh2, hmax + 1 };
  for (int seg = 0; seg < 3; seg++) {
    int b0 = y0 > bounds[seg] ? y0 : bounds[seg];
    int b1 = y1 < bounds[seg + 1] ? y1 : bounds[seg + 1];
    if (b0 >= b1) continue;
    uint8_t col = ocp_spec_row_color(b0, hmax);
    int top = (dir < 0) ? (origin - b1) : (origin + b0);
    px_fill(x, top, bar_w, b1 - b0, col);
  }
}

static void ocp_draw_fft_stereo(int x0, int y0, int h_total, int nbars, int step_x, int bar_w, int stereo_mirror, int full) {
  if (nbars > 128) nbars = 128;
  if (full) {
    px_fill(x0, y0, nbars * step_x, h_total, C_BLK);
    for (int i = 0; i < 128; i++) { prev_bar_l[i] = 0; prev_bar_r[i] = 0; prev_bar_m[i] = 0; }
    if (stereo_mirror) {
      int mid = y0 + h_total / 2;
      px_fill(x0, mid, nbars * step_x, 1, C_DGRAY);
    }
    if (cur_idle) cur_idle();
  }

  if (stereo_mirror) {
    int mid = y0 + h_total / 2;
    int half_h = h_total / 2 - 2;
    for (int i = 0; i < nbars; i++) {
      if (cur_idle && (i & 7) == 7) cur_idle();
      int bin = 1 + (i * 95) / (nbars > 1 ? nbars - 1 : 1);
      int hl = (fft_l[bin] * half_h) / 255;
      int hr = (fft_r[bin] * half_h) / 255;
      int pl = prev_bar_l[i];
      int pr = prev_bar_r[i];
      int x = x0 + i * step_x;

      // Exact OCP swtext_drawbar: smooth solid vertical bars with 1px black column separator!
      if (hl > pl) {
        ocp_draw_bar_span(x, bar_w, pl, hl, half_h, mid, -1);
      } else if (hl < pl) {
        px_fill(x, mid - pl, bar_w, pl - hl, C_BLK);
      }
      prev_bar_l[i] = (int16_t)hl;

      if (hr > pr) {
        ocp_draw_bar_span(x, bar_w, pr, hr, half_h, mid + 1, +1);
      } else if (hr < pr) {
        px_fill(x, mid + 1 + hr, bar_w, pr - hr, C_BLK);
      }
      prev_bar_r[i] = (int16_t)hr;
    }
  } else {
    int base_y = y0 + h_total - 1;
    int max_h = h_total - 2;
    for (int i = 0; i < nbars; i++) {
      if (cur_idle && (i & 7) == 7) cur_idle();
      int bin = 1 + (i * 95) / (nbars > 1 ? nbars - 1 : 1);
      int val = ((int)fft_l[bin] + (int)fft_r[bin]) >> 1;
      int h = (val * max_h) / 255;
      int ph = prev_bar_m[i];
      int x = x0 + i * step_x;
      if (h > ph) {
        ocp_draw_bar_span(x, bar_w, ph, h, max_h, base_y + 1, -1);
      } else if (h < ph) {
        px_fill(x, base_y - ph + 1, bar_w, ph - h, C_BLK);
      }
      prev_bar_m[i] = (int16_t)h;
    }
  }
}

// ---- Telemetry ingestion ----

static void reset_visual_deltas(void) {
  for (int i = 0; i < 128; i++) { prev_bar_l[i] = 0; prev_bar_r[i] = 0; prev_bar_m[i] = 0; }
  for (int i = 0; i < MAX_CH + MAX_INS + 2; i++) { prev_bidir_l[i] = -1; prev_bidir_r[i] = -1; }
  stripe_x = 0;
  for (int c = 0; c < MAX_CH; c++) { dot_prev_x[c] = -1; dot_prev_r[c] = 0; }
  scope_has_prev = 0;
  memset(ch_scope_drawn, 0, sizeof(ch_scope_drawn));
  memset(phase_valid, 0, sizeof(phase_valid));
  phase_wr = 0;
  memset(wurf_valid, 0, sizeof(wurf_valid));
  wurf_wr = 0;
  trk_drawn_ord = -1;
  trk_drawn_row = -1;
}

static void reset_track_state(void) {
  memset(ch_st, 0, sizeof(ch_st));
  for (int c = 0; c < MAX_CH; c++) ch_st[c].pan = ((c & 3) == 1 || (c & 3) == 2) ? 185 : 70;
  memset(ins_st, 0, sizeof(ins_st));
  memset(ins_names, 0, sizeof(ins_names));
  ins_names_loaded = 0;
  has_live_chan = 0;
  pat_cache_rows = 0;
  pat_cache_ord = pat_cache_pat = pat_cache_choff = -1;
  trk_ch_off = 0;
  memset(fft_l, 0, sizeof(fft_l));
  memset(fft_r, 0, sizeof(fft_r));
  last_note_seq = info_note_seq();
  vu_l_disp = vu_r_disp = 0;
  reset_visual_deltas();
}

static const char *ocp_fx_str6(uint8_t fx) {
  switch (fx) {
    case FMT_FX_PORTA_UP:   return "porta\x18";
    case FMT_FX_PORTA_DN:   return "porta\x19";
    case FMT_FX_PORTA_NOTE: return "porta\x0D";
    case FMT_FX_VIBRATO:    return "vibrat";
    case FMT_FX_TREMOLO:    return "tremol";
    case FMT_FX_ARPEGGIO:   return "arpegg";
    case FMT_FX_VOLSL_UP:   return "volsl\x18";
    case FMT_FX_VOLSL_DN:   return "volsl\x19";
    case FMT_FX_FVOLSL_UP:  return "fvol\x18 ";
    case FMT_FX_FVOLSL_DN:  return "fvol\x19 ";
    case FMT_FX_FPORTA_UP:  return "fport\x18";
    case FMT_FX_FPORTA_DN:  return "fport\x19";
    case FMT_FX_PANSLIDE:   return "pansl ";
    case FMT_FX_RETRIG:     return "retrig";
    case FMT_FX_TREMOR:     return "tremor";
    case FMT_FX_OFFSET:     return "offset";
    case FMT_FX_DELAY:      return "delay ";
    case FMT_FX_CUT:        return "cut   ";
    case FMT_FX_PAN:        return "pan   ";
    case FMT_FX_VIB_VOL:    return "vib+vs";
    case FMT_FX_PORTA_VOL:  return "prt+vs";
    case FMT_FX_PANBRELLO:  return "panbrl";
    case FMT_FX_SPEED:      return "speed ";
    case FMT_FX_JUMP:       return "jump  ";
    case FMT_FX_ENVPOS:     return "envpos";
    default:                return "      ";
  }
}

static void ocp_pan_str5(uint8_t pan, char out[6]) {
  int pos = ((int)pan * 4 + 127) / 255;
  if (pos < 0) pos = 0; else if (pos > 4) pos = 4;
  for (int i = 0; i < 5; i++) out[i] = (char)0xFA;
  static const char pchr[5] = { 'L', 'l', 'C', 'r', 'R' };
  out[pos] = pchr[pos];
  out[5] = 0;
}

static void ingest_telemetry(const player_view_t *v) {
  // Run our ultra-fast 256-pt integer stereo FFT on live 48 kHz DAC tap!
  if (v->now && v->playing && !v->paused) {
    uint16_t wr = an_wr;
    run_fft256(an_buf_l, wr, fft_l);
    if (cur_idle) cur_idle();
    run_fft256(an_buf_r, wr, fft_r);
  } else {
    for (int k = 0; k < FFT_BINS; k++) {
      fft_l[k] = fft_l[k] > 16 ? (uint8_t)(fft_l[k] - 16) : 0;
      fft_r[k] = fft_r[k] > 16 ? (uint8_t)(fft_r[k] - 16) : 0;
    }
  }

  uint32_t seq = info_note_seq();
  if (seq != last_note_seq) {
    uint32_t diff = seq - last_note_seq;
    if (diff > INFO_NOTE_RING) diff = INFO_NOTE_RING;
    info_note_t tmp[INFO_NOTE_RING];
    int n = info_notes(tmp, INFO_NOTE_RING);
    int start = n - (int)diff;
    if (start < 0) start = 0;
    for (int i = start; i < n; i++) {
      int c = tmp[i].ch;
      if (c < MAX_CH) {
        ch_st[c].note = tmp[i].note;
        ch_st[c].ins = tmp[i].ins;
        ch_st[c].vol = tmp[i].vol;
        ch_st[c].age = 0;
        ch_st[c].active = 1;
        uint8_t boost = tmp[i].vol ? (uint8_t)(tmp[i].vol >= 64 ? 255 : tmp[i].vol * 4) : 200;
        if (boost > ch_st[c].vu) ch_st[c].vu = boost;
      }
      int ins = tmp[i].ins;
      if (ins >= 1 && ins <= MAX_INS) {
        ins_info_t *ii = &ins_st[ins - 1];
        ii->last_note = tmp[i].note;
        ii->last_ch = (uint8_t)c;
        ii->level = tmp[i].vol ? (uint8_t)(tmp[i].vol >= 64 ? 255 : tmp[i].vol * 4) : 200;
        if (ii->hits < 9999) ii->hits++;
      }
    }
    last_note_seq = seq;
  }

  for (int i = 0; i < MAX_INS; i++) {
    if (ins_st[i].level > 8) ins_st[i].level -= 8;
    else ins_st[i].level = 0;
  }

  // Load real sample / instrument names once per track (only after loading completes!)
  if (v->now && !v->loading && !ins_names_loaded) {
    for (int i = 0; i < MAX_INS; i++)
      fpga_inst_name(i + 1, ins_names[i], (int)sizeof(ins_names[i]));
    ins_names_loaded = 1;
  }

  // Pull live pan, volume, active voice & effect from MOD/S3M/XM/IT engines
  fmt_chan_state_t live[MAX_CH];
  int nlive = v->now ? fpga_chan_state(live, MAX_CH) : 0;
  has_live_chan = (nlive > 0);
  for (int c = 0; c < nlive; c++) {
    ch_st[c].pan = live[c].pan;
    if (live[c].active) {
      ch_st[c].vol = live[c].vol;
      if (live[c].ins) ch_st[c].ins = live[c].ins;
      ch_st[c].active = 1;
      ch_st[c].age = 0;
    }
    if (live[c].fx_kind != FMT_FX_NONE) {
      ch_st[c].fx_kind = live[c].fx_kind;
      ch_st[c].fx_hold = 6;
    } else if (ch_st[c].fx_hold > 0) {
      ch_st[c].fx_hold--;
      if (ch_st[c].fx_hold == 0) ch_st[c].fx_kind = FMT_FX_NONE;
    }
  }

  for (int c = 0; c < MAX_CH; c++) {
    uint8_t mv = v->now ? v->vu[c] : 0;
    if (mv >= ch_st[c].vu) ch_st[c].vu = mv;
    else if (ch_st[c].vu > 7) ch_st[c].vu -= 7;
    else ch_st[c].vu = 0;

    // L/R levels derived from live channel panning (pan 0=left .. 128=center .. 255=right)
    int p = ch_st[c].pan;
    int vl = (ch_st[c].vu * (300 - p)) >> 8;
    int vr = (ch_st[c].vu * (44 + p)) >> 8;
    if (vl > 255) vl = 255;
    if (vr > 255) vr = 255;
    ch_st[c].vu_l = (uint8_t)vl;
    ch_st[c].vu_r = (uint8_t)vr;

    if (ch_st[c].age < 600) ch_st[c].age++;
    if (ch_st[c].vu == 0 && ch_st[c].age > 90) ch_st[c].active = 0;

    if (ch_st[c].vu > 0 && ch_st[c].ins >= 1 && ch_st[c].ins <= MAX_INS) {
      ins_info_t *ii = &ins_st[ch_st[c].ins - 1];
      if (ch_st[c].vu > ii->level) ii->level = ch_st[c].vu;
      if (ch_st[c].note) ii->last_note = ch_st[c].note;
      ii->last_ch = (uint8_t)c;
    }
  }

  int pl = v->now ? (int)v->peak_l : 0;
  int pr = v->now ? (int)v->peak_r : 0;
  if (pl < 0) pl = -pl;
  if (pr < 0) pr = -pr;
  int lv = (pl * 255) / 24000; if (lv > 255) lv = 255;
  int rv = (pr * 255) / 24000; if (rv > 255) rv = 255;
  if (lv > vu_l_disp) vu_l_disp = lv; else if (vu_l_disp > 14) vu_l_disp -= 14; else vu_l_disp = 0;
  if (rv > vu_r_disp) vu_r_disp = rv; else if (vu_r_disp > 14) vu_r_disp -= 14; else vu_r_disp = 0;
}

// ---- Header (rows 0..4) & Footer (row 49) ----

static void draw_header(const player_view_t *v, int full) {
  cp_puts(0, 0, "  Cubic Player 1.3 (Karabas Edition)       ", C_WHT, C_BLU);
  if (v->hw_mixer_kind == 2)      cp_putn(43, 0, "[HW]", 7, C_LGRN, C_BLU);
  else if (v->hw_mixer_kind == 1) cp_putn(43, 0, "[SW]", 7, C_LCYN, C_BLU);
  else                            cp_putn(43, 0, v->hw_mixer_mode ? " HW " : " SW ", 7, C_LGRAY, C_BLU);
  char ftag[12];
  if (v->now && v->format && v->format[0]) {
    if (str_ieq(v->format, "mid") || str_ieq(v->format, "midi") || str_ieq(v->format, "rmi")) {
      str_cpy(ftag, v->midi_using_sf2 ? "[MID:SF2]" : "[MID:SAM]");
    } else {
      ftag[0] = '[';
      int i = 0;
      for (; v->format[i] && i < 6; i++) {
        char ch = v->format[i];
        ftag[1 + i] = (ch >= 'a' && ch <= 'z') ? (char)(ch - 32) : ch;
      }
      ftag[1 + i] = ']'; ftag[2 + i] = 0;
    }
  } else ftag[0] = 0;
  cp_putn(50, 0, ftag, 10, v->midi_using_sf2 ? C_LCYN : C_YEL, C_BLU);

  const char *st = !v->now ? "stopped" : v->loading ? "loading" : v->paused ? "paused " : "playing";
  uint8_t stc = !v->now ? C_LGRAY : v->loading ? C_YEL : v->paused ? C_LRED : C_LCYN;
  cp_putn(60, 0, st, 12, stc, C_BLU);

  cp_puts(72, 0, "      time: ", C_LGRAY, C_BLU);
  char tb[20], *q = tb;
  q = fmt_time(q, v->elapsed);
  if (v->total && v->total < 3600u) { *q++ = '/'; q = fmt_time(q, v->total); }
  else { q = str_cpy(q, "/--:--"); }
  cp_putn(84, 0, tb, 16, C_WHT, C_BLU);

  // Row 1: Authentic OCP cpiface.c volume/pan/bal + title line
  cp_puts(0, 1, "  vol: ", C_LBLU, C_BLK);
  int va = (v->volume + 2) >> 2;
  if (va > 16) va = 16;
  for (int i = 0; i < 16; i++)
    cp_putc(7 + i, 1, i < va ? 0xFE : 0xFA, i < va ? C_WHT : C_LBLU, C_BLK);
  cp_puts(23, 1, "  srnd: ", C_LBLU, C_BLK);
  cp_putc(31, 1, 'o', C_WHT, C_BLK);
  cp_puts(32, 1, "  pan: ", C_LBLU, C_BLK);
  cp_putc(39, 1, 'l', C_WHT, C_BLK);
  cp_puts(40, 1, "\xFA\xFA\xFAm\xFA\xFA\xFA", C_LGRAY, C_BLK);
  cp_putc(47, 1, 'r', C_WHT, C_BLK);
  cp_puts(48, 1, "  title: ", C_LBLU, C_BLK);
  if (v->now && v->title && v->title[0]) {
    int tlen = cp_utf8_len(v->title);
    int toff = 0;
    if (tlen > 43) {
      int max_off = tlen - 43;
      uint32_t step = (R_US / 220000u) % (uint32_t)(max_off + 18);
      if (step <= 8u) toff = 0;
      else if (step < (uint32_t)(8 + max_off)) toff = (int)(step - 8u);
      else toff = max_off;
    }
    cp_putn_off(57, 1, v->title, toff, 43, C_WHT, C_BLK);
  } else {
    cp_putn(57, 1, "---", 43, C_DGRAY, C_BLK);
  }

  // Row 2: Stream info (rate / bitrate or bit depth / channels) for MP3/FLAC/OGG/WAV,
  // or tracker pos/pat/row/spd/bpm for module & chip formats.
  if (v->now && v->sample_rate > 0u) {
    char rb[20], *rq = rb;
    uint32_t khz = v->sample_rate / 1000u;
    uint32_t d1  = (v->sample_rate % 1000u) / 100u;
    rq = u2s(rq, khz, 0);
    *rq++ = '.';
    *rq++ = (char)('0' + d1);
    str_cpy(rq, "kHz");

    int col = 0;
    cp_puts(col, 2, "  rate: ", C_LBLU, C_BLK); col += 8;
    cp_puts(col, 2, rb, C_WHT, C_BLK); col += str_len(rb);
    if (v->bitrate > 0u) {
      char bb[16], *bq = bb;
      bq = u2s(bq, (uint32_t)v->bitrate, 0);
      str_cpy(bq, "kbps");
      cp_puts(col, 2, "  br: ", C_LBLU, C_BLK); col += 6;
      cp_puts(col, 2, bb, C_LCYN, C_BLK); col += str_len(bb);
    } else if (v->bits > 0u) {
      char bb[16], *bq = bb;
      bq = u2s(bq, (uint32_t)v->bits, 0);
      str_cpy(bq, "-bit");
      cp_puts(col, 2, "  bit: ", C_LBLU, C_BLK); col += 7;
      cp_puts(col, 2, bb, C_LCYN, C_BLK); col += str_len(bb);
    }
    const char *chs = (v->channels == 1) ? "Mono" : "Stereo";
    cp_puts(col, 2, "  ch: ", C_LBLU, C_BLK); col += 6;
    cp_puts(col, 2, chs, C_WHT, C_BLK); col += str_len(chs);
    if (col < 55) cp_fill_cells(col, 2, 55 - col, ' ', C_BLK, C_BLK);
  } else {
    cp_puts(0, 2, "  pos: ", C_LBLU, C_BLK);
    cp_put_hex2(7, 2, (uint8_t)(v->now ? v->order : 0), C_WHT, C_BLK);
    cp_putc(9, 2, '/', C_DGRAY, C_BLK);
    int slen = v->now ? v->song_len : 0;
    if (slen > 255) slen = 255;
    cp_put_hex2(10, 2, (uint8_t)slen, C_LGRAY, C_BLK);
    cp_puts(12, 2, "  pat: ", C_LBLU, C_BLK);
    cp_put_hex2(19, 2, (uint8_t)(v->now ? v->pattern : 0), C_WHT, C_BLK);
    cp_puts(21, 2, "  row: ", C_LBLU, C_BLK);
    cp_put_hex2(28, 2, (uint8_t)(v->now ? v->row : 0), C_LCYN, C_BLK);
    cp_puts(30, 2, "/3F  spd: ", C_LBLU, C_BLK);
    cp_put_u(40, 2, (uint32_t)(v->now ? v->speed : 0), 2, C_WHT, C_BLK);
    cp_puts(42, 2, "  bpm: ", C_LBLU, C_BLK);
    cp_put_u(49, 2, (uint32_t)(v->now ? v->bpm : 0), 3, C_WHT, C_BLK);
    cp_puts(52, 2, "   ", C_BLK, C_BLK);
  }

  cp_putc(55, 2, '[', C_DGRAY, C_BLK);
  int pw = 42, pfill = 0;
  if (v->now && v->song_len > 0) {
    pfill = (v->order * pw) / v->song_len;
    if (pfill > pw) pfill = pw;
  } else if (v->now && v->has_pos && v->total_pos) {
    pfill = (int)((uint64_t)v->cur * (uint64_t)pw / v->total_pos);
    if (pfill > pw) pfill = pw;
  }
  for (int i = 0; i < pw; i++)
    cp_putc(56 + i, 2, i < pfill ? 0xFE : 0xFA, i < pfill ? C_LBLU : C_DGRAY, C_BLK);
  cp_putc(56 + pw, 2, ']', C_DGRAY, C_BLK);
  cp_putc(99, 2, ' ', C_BLK, C_BLK);

  // Row 3: Crisp pixel Master Stereo Meter + hotkeys
  cp_puts(0, 3, "  master  ", C_LBLU, C_BLK);
  ocp_draw_bidir_px(MAX_CH + MAX_INS, 240, 3, 18, vu_l_disp, vu_r_disp, full);
  cp_puts(51, 3, "   keys: ", C_DGRAY, C_BLK);
  static const struct { int m; char k; } hk[] = {
    {MODE_FILES,'f'}, {MODE_CHANNELS,'c'}, {MODE_TRACK,'t'}, {MODE_INSTR,'i'},
    {MODE_NOTEDOTS,'n'}, {MODE_SPECTRUM,'g'}, {MODE_SCOPE,'o'}, {MODE_PHASE,'p'}, {MODE_WURFEL,'w'}
  };
  int kx = 60;
  for (unsigned i = 0; i < sizeof(hk)/sizeof(hk[0]); i++) {
    int act = (cur_mode == hk[i].m);
    cp_putc(kx++, 3, (uint8_t)hk[i].k, act ? C_WHT : C_CYN, act ? C_BLU : C_BLK);
    cp_putc(kx++, 3, ' ', C_BLK, C_BLK);
  }
  cp_putn(kx, 3, "m:mix F1:hlp F2:cfg", COLS - kx, C_DGRAY, C_BLK);

  // Row 4: Section divider
  static const char *mnames[MODE_COUNT] = {
    "   file selector ",
    "   channels ",
    "   track view ",
    "   instruments ",
    "   note dots ",
    "   graphic spectrum analyser ",
    "   oscilloscopes ",
    "   phase graph ",
    "   wurfel mode ",
  };
  const char *mn = v->help_open  ? "   help: controls & supported formats (F1 / H / Esc to close) " :
                   v->setup_open ? "   sound banks & midi synth setup (F2 / Esc) " : mnames[cur_mode];
  int ml = str_len(mn);
  cp_puts(0, 4, mn, C_LBLU, C_BLK);
  cp_fill_cells(ml, 4, COLS - ml, 0xC4, C_BLU, C_BLK);
}

static void draw_footer(const player_view_t *v) {
  cp_putc(0, FOOT_ROW, ' ', C_LGRAY, C_BLU);
  cp_putn(1, FOOT_ROW, v->status ? v->status : "", 40, C_WHT, C_BLU);
  cp_putn(41, FOOT_ROW, v->mix ? v->mix : "", 20, C_LCYN, C_BLU);
  cp_putn(61, FOOT_ROW, v->user_list ? " Del:Rem Sh+Up/Dn:Move S:Save L:Back"
                                     : " F1:Help [/]:Sub Bksp:Up F12:Rst ", 39, C_LGRAY, C_BLU);
}

static void clear_area(void) {
  if (!area_precleared) {
    px_fill(0, AREA_Y, FB_W, AREA_H, C_BLK);
    if (cur_idle) cur_idle();
  }
  area_precleared = 0;
  invalidate_area_cells(AREA_ROW, FOOT_ROW - 1);
  reset_visual_deltas();
}

// ---- Mode 0: [F] File Selector ----

static int calc_marq_off(const fs_entry_t *e, int max_cols) {
  if (!e || !e->name) return 0;
  int len = cp_utf8_len(e->name);
  if (len <= max_cols) return 0;
  int over = len - max_cols;
  uint32_t dt_ms = (uint32_t)(R_US - marq_t0) / 1000u;
  uint32_t scroll_ms = (uint32_t)over * 140u;
  uint32_t cycle = 900u + scroll_ms + 1000u;
  uint32_t ph = dt_ms % cycle;
  if (ph < 900u) return 0;
  if (ph < 900u + scroll_ms) return (int)((ph - 900u) / 140u);
  return over;
}

// The size column: empty for a playlist entry whose size is not known (it comes from a path).
static void entry_size_str(const fs_entry_t *e, char sb[12]) {
  if (e->path && !e->size) sb[0] = 0;
  else fmt_size(sb, e->size);
}

static void draw_file_row(const player_view_t *v, int idx) {
  if (idx < v->top || idx >= v->top + FILE_LIST_ROWS) return;
  int r = 7 + (idx - v->top);
  int sel = (idx == v->sel);
  uint8_t bg = sel ? C_BLU : C_BLK;
  if (idx < 0 || idx >= v->nent) {
    cp_fill_cells(1, r, 63, ' ', C_LGRAY, bg);
    return;
  }
  const fs_entry_t *e = &v->ent[idx];
  int now = v->user_list && idx == v->user_play;     // My Playlist: the entry that plays
  cp_putc(1, r, (now || sel) ? 0x10 : ' ', now ? C_LGRN : C_WHT, bg);
  if (e->dir) {
    int off = sel ? marq_off : 0;
    cp_puts(2, r, "<DIR> ", sel ? C_WHT : C_LCYN, bg);
    cp_putn_off(8, r, e->name, off, 56, sel ? C_WHT : C_YEL, bg);
  } else {
    uint8_t fg = sel ? C_WHT : now ? C_LGRN : ocp_file_color(e->name);
    char sb[12];
    if (v->user_list) sb[0] = 0;                     // .m3u stores paths only: keep all playlist rows uniform
    else entry_size_str(e, sb);
    int sl = str_len(sb);
    int cols = 61 - sl;
    int off = sel ? marq_off : 0;
    cp_putn_off(2, r, e->name, off, cols, fg, bg);
    cp_puts(63 - sl, r, sb, sel ? C_LCYN : C_DGRAY, bg);
    cp_putc(63, r, ' ', fg, bg);
  }
}

// My Playlist: move the "now playing" mark when the track changes or stops.
static void sync_play_mark(const player_view_t *v) {
  if (cur_mode != MODE_FILES) return;
  int up = v->user_list ? v->user_play : -1;
  if (up == last_user_play) return;
  int old = last_user_play;
  last_user_play = up;
  draw_file_row(v, old);
  draw_file_row(v, up);
}

static void tick_sel_marquee(const player_view_t *v) {
  if (cur_mode != MODE_FILES || !v || v->sel < 0 || v->sel >= v->nent) return;
  const fs_entry_t *e = &v->ent[v->sel];
  int cols;
  if (e->dir) {
    cols = 56;
  } else {
    char sb[12];
    entry_size_str(e, sb);
    cols = 61 - str_len(sb);
  }
  int noff = calc_marq_off(e, cols);
  if (noff != marq_off) {
    marq_off = noff;
    draw_file_row(v, v->sel);
  }
}

static void draw_files_side_static(void) {
  cp_puts(67, 6, "CUBIC PLAYER 1.3 KEYS  ", C_LBLU, C_BLK);
  cp_fill_cells(66, 7, 33, 0xC4, C_BLU, C_BLK);
  static const char *help[] = {
    " f  file selector",
    " c  channels (long / short)",
    " t  track view (centered)",
    " i  instruments",
    " n  note dots (dot/cone/bar)",
    " g  graphic spectrum (2 modes)",
    " a  cycle analyzer palette",
    " o  oscilloscopes (chan/stereo)",
    " p  stereo phase graph",
    " w  wurfel 3d mode",
    " m  mixer (HW FPGA / SW CPU)",
    " F1/H full help  |  F2 banks",
    " fmt",
    " l  edit .m3u (ins/del/shift/s)",
  };
  for (unsigned i = 0; i < sizeof(help) / sizeof(help[0]); i++) {
    if (i == 12) {
      cp_puts(67, 8 + (int)i, "fmt: ", C_DGRAY, C_BLK);
      cp_puts(72, 8 + (int)i, "MOD ", C_LGRN, C_BLK);
      cp_puts(76, 8 + (int)i, "XM ",  C_YEL,  C_BLK);
      cp_puts(79, 8 + (int)i, "S3M ", C_LCYN, C_BLK);
      cp_puts(83, 8 + (int)i, "IT ",  C_LMAG, C_BLK);
      cp_puts(86, 8 + (int)i, "SID ", C_LRED, C_BLK);
      cp_puts(90, 8 + (int)i, "AY",   C_CYN,  C_BLK);
    } else if (help[i][0] == ' ' && help[i][1] != ' ' && help[i][2] == ' ') {
      cp_putc(67, 8 + (int)i, (uint8_t)help[i][1], C_WHT, C_BLK);
      cp_puts(69, 8 + (int)i, help[i] + 2, C_LGRAY, C_BLK);
    } else {
      cp_puts(67, 8 + (int)i, help[i], C_LGRAY, C_BLK);
    }
  }
  cp_puts(67, 22, "stereo fft spectrum", C_LBLU, C_BLK);
  cp_fill_cells(66, 23, 33, 0xC4, C_BLU, C_BLK);
}

static void draw_files_rows_only(const player_view_t *v, int path_changed) {
  if (path_changed) {
    cp_fill_cells(2, 5, 60, 0xC4, C_BLU, C_BLK);
    cp_puts(2, 5, v->user_list ? " PL: " : " SD2:", C_LCYN, C_BLK);
    const char *path = v->path ? v->path : "/";
    int pl = cp_utf8_len(path);
    int pskip = (pl > 52) ? (pl - 52) : 0;
    cp_putn_off(7, 5, path, pskip, 55, C_WHT, C_BLK);
    cp_puts(58, 6, v->user_list ? "    " : "size", C_LBLU, C_BLK);
    str_ncpy(last_path, v->path ? v->path : "", sizeof(last_path));
  }
  marq_t0 = R_US;
  marq_off = 0;
  for (int i = 0; i < FILE_LIST_ROWS; i++) {
    if (cur_idle && (i & 7) == 7) cur_idle();
    draw_file_row(v, v->top + i);
  }
  last_list_gen = v->list_gen;
  last_user_play = v->user_list ? v->user_play : -1;
  char cnt[24], *q = str_cpy(cnt, " ");
  q = u2s(q, (uint32_t)(v->nent > 0 ? v->sel + 1 : 0), 0);
  *q++ = '/';
  q = u2s(q, (uint32_t)v->nent, 0);
  str_cpy(q, " ");
  cp_fill_cells(3, 47, 14, 0xC4, C_BLU, C_BLK);
  cp_puts(3, 47, cnt, C_LCYN, C_BLK);
  last_top = v->top;
  last_sel = v->sel;
}

static void draw_files_full(const player_view_t *v) {
  clear_area();
  cp_putc(0, 5, 0xDA, C_BLU, C_BLK);
  cp_fill_cells(1, 5, 63, 0xC4, C_BLU, C_BLK);
  cp_putc(64, 5, 0xBF, C_BLU, C_BLK);
  cp_puts(2, 5, v->user_list ? " PL: " : " SD2:", C_LCYN, C_BLK);
  const char *path = v->path ? v->path : "/";
  int pl = cp_utf8_len(path);
  int pskip = (pl > 52) ? (pl - 52) : 0;
  cp_putn_off(7, 5, path, pskip, 55, C_WHT, C_BLK);
  marq_t0 = R_US;
  marq_off = 0;

  cp_putc(0, 6, 0xB3, C_BLU, C_BLK);
  cp_puts(2, 6, "filename", C_LBLU, C_BLK);
  cp_puts(58, 6, v->user_list ? "    " : "size", C_LBLU, C_BLK);
  cp_putc(64, 6, 0xB3, C_BLU, C_BLK);

  for (int i = 0; i < FILE_LIST_ROWS; i++) {
    if (cur_idle && (i & 7) == 7) cur_idle();
    cp_putc(0, 7 + i, 0xB3, C_BLU, C_BLK);
    draw_file_row(v, v->top + i);
    cp_putc(64, 7 + i, 0xB3, C_BLU, C_BLK);
  }
  cp_putc(0, 47, 0xC0, C_BLU, C_BLK);
  cp_fill_cells(1, 47, 63, 0xC4, C_BLU, C_BLK);
  cp_putc(64, 47, 0xD9, C_BLU, C_BLK);

  char cnt[24], *q = str_cpy(cnt, " ");
  q = u2s(q, (uint32_t)(v->nent > 0 ? v->sel + 1 : 0), 0);
  *q++ = '/';
  q = u2s(q, (uint32_t)v->nent, 0);
  str_cpy(q, " ");
  cp_puts(3, 47, cnt, C_LCYN, C_BLK);

  draw_files_side_static();
  ocp_draw_fft_stereo(67 * VGA_FW, 24 * VGA_FH, 23 * VGA_FH, 48, 5, 4, 1, 1);
  last_list_gen = v->list_gen;
  last_user_play = v->user_list ? v->user_play : -1;
  last_top = v->top;
  last_sel = v->sel;
  str_ncpy(last_path, v->path ? v->path : "", sizeof(last_path));
}

// ---- Mode 1: [C] Authentic OCP Channels + Crisp Stereo FFT Analyzer ----

static void draw_channels(const player_view_t *v, int full) {
  int nch = v->now && v->channels > 0 ? v->channels : 4;
  if (nch > MAX_CH) nch = MAX_CH;
  int use_short = chan_short || (nch > 18);

  if (full) clear_area();

  if (!use_short) {
    int shown = nch > 18 ? 18 : nch;
    int spec_r = 6 + shown + 2;
    if (full) {
      cp_puts(1, 5, "ch in sample / instrument        not vo  pan   effect               left / right volume (ocp)", C_LBLU, C_BLK);
      cp_puts(1, spec_r - 1, "  spectrum analyser, step: 187Hz, max: 18000Hz, stereo (a:pal c:short) ", C_LBLU, C_BLK);
      cp_fill_cells(72, spec_r - 1, 28, 0xC4, C_BLU, C_BLK);
    }
    for (int c = 0; c < shown; c++) {
      if (cur_idle && (c & 3) == 3) cur_idle();
      int r = 6 + c;
      ch_info_t *ci = &ch_st[c];
      uint8_t act = ci->vu > 6;
      cp_put_u(1, r, (uint32_t)(c + 1), 2, act ? C_WHT : C_DGRAY, C_BLK);
      cp_putc(3, r, ':', C_DGRAY, C_BLK);
      if (ci->ins) cp_put_hex2(4, r, ci->ins, act ? C_YEL : C_DGRAY, C_BLK);
      else cp_puts(4, r, "--", C_DGRAY, C_BLK);
      const char *sname = (ci->ins >= 1 && ci->ins <= MAX_INS) ? ins_names[ci->ins - 1] : "";
      cp_putn(7, r, sname, 26, act ? C_WHT : (sname[0] ? C_LGRAY : C_DGRAY), C_BLK);
      char ns[4];
      cp_note_str(ci->note, ns);
      cp_puts(34, r, ns, act ? C_LCYN : C_DGRAY, C_BLK);
      if (ci->active) cp_put_u(38, r, ci->vol, 2, act ? C_LGRN : C_DGRAY, C_BLK);
      else cp_puts(38, r, "--", C_DGRAY, C_BLK);
      char pbuf[6];
      ocp_pan_str5(ci->pan, pbuf);
      cp_puts(41, r, pbuf, act ? C_LGRAY : C_DGRAY, C_BLK);
      const char *fx = ocp_fx_str6(ci->fx_kind);
      cp_puts(47, r, fx, (ci->fx_kind != FMT_FX_NONE) ? (act ? C_YEL : C_CYN) : C_DGRAY, C_BLK);
      // 16 + 16 crisp 6x6 squares centered at x=648 px (520..776 px)!
      ocp_draw_bidir_px(c, 648, r, 16, ci->vu_l, ci->vu_r, full);
    }
    int spec_h_px = (FOOT_ROW - spec_r) * VGA_FH - 6;
    if (spec_h_px >= 64) ocp_draw_fft_stereo(16, spec_r * VGA_FH + 2, spec_h_px, 96, 8, 7, 1, full);
  } else {
    if (full) {
      cp_puts(1, 5, "ch in not     L / R", C_LBLU, C_BLK);
      cp_puts(51, 5, "ch in not     L / R", C_LBLU, C_BLK);
      cp_puts(1, 23, "  spectrum analyser, step: 187Hz, max: 18000Hz, stereo ", C_LBLU, C_BLK);
      cp_fill_cells(56, 23, 44, 0xC4, C_BLU, C_BLK);
    }
    for (int c = 0; c < nch; c++) {
      if (cur_idle && (c & 3) == 3) cur_idle();
      int col0 = (c < 16) ? 1 : 51;
      int r = 6 + (c & 15);
      ch_info_t *ci = &ch_st[c];
      uint8_t act = ci->vu > 6;
      cp_put_u(col0, r, (uint32_t)(c + 1), 2, act ? C_WHT : C_DGRAY, C_BLK);
      cp_putc(col0 + 2, r, ':', C_DGRAY, C_BLK);
      if (ci->ins) cp_put_hex2(col0 + 3, r, ci->ins, act ? C_YEL : C_DGRAY, C_BLK);
      else cp_puts(col0 + 3, r, "--", C_DGRAY, C_BLK);
      char ns[4];
      cp_note_str(ci->note, ns);
      cp_puts(col0 + 6, r, ns, act ? C_LCYN : C_DGRAY, C_BLK);
      int cx_px = (col0 + 28) * VGA_FW;
      ocp_draw_bidir_px(c, cx_px, r, 14, ci->vu_l, ci->vu_r, full);
    }
    ocp_draw_fft_stereo(16, 24 * VGA_FH + 2, 24 * VGA_FH - 4, 96, 8, 7, 1, full);
  }
}

// ---- Mode 2: [T] Authentic OCP Full-Screen Track View (Past above, Current in MIDDLE, Future below!) ----

static void draw_track(const player_view_t *v, int full) {
  int total_ch = v->now && v->channels > 0 ? v->channels : 4;
  if (trk_ch_off >= total_ch) trk_ch_off = 0;
  int nch = total_ch - trk_ch_off;
  if (nch > TRK_COLS) nch = TRK_COLS;
  int col_w = 12; // "│C-4 02 64 A03" -> 12 chars per channel (8 * 12 = 96 + 4 = 100!)
  int row_w = 4 + nch * col_w;

  // Unpack current pattern ONCE whenever order/pattern/channel page changes (never cache empty while loading!)
  if (v->now && !v->loading &&
      (pat_cache_rows <= 0 || pat_cache_ord != v->order || pat_cache_pat != v->pattern || pat_cache_choff != trk_ch_off)) {
    pat_cache_rows = fpga_pattern_dump(pat_cache, PAT_MAX_ROWS, trk_ch_off, TRK_COLS);
    if (pat_cache_rows > 0) {
      pat_cache_ord = v->order;
      pat_cache_pat = v->pattern;
      pat_cache_choff = trk_ch_off;
    }
    trk_drawn_row = -1;
  }

  if (full) {
    clear_area();
    cp_puts(0, 5, " rw", C_LBLU, C_BLK);
    for (int c = 0; c < nch; c++) {
      int cx = 4 + c * col_w;
      cp_putc(cx, 5, 0xB3, C_DGRAY, C_BLK);
      cp_puts(cx + 1, 5, "  chan ", C_LBLU, C_BLK);
      cp_put_u(cx + 8, 5, (uint32_t)(trk_ch_off + c + 1), 2, C_WHT, C_BLK);
      cp_putc(cx + 10, 5, ' ', C_BLK, C_BLK);
      cp_putc(cx + 11, 5, ' ', C_BLK, C_BLK);
    }
    if (total_ch > TRK_COLS) cp_puts(80, 5, " ('t':more ch)", C_YEL, C_BLK);
    cp_fill_cells(0, 6, row_w, 0xC4, C_BLU, C_BLK);
    trk_drawn_row = -1;
  }

  if (!full && trk_drawn_ord == v->order && trk_drawn_row == v->row) return;
  trk_drawn_ord = v->order;
  trk_drawn_row = v->row;

  // Full 41-row tracker window (screen rows 7..47):
  //   screen row 27 = MIDDLE = current row v->row!
  //   screen rows 7..26  = v->row - 20 .. v->row - 1 (already played)
  //   screen rows 28..47 = v->row + 1  .. v->row + 20 (upcoming rows of pattern!)
  int top_sr = 7;
  int vis_rows = 41;
  int mid_sr = 27;

  for (int sr = top_sr; sr < top_sr + vis_rows; sr++) {
    if (cur_idle && ((sr - top_sr) & 7) == 7) cur_idle();
    int pr = (v->now ? v->row : 0) + (sr - mid_sr);
    int is_cur = (sr == mid_sr);
    uint8_t bg = is_cur ? C_BLU : C_BLK;

    if (!v->now || pat_cache_rows <= 0 || pr < 0 || pr >= pat_cache_rows) {
      cp_fill_cells(0, sr, row_w, ' ', C_DGRAY, bg);
      if (is_cur) cp_putc(0, sr, 0x10, C_YEL, bg);
      continue;
    }

    int is_beat = ((pr & 3) == 0);
    cp_putc(0, sr, is_cur ? 0x10 : ' ', C_YEL, bg);
    cp_put_hex2(1, sr, (uint8_t)pr, is_cur ? C_WHT : (is_beat ? C_LCYN : C_DGRAY), bg);
    cp_putc(3, sr, ' ', C_DGRAY, bg);

    const fmt_pat_cell_t *prow = &pat_cache[pr * TRK_COLS];
    for (int c = 0; c < nch; c++) {
      int cx = 4 + c * col_w;
      const fmt_pat_cell_t *cl = &prow[c];
      cp_putc(cx, sr, 0xB3, is_cur ? C_LCYN : C_DGRAY, bg);

      // Note (3 chars)
      if (cl->note == 254) {
        cp_puts(cx + 1, sr, "^^^", is_cur ? C_YEL : C_LRED, bg);
      } else if (cl->note >= 1 && cl->note <= 120) {
        char ns[4];
        cp_note_str((uint8_t)(cl->note - 1), ns);
        cp_puts(cx + 1, sr, ns, is_cur ? C_WHT : C_LCYN, bg);
      } else {
        cp_puts(cx + 1, sr, "...", C_DGRAY, bg);
      }
      cp_putc(cx + 4, sr, ' ', C_DGRAY, bg);

      // Instrument (2 hex chars)
      if (cl->ins) cp_put_hex2(cx + 5, sr, cl->ins, is_cur ? C_YEL : C_BRN, bg);
      else cp_puts(cx + 5, sr, "..", C_DGRAY, bg);

      // Volume (2 decimal chars) or blank
      if (cl->vol) {
        uint8_t vv = (uint8_t)(cl->vol - 1);
        cp_put_hex2(cx + 7, sr, vv, is_cur ? C_LGRN : C_GRN, bg);
      } else {
        cp_puts(cx + 7, sr, "..", C_DGRAY, bg);
      }

      // Effect (3 chars: letter + 2 hex)
      if (cl->eff) {
        cp_putc(cx + 9, sr, cl->eff, is_cur ? C_WHT : C_LBLU, bg);
        cp_put_hex2(cx + 10, sr, cl->par, is_cur ? C_LCYN : C_LGRAY, bg);
      } else {
        cp_puts(cx + 9, sr, "...", C_DGRAY, bg);
      }
    }
  }
}

// ---- Mode 3: [I] OCP Instruments (with real sample / instrument names!) ----

static void draw_instr(const player_view_t *v, int full) {
  int nins = v->now && v->samples > 0 ? v->samples : 31;
  if (nins > MAX_INS) nins = MAX_INS;
  int rows_per_col = 40;
  int two_col = (nins > rows_per_col);

  if (full) {
    clear_area();
    if (!two_col) {
      cp_puts(1, 5, "in  sample / instrument name      not ch hits                 level (ocp)", C_LBLU, C_BLK);
    } else {
      cp_puts(1,  5, "in sample / instrument    not    level (ocp)", C_LBLU, C_BLK);
      cp_puts(51, 5, "in sample / instrument    not    level (ocp)", C_LBLU, C_BLK);
    }
    cp_fill_cells(1, 6, 98, 0xC4, C_BLU, C_BLK);
  }

  if (!two_col) {
    for (int i = 0; i < nins && i < rows_per_col; i++) {
      if (cur_idle && (i & 7) == 7) cur_idle();
      int r = 7 + i;
      ins_info_t *ii = &ins_st[i];
      int act = ii->level > 12;
      uint8_t fg = act ? C_WHT : (ii->hits ? C_LGRAY : C_DGRAY);
      cp_put_hex2(1, r, (uint8_t)(i + 1), act ? C_YEL : fg, C_BLK);
      cp_putc(3, r, ':', C_DGRAY, C_BLK);
      const char *nm = ins_names[i];
      cp_putn(5, r, nm, 28, act ? C_WHT : (nm[0] ? (ii->hits ? C_LGRAY : C_CYN) : C_DGRAY), C_BLK);
      if (ii->hits) {
        char ns[4];
        cp_note_str(ii->last_note, ns);
        cp_puts(35, r, ns, act ? C_LCYN : C_CYN, C_BLK);
        cp_put_u(39, r, (uint32_t)(ii->last_ch + 1), 2, fg, C_BLK);
        cp_put_u(42, r, ii->hits, 4, C_DGRAY, C_BLK);
      } else {
        cp_puts(35, r, "... --    0", C_DGRAY, C_BLK);
      }
      ocp_draw_bidir_px(MAX_CH + i, 616, r, 16, ii->level, ii->level, full);
    }
  } else {
    for (int i = 0; i < nins && i < rows_per_col * 2; i++) {
      if (cur_idle && (i & 7) == 7) cur_idle();
      int col0 = (i < rows_per_col) ? 1 : 51;
      int r = 7 + (i % rows_per_col);
      ins_info_t *ii = &ins_st[i];
      int act = ii->level > 12;
      uint8_t fg = act ? C_WHT : (ii->hits ? C_LGRAY : C_DGRAY);
      cp_put_hex2(col0, r, (uint8_t)(i + 1), act ? C_YEL : fg, C_BLK);
      cp_putc(col0 + 2, r, ':', C_DGRAY, C_BLK);
      const char *nm = ins_names[i];
      cp_putn(col0 + 3, r, nm, 22, act ? C_WHT : (nm[0] ? (ii->hits ? C_LGRAY : C_CYN) : C_DGRAY), C_BLK);
      if (ii->hits) {
        char ns[4];
        cp_note_str(ii->last_note, ns);
        cp_puts(col0 + 26, r, ns, act ? C_LCYN : C_CYN, C_BLK);
      } else {
        cp_puts(col0 + 26, r, "...", C_DGRAY, C_BLK);
      }
      int cx_px = (col0 + 39) * VGA_FW;
      ocp_draw_bidir_px(MAX_CH + i, cx_px, r, 8, ii->level, ii->level, full);
    }
  }
}

// ---- Mode 4: [N] Authentic OCP Note Dots (horizontal channel lanes!) ----

static void draw_filled_circle(int cx, int cy, int rad, uint8_t col, int ymin, int ymax) {
  if (rad <= 0) return;
  int rr = rad * rad;
  for (int dy = -rad; dy <= rad; dy++) {
    int y = cy + dy;
    if (y < ymin || y > ymax) continue;
    int dx = 0;
    while ((dx + 1) * (dx + 1) + dy * dy <= rr) dx++;
    px_fill(cx - dx, y, dx * 2 + 1, 1, col);
  }
}

static void draw_notedots(const player_view_t *v, int full) {
  int nch = v->now && v->channels > 0 ? v->channels : 8;
  if (nch > MAX_CH) nch = MAX_CH;
  int lane_y0 = AREA_Y + 18;
  int lane_area_h = AREA_H - 42;
  int dothgt = lane_area_h / nch;
  if (dothgt > 32) dothgt = 32;
  if (dothgt < 12) dothgt = 12;
  int x_left = 32, x_width = 736;

  if (full) {
    clear_area();
    const char *sname = dots_style == 0 ? "dots" : dots_style == 1 ? "stereo cones" : "bars";
    cp_puts(1, 5, " note dots (", C_LBLU, C_BLK);
    cp_puts(13, 5, sname, C_WHT, C_BLK);
    cp_puts(13 + str_len(sname), 5, ") - press 'n' to switch style ", C_LBLU, C_BLK);
    for (int c = 0; c < nch; c++) {
      int cy = lane_y0 + c * dothgt + dothgt / 2;
      int tr = cy / VGA_FH;
      if (tr >= AREA_ROW + 1 && tr < FOOT_ROW - 1) {
        cp_put_u(1, tr, (uint32_t)(c + 1), 2, C_LGRAY, C_BLK);
        cp_put_u(COLS - 3, tr, (uint32_t)(c + 1), 2, C_LGRAY, C_BLK);
      }
      dot_prev_x[c] = -1;
      dot_prev_r[c] = 0;
    }
    int rrow = FOOT_ROW - 1;
    for (int oct = 0; oct < 8; oct++) {
      int ox = x_left + (oct * 12 * x_width) / 96;
      cp_putc(ox / VGA_FW, rrow, 'C', C_LBLU, C_BLK);
      cp_putc(ox / VGA_FW + 1, rrow, (char)('0' + oct), C_LGRAY, C_BLK);
    }
  }

  for (int c = 0; c < nch; c++) {
    int y0 = lane_y0 + c * dothgt;
    int cy = y0 + dothgt / 2;
    int ymax = y0 + dothgt - 1;

    if (dot_prev_x[c] >= 0) {
      int pr = dot_prev_r[c] + 2;
      px_fill(dot_prev_x[c] - pr, y0, pr * 2 + 1, dothgt, C_BLK);
    }
    for (int oct = 0; oct <= 8; oct++) {
      int gx = x_left + (oct * 12 * x_width) / 96;
      if (gx < x_left + x_width) px_set(gx, cy, C_DGRAY);
    }

    ch_info_t *ci = &ch_st[c];
    if (!ci->active || ci->vu < 10 || ci->note == 0 || ci->note >= 96) {
      dot_prev_x[c] = -1;
      dot_prev_r[c] = 0;
      continue;
    }

    int x = x_left + (ci->note * x_width) / 96;
    int maxr = dothgt / 2 - 1;
    if (maxr < 3) maxr = 3;
    int rad = 2 + (ci->vu * (maxr - 2)) / 255;
    uint8_t col = (uint8_t)(PAL_DOT_BASE + ((ci->ins ? (ci->ins - 1) : c) & 15) * 2);
    uint8_t dim = (uint8_t)(col + 1);

    if (dots_style == 0) {
      draw_filled_circle(x, cy, rad, col, y0, ymax);
      if (rad >= 4) draw_filled_circle(x - 1, cy - 1, rad / 3, C_WHT, y0, ymax);
    } else if (dots_style == 1) {
      int rl = 2 + (ci->vu_l * (maxr - 1)) / 255;
      int rr = 2 + (ci->vu_r * (maxr - 1)) / 255;
      for (int l = 0; l < rl; l++) {
        px_fill(x - rl, cy - l, rl - l, 1, col);
        px_fill(x - rl, cy + l, rl - l, 1, dim);
      }
      for (int l = 0; l < rr; l++) {
        px_fill(x + l, cy - l, rr - l, 1, col);
        px_fill(x + l, cy + l, rr - l, 1, dim);
      }
      rad = rl > rr ? rl : rr;
    } else {
      px_fill(x - rad, y0 + 2, rad * 2 + 1, dothgt - 4, col);
    }
    dot_prev_x[c] = (int16_t)x;
    dot_prev_r[c] = (int16_t)rad;
  }
}

// ---- Mode 5: [G] Authentic OCP Graphic Spectrum (128-bin Waterfall Spectrogram + Stereo FFT!) ----

static void draw_spectrum(const player_view_t *v, int full) {
  int sx = 16, sw = 768;
  int sy = AREA_Y + 20, sh = 456;
  uint8_t gbase = cur_grad_base();

  if (full) {
    clear_area();
    const char *gname = graph_mode == 0 ? "ocp 128-bin waterfall spectrogram" : "ocp 128-bin stereo fft";
    const char *pname = graph_pal == 0 ? "fire" : graph_pal == 1 ? "cyan" : "gray+red";
    cp_puts(1, 5, " ", C_LBLU, C_BLK);
    cp_puts(2, 5, gname, C_WHT, C_BLK);
    cp_puts(2 + str_len(gname), 5, " [pal: ", C_LBLU, C_BLK);
    cp_puts(9 + str_len(gname), 5, pname, C_YEL, C_BLK);
    cp_puts(9 + str_len(gname) + str_len(pname), 5, "]  g:mode  a:pal ", C_LBLU, C_BLK);
    for (int i = 0; i < 128; i++)
      px_fill(sx + i * 2, sy + sh + 10, 2, 10, (uint8_t)(gbase + (i >> 1)));
    stripe_x = 0;
  }

  if (graph_mode == 0) {
    if (!v->now || v->paused) return;
    int col_x = sx + stripe_x;
    // 114 bins mapped across 456 px height (4 px per real FFT bin — ultra-crisp harmonics!)
    for (int k = 0; k < 114; k++) {
      int val = ((int)fft_l[k + 1] + (int)fft_r[k + 1]) >> 1;
      int ci = (val * (PAL_GRAD_N - 1)) / 255;
      px_fill(col_x, sy + sh - 4 - k * 4, 2, 4, (uint8_t)(gbase + ci));
    }
    int next_x = (stripe_x + 2) % sw;
    px_fill(sx + next_x, sy, 2, sh, C_WHT);
    stripe_x = next_x;
  } else {
    ocp_draw_fft_stereo(sx, sy, sh, 128, 6, 4, 1, full);
  }
}

// ---- Mode 6: [O] Authentic OCP Oscilloscopes (Per-Channel Grid + Master Stereo Toggle!) ----

static void draw_scope_master(int full) {
  int sx = 16, sw = 768;
  int top_l = AREA_Y + 28, h_ch = 216;
  int mid_l = top_l + h_ch / 2;
  int top_r = top_l + h_ch + 36;
  int mid_r = top_r + h_ch / 2;

  if (full) {
    clear_area();
    cp_puts(1, 5, " oscilloscopes: master stereo (press 'o' for per-channel)", C_LBLU, C_BLK);
    cp_puts(2, 6, "left channel", C_LCYN, C_BLK);
    cp_puts(2, 27, "right channel", C_LGRN, C_BLK);
    scope_has_prev = 0;
  }

  if (scope_has_prev) {
    for (int i = 1; i < SCOPE_N; i++) {
      int x0 = sx + (i - 1) * 4, x1 = sx + i * 4;
      px_line_clip(x0, scope_prev_l[i - 1], x1, scope_prev_l[i], C_BLK, sx, top_l, sx + sw - 1, top_l + h_ch - 1);
      px_line_clip(x0, scope_prev_r[i - 1], x1, scope_prev_r[i], C_BLK, sx, top_r, sx + sw - 1, top_r + h_ch - 1);
    }
  }
  px_fill(sx, mid_l, sw, 1, C_BLU);
  px_fill(sx, mid_r, sw, 1, C_BLU);

  uint16_t wr = an_wr;
  int base = (int)((wr - 320) & (AN_N - 1));
  int trig = base;
  for (int i = 0; i < 128; i++) {
    int p0 = (base + i) & (AN_N - 1);
    int p1 = (base + i + 1) & (AN_N - 1);
    if (an_buf_l[p0] <= 0 && an_buf_l[p1] > 0) { trig = p1; break; }
  }

  for (int i = 0; i < SCOPE_N; i++) {
    int idx = (trig + i) & (AN_N - 1);
    int yl = mid_l - (an_buf_l[idx] * (h_ch / 2 - 4)) / 32768;
    int yr = mid_r - (an_buf_r[idx] * (h_ch / 2 - 4)) / 32768;
    if (yl < top_l) yl = top_l; else if (yl >= top_l + h_ch) yl = top_l + h_ch - 1;
    if (yr < top_r) yr = top_r; else if (yr >= top_r + h_ch) yr = top_r + h_ch - 1;
    if (i > 0) {
      int x0 = sx + (i - 1) * 4, x1 = sx + i * 4;
      px_line_clip(x0, scope_prev_l[i - 1], x1, yl, C_LCYN, sx, top_l, sx + sw - 1, top_l + h_ch - 1);
      px_line_clip(x0, scope_prev_r[i - 1], x1, yr, C_LGRN, sx, top_r, sx + sw - 1, top_r + h_ch - 1);
    }
    scope_prev_l[i] = (int16_t)yl;
    scope_prev_r[i] = (int16_t)yr;
  }
  scope_has_prev = 1;
}

static void draw_scope(const player_view_t *v, int full) {
  if (scope_mode == 1 || !v->now || !has_live_chan) {
    draw_scope_master(full);
    return;
  }

  int nch = v->channels > 0 ? v->channels : 4;
  if (nch > MAX_CH) nch = MAX_CH;
  int gcols, cell_tr;
  if (nch <= 4)       { gcols = 2; cell_tr = 21; }
  else if (nch <= 8)  { gcols = 2; cell_tr = 10; }
  else if (nch <= 12) { gcols = 3; cell_tr = 10; }
  else if (nch <= 16) { gcols = 4; cell_tr = 10; }
  else if (nch <= 24) { gcols = 4; cell_tr = 7;  }
  else                { gcols = 4; cell_tr = 5;  }
  int cell_tc = COLS / gcols;

  if (full) {
    clear_area();
    cp_puts(1, 5, " oscilloscopes: per-channel (press 'o' for master stereo)", C_LBLU, C_BLK);
    for (int c = 0; c < nch; c++) {
      int gc = c % gcols, gr = c / gcols;
      int tc0 = gc * cell_tc;
      int tr0 = 6 + gr * cell_tr;
      int bx = tc0 * VGA_FW + 2;
      int by = (tr0 + 1) * VGA_FH;
      int bw = cell_tc * VGA_FW - 4;
      int bh = (cell_tr - 1) * VGA_FH - 2;
      if (bh > 6) {
        px_fill(bx, by, bw, 1, C_BLU);
        px_fill(bx, by + bh - 1, bw, 1, C_BLU);
        px_fill(bx, by, 1, bh, C_BLU);
        px_fill(bx + bw - 1, by, 1, bh, C_BLU);
        px_fill(bx + 1, by + bh / 2, bw - 2, 1, C_DGRAY);
      }
      ch_scope_drawn[c] = 0;
    }
  }

  int16_t pcm[CH_SCOPE_PTS + 48];
  for (int c = 0; c < nch; c++) {
    if (cur_idle && (c & 3) == 3) cur_idle();
    int gc = c % gcols, gr = c / gcols;
    int tc0 = gc * cell_tc;
    int tr0 = 6 + gr * cell_tr;
    int bx = tc0 * VGA_FW + 2;
    int by = (tr0 + 1) * VGA_FH;
    int bw = cell_tc * VGA_FW - 4;
    int bh = (cell_tr - 1) * VGA_FH - 2;
    if (bh <= 6) continue;

    ch_info_t *ci = &ch_st[c];
    int act = (ci->vu > 6);
    cp_put_u(tc0 + 1, tr0, (uint32_t)(c + 1), 2, act ? C_WHT : C_DGRAY, C_BLK);
    cp_putc(tc0 + 3, tr0, ':', C_DGRAY, C_BLK);
    char ns[4];
    cp_note_str(ci->note, ns);
    cp_puts(tc0 + 4, tr0, ns, act ? C_LCYN : C_DGRAY, C_BLK);
    if (cell_tc >= 25) {
      const char *sname = (ci->ins >= 1 && ci->ins <= MAX_INS) ? ins_names[ci->ins - 1] : "";
      int maxn = cell_tc - 10;
      if (maxn > 22) maxn = 22;
      cp_putn(tc0 + 8, tr0, sname, maxn, act ? C_LGRAY : C_DGRAY, C_BLK);
    }

    int wx0 = bx + 2, ww = bw - 4;
    int wy0 = by + 2, wh = bh - 4;
    int wmid = wy0 + wh / 2;
    int hamp = wh / 2 - 1;
    if (hamp < 2) hamp = 2;

    int got = v->paused ? 0 : fpga_chan_scope(c, pcm, CH_SCOPE_PTS + 48);
    if (got <= 0 && !ch_scope_drawn[c]) continue;

    // Erase previous waveform trace cleanly (zero FB readback!)
    if (ch_scope_drawn[c]) {
      for (int i = 1; i < CH_SCOPE_PTS; i++) {
        int x0 = wx0 + ((i - 1) * (ww - 1)) / (CH_SCOPE_PTS - 1);
        int x1 = wx0 + (i * (ww - 1)) / (CH_SCOPE_PTS - 1);
        px_line_clip(x0, ch_scope_prev[c][i - 1], x1, ch_scope_prev[c][i], C_BLK,
                     wx0, wy0, wx0 + ww - 1, wy0 + wh - 1);
      }
      px_fill(bx + 1, by + bh / 2, bw - 2, 1, C_DGRAY);
    }

    if (got <= 0) {
      ch_scope_drawn[c] = 0;
      continue;
    }

    // Rising zero-crossing trigger for rock-steady OCP oscilloscope display
    int trig = 0;
    for (int i = 0; i < 47; i++) {
      if (pcm[i] <= 0 && pcm[i + 1] > 0) { trig = i + 1; break; }
    }

    uint8_t col = act ? C_LCYN : C_CYN;
    for (int i = 0; i < CH_SCOPE_PTS; i++) {
      int y = wmid - ((int)pcm[trig + i] * hamp) / 32768;
      if (y < wy0) y = wy0; else if (y >= wy0 + wh) y = wy0 + wh - 1;
      if (i > 0) {
        int x0 = wx0 + ((i - 1) * (ww - 1)) / (CH_SCOPE_PTS - 1);
        int x1 = wx0 + (i * (ww - 1)) / (CH_SCOPE_PTS - 1);
        px_line_clip(x0, ch_scope_prev[c][i - 1], x1, y, col,
                     wx0, wy0, wx0 + ww - 1, wy0 + wh - 1);
      }
      ch_scope_prev[c][i] = (int16_t)y;
    }
    ch_scope_drawn[c] = 1;
  }
}

// ---- Mode 7: [P] Authentic OCP Phase Graph (cpiphase.c: Dual L/R s vs ds/dt + Stereo Lissajous!) ----

static void draw_phase_dots(int slot, uint8_t col_l, uint8_t col_r) {
  if (!phase_valid[slot]) return;
  for (int i = 0; i < PHASE_PTS; i++) {
    px_set(phase_x[slot][i], phase_y[slot][i], col_l);
    if (phase_mode == 0) px_set(phase_rx[slot][i], phase_ry[slot][i], col_r);
  }
}

static void draw_phase(const player_view_t *v, int full) {
  int by = AREA_Y + 24;
  int bh = AREA_H - 34;

  if (full) {
    clear_area();
    if (phase_mode == 0) {
      cp_puts(1, 5, " ocp phase graphs: master stereo (s vs ds/dt) - press 'p' for lissajous ", C_LBLU, C_BLK);
      cp_puts(20, 6, "left channel", C_LCYN, C_BLK);
      cp_puts(70, 6, "right channel", C_LGRN, C_BLK);
      px_fill(FB_W / 2, by, 1, bh, C_BLU);
    } else {
      int box = 460, bx = (FB_W - box) / 2;
      cp_puts(1, 5, " stereo lissajous (L vs R) - press 'p' for ocp dual phase ", C_LBLU, C_BLK);
      cp_puts(bx / VGA_FW, 6, "L", C_LCYN, C_BLK);
      cp_puts((bx + box) / VGA_FW - 1, 6, "R", C_LCYN, C_BLK);
      px_fill(bx, by, box, 1, C_BLU);
      px_fill(bx, by + box - 1, box, 1, C_BLU);
      px_fill(bx, by, 1, box, C_BLU);
      px_fill(bx + box - 1, by, 1, box, C_BLU);
    }
  }

  draw_phase_dots(phase_wr, C_BLK, C_BLK);

  uint16_t wr = an_wr;
  if (phase_mode == 0) {
    // Exact cpiphase.c: X = sample[i], Y = (sample[i+1] - sample[i]) for Left & Right side by side!
    int cxl = 200, cxr = 600, cy = by + bh / 2;
    int sx = 180, sy = 200;
    px_fill(cxl, by + 4, 1, bh - 8, C_DGRAY);
    px_fill(cxr, by + 4, 1, bh - 8, C_DGRAY);
    px_fill(16, cy, 368, 1, C_DGRAY);
    px_fill(416, cy, 368, 1, C_DGRAY);

    for (int i = 0; i < PHASE_PTS; i++) {
      int idx0 = (wr - PHASE_PTS - 2 + i) & (AN_N - 1);
      int idx1 = (idx0 + 1) & (AN_N - 1);
      int32_t l0 = v->now ? an_buf_l[idx0] : 0;
      int32_t l1 = v->now ? an_buf_l[idx1] : 0;
      int32_t r0 = v->now ? an_buf_r[idx0] : 0;
      int32_t r1 = v->now ? an_buf_r[idx1] : 0;
      int xl = cxl + (int)((l0 * sx) >> 15);
      int yl = cy  + (int)(((l1 - l0) * sy) >> 14);
      int xr = cxr + (int)((r0 * sx) >> 15);
      int yr = cy  + (int)(((r1 - r0) * sy) >> 14);
      if (xl < 12) xl = 12; else if (xl > 390) xl = 390;
      if (xr < 410) xr = 410; else if (xr > 788) xr = 788;
      if (yl < by + 2) yl = by + 2; else if (yl > by + bh - 3) yl = by + bh - 3;
      if (yr < by + 2) yr = by + 2; else if (yr > by + bh - 3) yr = by + bh - 3;
      phase_x[phase_wr][i] = (int16_t)xl;
      phase_y[phase_wr][i] = (int16_t)yl;
      phase_rx[phase_wr][i] = (int16_t)xr;
      phase_ry[phase_wr][i] = (int16_t)yr;
    }
    phase_valid[phase_wr] = 1;
    static const uint8_t lcol[PHASE_TRAILS] = { C_BLU, C_BLU, C_CYN, C_LCYN, C_WHT };
    static const uint8_t rcol[PHASE_TRAILS] = { C_GRN, C_GRN, C_LGRN, C_YEL, C_WHT };
    for (int k = 1; k <= PHASE_TRAILS; k++) {
      int slot = (phase_wr + k) % PHASE_TRAILS;
      draw_phase_dots(slot, lcol[k - 1], rcol[k - 1]);
    }
  } else {
    int box = 460, bx = (FB_W - box) / 2, cx = bx + box / 2, cy = by + box / 2;
    int scale = box / 2 - 10;
    px_fill(cx, by + 1, 1, box - 2, C_DGRAY);
    px_fill(bx + 1, cy, box - 2, 1, C_DGRAY);
    for (int i = 0; i < PHASE_PTS; i++) {
      int idx = (wr - PHASE_PTS * 2 + i * 2) & (AN_N - 1);
      int32_t l = v->now ? an_buf_l[idx] : 0;
      int32_t r = v->now ? an_buf_r[idx] : 0;
      int x = cx + (int)(((l - r) * scale) / 46340);
      int y = cy - (int)(((l + r) * scale) / 46340);
      if (x < bx + 2) x = bx + 2; else if (x >= bx + box - 2) x = bx + box - 3;
      if (y < by + 2) y = by + 2; else if (y >= by + box - 2) y = by + box - 3;
      phase_x[phase_wr][i] = (int16_t)x;
      phase_y[phase_wr][i] = (int16_t)y;
    }
    phase_valid[phase_wr] = 1;
    uint8_t gbase = cur_grad_base();
    static const uint8_t tstep[PHASE_TRAILS] = { 12, 24, 38, 52, 63 };
    for (int k = 1; k <= PHASE_TRAILS; k++) {
      int slot = (phase_wr + k) % PHASE_TRAILS;
      uint8_t c = (uint8_t)(gbase + tstep[k - 1]);
      draw_phase_dots(slot, c, c);
    }
  }
  phase_wr = (phase_wr + 1) % PHASE_TRAILS;
}

// ---- Mode 8: [W] Wurfel 3D Cube ----

static void project_cube(int cx, int cy, int rad, int ax, int ay, int az, int16_t ox[8], int16_t oy[8]) {
  static const int8_t vtx[8][3] = {
    {-1,-1,-1}, { 1,-1,-1}, { 1, 1,-1}, {-1, 1,-1},
    {-1,-1, 1}, { 1,-1, 1}, { 1, 1, 1}, {-1, 1, 1},
  };
  int sx = sin256[ax & 255], cx_ = sin256[(ax + 64) & 255];
  int sy = sin256[ay & 255], cy_ = sin256[(ay + 64) & 255];
  int sz = sin256[az & 255], cz_ = sin256[(az + 64) & 255];
  for (int i = 0; i < 8; i++) {
    int x = vtx[i][0] * rad, y = vtx[i][1] * rad, z = vtx[i][2] * rad;
    int y1 = (y * cx_ - z * sx) >> 10;
    int z1 = (y * sx + z * cx_) >> 10;
    int x2 = (x * cy_ + z1 * sy) >> 10;
    int z2 = (-x * sy + z1 * cy_) >> 10;
    int x3 = (x2 * cz_ - y1 * sz) >> 10;
    int y3 = (x2 * sz + y1 * cz_) >> 10;
    int persp = 420 + z2;
    if (persp < 80) persp = 80;
    ox[i] = (int16_t)(cx + (x3 * 360) / persp);
    oy[i] = (int16_t)(cy + (y3 * 360) / persp);
  }
}

static void draw_cube_edges(const int16_t px[8], const int16_t py[8], uint8_t col) {
  static const uint8_t edge[12][2] = {
    {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7},
  };
  int ymin = AREA_Y + 4;
  int ymax = AREA_Y + AREA_H - 4;
  for (int e = 0; e < 12; e++) {
    int a = edge[e][0], b = edge[e][1];
    px_line_clip(px[a], py[a], px[b], py[b], col, 16, ymin, FB_W - 17, ymax);
  }
}

static void draw_wurfel(const player_view_t *v, int full) {
  int cx = FB_W / 2, cy = AREA_Y + AREA_H / 2;
  uint8_t gbase = cur_grad_base();
  if (full) clear_area();

  if (wurf_valid[wurf_wr]) {
    draw_cube_edges(wurf_ox[wurf_wr], wurf_oy[wurf_wr], C_BLK);
    draw_cube_edges(wurf_ix[wurf_wr], wurf_iy[wurf_wr], C_BLK);
  }

  int bass = (fft_l[1] + fft_l[2] + fft_r[1] + fft_r[2]) / 4;
  if (bass > 255) bass = 255;

  int rad_outer = 74 + (bass * 38) / 255;
  int rad_inner = 34 + (bass * 18) / 255;
  int spd = v->now && !v->paused ? (2 + bass / 64) : 1;
  w_ax = (w_ax + spd) & 255;
  w_ay = (w_ay + spd + 1) & 255;
  w_az = (w_az + 1) & 255;

  project_cube(cx, cy, rad_outer, w_ax, w_ay, w_az, wurf_ox[wurf_wr], wurf_oy[wurf_wr]);
  project_cube(cx, cy, rad_inner, -w_ax, w_ay + 64, -w_az, wurf_ix[wurf_wr], wurf_iy[wurf_wr]);
  wurf_valid[wurf_wr] = 1;

  static const uint8_t ostep[WURF_TRAILS] = { 10, 20, 30, 42, 54, 63 };
  static const uint8_t istep[WURF_TRAILS] = {  8, 14, 22, 32, 42, 56 };
  for (int k = 1; k <= WURF_TRAILS; k++) {
    int slot = (wurf_wr + k) % WURF_TRAILS;
    if (!wurf_valid[slot]) continue;
    draw_cube_edges(wurf_ox[slot], wurf_oy[slot], (uint8_t)(gbase + ostep[k - 1]));
    draw_cube_edges(wurf_ix[slot], wurf_iy[slot], (uint8_t)(gbase + istep[k - 1]));
  }
  wurf_wr = (wurf_wr + 1) % WURF_TRAILS;
}

// ---- Skin callbacks ----

static int last_setup_voices = -1;

static void draw_setup_sf2_info(const player_view_t *v, int y) {
  char sb[80];
  if (v->sf2_loaded) {
    char *q = str_cpy(sb, "LOADED  ");
    q = u2s(q, v->sf2_size >> 10, 0);
    q = str_cpy(q, " KB  |  ");
    q = u2s(q, (uint32_t)v->sf2_presets, 0);
    q = str_cpy(q, " presets  |  ");
    q = u2s(q, (uint32_t)v->sf2_samples, 0);
    q = str_cpy(q, " samples  |  voices ");
    q = u2s(q, (uint32_t)v->sf2_voices, 0);
    str_cpy(q, "/32");
    cp_putn(22, y, sb, 74, C_LGRN, C_BLK);
    last_setup_voices = v->sf2_voices;
  } else if (v->sf2_path && v->sf2_path[0]) {
    cp_putn(22, y, "saved (will auto-load into SDRAM on next MIDI track)", 74, C_YEL, C_BLK);
    last_setup_voices = -1;
  } else {
    cp_putn(22, y, "not loaded", 74, C_DGRAY, C_BLK);
    last_setup_voices = -1;
  }
}

static void draw_setup(const player_view_t *v, int full) {
  // On 30 Hz live update, never erase/redraw the static F2 menu on the visible front buffer;
  // only refresh the single SF2 active-voice counter line if it actually changed.
  if (!full) {
    if (v->sf2_loaded && v->sf2_voices != last_setup_voices) {
      draw_setup_sf2_info(v, AREA_ROW + 6);
    }
    return;
  }
  if (!area_precleared) px_fill(0, AREA_Y, FB_W, AREA_H, C_BLK);
  for (int r = AREA_ROW; r < FOOT_ROW; r++)
    for (int c = 0; c < COLS; c++) scr_cells[cbank][r][c] = 0;

  int y = AREA_ROW + 1;
  // Item 0: MIDI Synth selector
  int s0 = (v->setup_sel == 0);
  uint8_t bg0 = s0 ? C_BLU : C_BLK;
  cp_fill_cells(2, y, 96, ' ', C_WHT, bg0);
  cp_puts(3, y, "MIDI Synth Engine :", s0 ? C_YEL : C_LCYN, bg0);
  cp_puts(24, y, v->midi_sf2_mode ? "< SF2 SoundFont (32-ch FPGA HW Mixer) >"
                                  : "< SAM2695 Onboard GM Hardware Synth   >",
          s0 ? C_WHT : (v->midi_sf2_mode ? C_LGRN : C_LGRAY), bg0);
  cp_puts(74, y, "[Left/Right/Enter]", C_DGRAY, bg0);
  y++;

  // Item 1: Tracker Mixer selector (HW FPGA vs SW CPU)
  int s1 = (v->setup_sel == 1);
  uint8_t bg1 = s1 ? C_BLU : C_BLK;
  cp_fill_cells(2, y, 96, ' ', C_WHT, bg1);
  cp_puts(3, y, "Tracker Mixer     :", s1 ? C_YEL : C_LCYN, bg1);
  cp_puts(24, y, v->hw_mixer_mode ? "< HW FPGA Mixer (32-ch TDM, 48 kHz)   >"
                                  : "< SW CPU Mixer (Optimized, 48 kHz)    >",
          s1 ? C_WHT : (v->hw_mixer_mode ? C_LGRN : C_LCYN), bg1);
  cp_puts(74, y, "[M / Left / Right]", C_DGRAY, bg1);
  y++;

  // Item 2: Autoplay (My Playlist from the track where it stopped, with its visualization)
  int s2 = (v->setup_sel == 2);
  uint8_t bg2 = s2 ? C_BLU : C_BLK;
  cp_fill_cells(2, y, 96, ' ', C_WHT, bg2);
  cp_puts(3, y, "Autoplay at start :", s2 ? C_YEL : C_LCYN, bg2);
  cp_puts(24, y, v->autoplay ? "< On: resume My Playlist + visual mode >"
                             : "< Off                                  >",
          s2 ? C_WHT : (v->autoplay ? C_LGRN : C_LGRAY), bg2);
  cp_puts(74, y, "[Left/Right/Enter]", C_DGRAY, bg2);
  y++;

  // Item 3: Color theme (the 16 UI colors; switches at once)
  int s3 = (v->setup_sel == 3);
  uint8_t bg3 = s3 ? C_BLU : C_BLK;
  cp_fill_cells(2, y, 96, ' ', C_WHT, bg3);
  cp_puts(3, y, "Color Theme       :", s3 ? C_YEL : C_LCYN, bg3);
  {
    char tb[48], *q = str_cpy(tb, "< ");
    q = str_cpy(q, theme_names[theme]);
    while (q < tb + 39) *q++ = ' ';
    str_cpy(q, ">");
    cp_puts(24, y, tb, s3 ? C_WHT : C_LGRN, bg3);
  }
  cp_puts(74, y, "[Left/Right/Enter]", C_DGRAY, bg3);
  y += 2;

  // Status block: Active SF2 bank + OPL4 ROM
  cp_fill_cells(2, y, 96, 0xC4, C_BLU, C_BLK);
  cp_puts(4, y, " Active Banks Status ", C_LBLU, C_BLK);
  y++;

  cp_puts(3, y, "MIDI SF2 Bank   :", C_LBLU, C_BLK);
  if (v->sf2_path && v->sf2_path[0]) cp_putn(22, y, v->sf2_path, 74, C_WHT, C_BLK);
  else cp_putn(22, y, "(none selected - pick below or press Enter on any .sf2 in [F]iles)", 74, C_DGRAY, C_BLK);
  y++;

  cp_puts(3, y, "SF2 Bank Info   :", C_LBLU, C_BLK);
  draw_setup_sf2_info(v, y);
  y++;

  char sb[80];
  cp_puts(3, y, "OPL4 YRW801 ROM :", C_LBLU, C_BLK);
  if (v->opl4_rom_loaded) {
    char *q = str_cpy(sb, "LOADED (2048 KB SDRAM)  ");
    if (v->opl4_rom_path && v->opl4_rom_path[0]) str_ncpy(q, v->opl4_rom_path, (int)sizeof(sb) - (int)(q - sb));
    else str_cpy(q, "(cached)");
    cp_putn(22, y, sb, 74, C_LCYN, C_BLK);
  } else if (v->opl4_rom_path && v->opl4_rom_path[0]) {
    char *q = str_cpy(sb, "saved: ");
    str_ncpy(q, v->opl4_rom_path, (int)sizeof(sb) - (int)(q - sb));
    cp_putn(22, y, sb, 74, C_YEL, C_BLK);
  } else {
    cp_putn(22, y, "not loaded (auto-scans /yrw801.rom, /tsconf/yrw801.rom or pick below)", 74, C_DGRAY, C_BLK);
  }
  y += 2;

  // Discovered .sf2 banks
  cp_fill_cells(2, y, 96, 0xC4, C_BLU, C_BLK);
  cp_puts(4, y, " Detected .sf2 Banks on SD2 (Enter to load & save) ", C_LMAG, C_BLK);
  y++;
  if (v->setup_nsf2 == 0) {
    cp_putn(4, y, "(no .sf2 files found in current dir, /, /sf2, /midi, /soundfonts)", 90, C_DGRAY, C_BLK);
    y++;
  } else {
    for (int i = 0; i < v->setup_nsf2 && y < FOOT_ROW - 12; i++) {
      int sel = (v->setup_sel == 4 + i);
      int act = (v->sf2_path && str_eq(v->sf2_path, v->setup_sf2_list[i]));
      uint8_t bg = sel ? C_BLU : C_BLK;
      cp_fill_cells(2, y, 96, ' ', C_WHT, bg);
      cp_puts(4, y, act ? "[*]" : "[ ]", act ? C_LGRN : C_DGRAY, bg);
      cp_putn(8, y, v->setup_sf2_list[i], 86, sel ? C_WHT : C_LMAG, bg);
      y++;
    }
  }
  y++;

  // Discovered .rom files (yrw801.rom)
  cp_fill_cells(2, y, 96, 0xC4, C_BLU, C_BLK);
  cp_puts(4, y, " Detected .rom Files on SD2 (OPL4 YRW801 ROM, Enter to load & save) ", C_LCYN, C_BLK);
  y++;
  if (v->setup_nrom == 0) {
    cp_putn(4, y, "(no .rom files found in current dir, /, /tsconf, /roms, /vgm)", 90, C_DGRAY, C_BLK);
    y++;
  } else {
    for (int i = 0; i < v->setup_nrom && y < FOOT_ROW - 3; i++) {
      int sel = (v->setup_sel == 4 + v->setup_nsf2 + i);
      int act = (v->opl4_rom_path && str_eq(v->opl4_rom_path, v->setup_rom_list[i]));
      uint8_t bg = sel ? C_BLU : C_BLK;
      cp_fill_cells(2, y, 96, ' ', C_WHT, bg);
      cp_puts(4, y, act ? "[*]" : "[ ]", act ? C_LGRN : C_DGRAY, bg);
      cp_putn(8, y, v->setup_rom_list[i], 86, sel ? C_WHT : C_LCYN, bg);
      y++;
    }
  }

  cp_putn(3, FOOT_ROW - 2, "Tip: M switches HW/SW mixer anytime; Esc held while the core starts skips Autoplay.", 94, C_DGRAY, C_BLK);
}

static void draw_help(const player_view_t *v, int full) {
  (void)v;
  if (!full) return;
  if (!area_precleared) px_fill(0, AREA_Y, FB_W, AREA_H, C_BLK);
  for (int r = AREA_ROW; r < FOOT_ROW; r++)
    for (int c = 0; c < COLS; c++) scr_cells[cbank][r][c] = 0;

  // Section 1: Controls (two columns)
  int y = AREA_ROW + 1;
  cp_fill_cells(2, y, 46, 0xC4, C_BLU, C_BLK);
  cp_puts(4, y, " Playback & Navigation ", C_YEL, C_BLK);
  cp_fill_cells(51, y, 47, 0xC4, C_BLU, C_BLK);
  cp_puts(53, y, " Visualization & System Modes ", C_YEL, C_BLK);
  y++;

  static const struct { const char *k, *d; } left_keys[] = {
    { "Up / Down   ", "Move file cursor" },
    { "Left / Right", "Page Up / Page Down (PgUp/PgDn)" },
    { "Home / End  ", "First / Last entry in list" },
    { "Enter       ", "Open dir / Play / Next track" },
    { "Backspace   ", "Go to parent directory" },
    { "Space       ", "Pause / Resume playback" },
    { "[ / ] , / . ", "Prev / Next subsong (multi-song)" },
    { "Esc         ", "Stop playback / Close overlay" },
    { "-  /  = (+) ", "Volume Down / Up (0..64)" },
    { "F1  /  H    ", "Toggle this Help screen" },
    { "F2          ", "Sound Banks & Mixer Setup" },
    { "M           ", "Toggle HW FPGA / SW CPU Mixer" },
    { "Menu + Esc  ", "Karabas OSD (Vol/MIDI/Mixer)" },
    { "F12         ", "Soft reset Cubic Player" },
    { "L  /  F3    ", "Edit playlist (.m3u at cursor)" },
    { "Ins  /  Q   ", "Add file / dir / m3u to playlist" },
    { "Del  /  X   ", "Remove entry from My Playlist" },
  };
  static const struct { const char *k, *d; } right_keys[] = {
    { "F           ", "File Selector + Stereo FFT" },
    { "C           ", "Channels (press C: 16 / 32 ch)" },
    { "T           ", "Track View (press T: ch page)" },
    { "I           ", "Instruments / Samples / Presets" },
    { "N           ", "Note Dots (dot / cone / bar)" },
    { "G           ", "Spectrum (Waterfall / Stereo)" },
    { "O           ", "Oscilloscopes (Chan / Master)" },
    { "P           ", "Phase Graph (Dual / Lissajous)" },
    { "W           ", "Wurfel 3D Wireframe Mode" },
    { "A           ", "Cycle Analyzer Color Palette" },
    { "Enter (.sf2)", "Load SoundFont 2 bank for MIDI" },
    { "Enter (.rom)", "Load YRW801 ROM for OPL4 VGM" },
    { "Enter (play)", "Advance to next track in dir" },
    { "[ / ] sub   ", "NSF/GBS/SAP/HES/KSS/AHX/SID/SNDH/XMI/D00" },
    { "Shift+Up/Dn ", "Move playlist entry up / down" },
    { "Shift+Hm/End", "Move playlist entry to top / end" },
    { "S  /  Sh+Del", "Save .m3u now / Clear (x2)" },
  };
  for (unsigned i = 0; i < sizeof(left_keys) / sizeof(left_keys[0]); i++) {
    cp_puts(3,  y, left_keys[i].k,  C_WHT,   C_BLK);
    cp_puts(16, y, left_keys[i].d,  C_LGRAY, C_BLK);
    cp_puts(52, y, right_keys[i].k, C_LCYN,  C_BLK);
    cp_puts(65, y, right_keys[i].d, C_LGRAY, C_BLK);
    y++;
  }

  // Section 2: Supported Formats
  y++;
  cp_fill_cells(2, y, 96, 0xC4, C_BLU, C_BLK);
  cp_puts(4, y, " Supported Audio Formats (126 extensions + playlists & banks) ", C_YEL, C_BLK);
  y += 2;

  static const struct { const char *cat; uint8_t col; const char *l1; const char *l2; const char *l3; } fmts[] = {
    { "Trackers (HW/SW)  :", C_LGRN,
      "MOD, XM, S3M, STM, IT, 669, MTM, ULT, FAR, OKT, PTM, MDL, MED, MMD0..MMD3,",
      "AMF, GDM, IMF, PSM, J2B, DBM, DIGI, RTM, STX, LIQ, MGT, SFX, UMX, DTM,",
      "EMOD, FNK, WOW, NST, M15, FLT, SYM, XMF, IMS, ABK, ICE, HMN" },
    { "Digital Audio     :", C_LCYN,
      "MP3 (Helix fixed-pt, ID3v2/v1 UTF-8/UTF-16/CP1251), FLAC (8/16/24-bit),",
      "OGG (Ogg Vorbis Tremor fixed-pt), WAV (PCM 8/16-bit mono/stereo)",
      NULL },
    { "General MIDI      :", C_LMAG,
      "MID, MIDI, RMI, MUS (Doom/DMX), XMI (Miles multi-subsong) via SAM2695",
      "hardware synth OR 32-voice SF2 SoundFont on FPGA HW Mixer (F2 / Menu+Esc)",
      NULL },
    { "AdLib / OPL3 (HW) :", C_YEL,
      "DRO, RAW, WLF, CMF, HSC, RAD, AMD, SA2, SAT, LDS, D00 (EdLib), A2M (AT2)",
      NULL, NULL },
    { "VGM / Consoles    :", C_LBLU,
      "VGM, VGZ, S98, FUR, DMF | Consoles: NSF/NSFE, SPC, GBS, SAP, HES, KSS, GYM",
      "Amiga Synth: AHX, HVL, FC/FC13/FC14/SMOD, BP/BP3 (SoundMon), TFMX/MDAT",
      "68k Computers: MDX (Sharp X68000), SNDH & SC68 (Atari ST/STE 68000+YM)" },
    { "AY / TFM / ZX DAC :", C_CYN,
      "PT3/2/1, VT2/TXT, STC/ST1/ST3, ASC, PSC, SQT, STP, FTC, GTR, AY (Z80+Beeper)",
      "VTX, PSG, YM, FYM, AYC, TS, MTC, DAW (ZX Next 3xAY) | TFM | COP SAA",
      "ZX Digital: CHI, DMM, DST, PDT, SQD, STR, ET1 (3/4-ch sample trackers)" },
    { "Commodore 64 (HW) :", C_LRED,
      "SID  (PSID / RSID via 6502 CPU core + hardware RTL SID 8580)",
      NULL, NULL },
    { "Playlists & Banks :", C_WHT,
      "M3U, AYL (playlists) | SF2 (SoundFont 2, SDRAM) | ROM (YRW801 OPL4)",
      NULL, NULL },
  };
  for (unsigned i = 0; i < sizeof(fmts) / sizeof(fmts[0]) && y < FOOT_ROW - 2; i++) {
    cp_puts(3, y, fmts[i].cat, fmts[i].col, C_BLK);
    cp_putn(23, y, fmts[i].l1, 75, C_WHT, C_BLK);
    y++;
    if (fmts[i].l2 && y < FOOT_ROW - 2) {
      cp_putn(23, y, fmts[i].l2, 75, C_LGRAY, C_BLK);
      y++;
    }
    if (fmts[i].l3 && y < FOOT_ROW - 2) {
      cp_putn(23, y, fmts[i].l3, 75, C_LGRAY, C_BLK);
      y++;
    }
  }

  // Bottom bar inside help area
  cp_fill_cells(2, FOOT_ROW - 2, 96, 0xC4, C_BLU, C_BLK);
  cp_puts(4, FOOT_ROW - 1, "Cubic Player 1.3 (Karabas Edition)  ", C_LCYN, C_BLK);
  cp_puts(42, FOOT_ROW - 1, "Press F1, H, Enter, or Esc to close Help", C_YEL, C_BLK);
}

static void draw_net_test(const player_view_t *v, int full) {
  (void)v;
  net_browser_view_t *nb = esp_net_view();
  if (nb->mode == NET_SRC_DIAG) {
    if (full) {
      clear_area();
      cp_puts(2, AREA_ROW, " ESP8266 WI-FI DIAGNOSTICS (F4) ", C_WHT, C_BLU);
      cp_fill_cells(34, AREA_ROW, 64, 0xC4, C_BLU, C_BLK);
      cp_fill_cells(2, FOOT_ROW - 2, 96, 0xC4, C_BLU, C_BLK);
      cp_puts(4, FOOT_ROW - 1, "R: Re-run   Backspace: Online Menu   Esc / F4: Close", C_YEL, C_BLK);
    }
    const net_test_view_t *nt = esp_net_test_view();
    int max_rows = (FOOT_ROW - 2) - (AREA_ROW + 2);
    if (max_rows > NET_LOG_MAX) max_rows = NET_LOG_MAX;
    for (int i = 0; i < max_rows; i++) {
      int r = AREA_ROW + 2 + i;
      if (i < nt->nlines) {
        uint8_t fg = C_LGRAY;
        switch (nt->colors[i]) {
          case NET_COL_OK:   fg = C_LGRN; break;
          case NET_COL_WARN: fg = C_YEL;  break;
          case NET_COL_ERR:  fg = C_LRED; break;
          case NET_COL_HEAD: fg = C_LCYN; break;
          default:           fg = C_LGRAY; break;
        }
        cp_putn(2, r, nt->lines[i], 96, fg, C_BLK);
      } else {
        cp_putn(2, r, "", 96, C_LGRAY, C_BLK);
      }
    }
    return;
  }

  if (full) {
    clear_area();
    cp_fill_cells(2, FOOT_ROW - 2, 96, 0xC4, C_BLU, C_BLK);
    cp_puts(3, FOOT_ROW - 1, "Enter:Open/Play  Bksp:Back  [/]:Page  /:Search  S:Save SD2  Esc/F4:Close", C_YEL, C_BLK);
  }

  // Header bar with current online location
  cp_puts(2, AREA_ROW, " F4 ONLINE ", C_WHT, C_BLU);
  cp_putn(14, AREA_ROW, nb->title, 84, C_LCYN, C_BLK);
  cp_fill_cells(2, AREA_ROW + 1, 96, 0xC4, C_BLU, C_BLK);

  // Optional search bar on row AREA_ROW + 2
  int list_r0 = AREA_ROW + 2;
  int vis = 36;
  if (nb->search_active) {
    const char *slbl = (nb->mode == NET_SRC_ZXART)   ? " Search ZXArt.ee:   " :
                       (nb->mode == NET_SRC_MODLAND) ? " Jump in Modland:   " :
                                                       " Search ModArchive: ";
    cp_puts(2, list_r0, slbl, C_YEL, C_BLU);
    cp_putn(22, list_r0, nb->search_buf, 54, C_WHT, C_BLU);
    cp_putc(22 + nb->search_len, list_r0, '_', C_LGRN, C_BLU);
    cp_puts(76, list_r0, " [Enter / Esc]       ", C_LCYN, C_BLU);
    list_r0++;
    vis--;
  }

  for (int i = 0; i < vis; i++) {
    if (cur_idle && (i & 7) == 7) cur_idle();
    int r = list_r0 + i;
    int idx = nb->top + i;
    if (idx < nb->nitems && nb->items) {
      const net_item_t *it = &nb->items[idx];
      int sel = (idx == nb->sel);
      uint8_t bg = sel ? C_BLU : C_BLK;
      uint8_t fg = sel ? C_WHT : (it->is_dir ? C_LCYN : C_LGRAY);
      cp_puts(2, r, sel ? " > " : "   ", sel ? C_YEL : C_DGRAY, bg);
      cp_putn(5, r, it->name, 78, fg, bg);
      // Right-align info (size / duration / <DIR>) in cols 83..97 (15 chars)
      int ilen = str_len(it->info);
      int pad = 14 - ilen;
      if (pad < 0) pad = 0;
      char ibuf[16];
      for (int k = 0; k < pad; k++) ibuf[k] = ' ';
      str_ncpy(ibuf + pad, it->info, 16 - pad);
      cp_putn(83, r, ibuf, 15, it->is_dir ? (sel ? C_YEL : C_LBLU) : (sel ? C_LGRN : C_GRN), bg);
    } else {
      cp_putn(2, r, "", 96, C_LGRAY, C_BLK);
    }
  }

  // Live status & download progress row
  cp_putn(2, FOOT_ROW - 3, nb->status, 96, nb->busy ? C_YEL : C_LGRN, C_BLK);
}

static void render_mode(const player_view_t *v, int full) {
  if (v->help_open) { draw_help(v, full); return; }
  if (v->setup_open) { draw_setup(v, full); return; }
  if (v->net_open) { draw_net_test(v, full); return; }
  switch (cur_mode) {
    case MODE_FILES:    draw_files_full(v); break;
    case MODE_CHANNELS: draw_channels(v, full); break;
    case MODE_TRACK:    draw_track(v, full); break;
    case MODE_INSTR:    draw_instr(v, full); break;
    case MODE_NOTEDOTS: draw_notedots(v, full); break;
    case MODE_SPECTRUM: draw_spectrum(v, full); break;
    case MODE_SCOPE:    draw_scope(v, full); break;
    case MODE_PHASE:    draw_phase(v, full); break;
    case MODE_WURFEL:   draw_wurfel(v, full); break;
    default:            draw_files_full(v); break;
  }
}

static void check_track_change(const player_view_t *v) {
  if (!v->now) {
    if (last_now != 0) {
      reset_track_state();
      mode_dirty = 1;
    }
    last_now = 0;
    last_loading = 0;
    last_title[0] = 0;
    return;
  }
  const char *t = v->title ? v->title : "";
  int title_changed = (last_now != 1 || strncmp(t, last_title, sizeof(last_title) - 1) != 0);
  int finished_loading = (last_loading && !v->loading);
  if (title_changed || finished_loading) {
    reset_track_state();
    str_ncpy(last_title, t, sizeof(last_title));
    mode_dirty = 1;
  }
  last_now = 1;
  last_loading = v->loading;
}

static void cubic_draw(const player_view_t *v) {
  cur_idle = v ? v->idle : 0;
  check_track_change(v);
  ingest_telemetry(v);
  if (cur_idle) cur_idle();

  int next_fb = !(R_FB & 1);
  cp_target(next_fb);
  cp_load_palette(next_fb);
  memset(scr_cells[next_fb], 0, sizeof(scr_cells[next_fb]));
  reset_visual_deltas();
  px_fill(0, 0, FB_W, FB_H, C_BLK);
  if (cur_idle) cur_idle();
  draw_header(v, 1);
  if (cur_idle) cur_idle();
  area_precleared = 1;
  render_mode(v, 1);
  area_precleared = 0;
  if (cur_idle) cur_idle();
  draw_footer(v);
  if (cur_idle) cur_idle();
  scr_end();
  cp_load_palette(next_fb);
  mode_dirty = 0;
  cur_idle = 0;
}

static void cubic_update(const player_view_t *v) {
  cur_idle = v ? v->idle : 0;
  check_track_change(v);
  ingest_telemetry(v);
  if (cur_idle) cur_idle();
  cp_target(v->fb);

  if (mode_dirty) {
    draw_header(v, 1);
    if (cur_idle) cur_idle();
    render_mode(v, 1);
    if (cur_idle) cur_idle();
    draw_footer(v);
    mode_dirty = 0;
    cur_idle = 0;
    return;
  }
  draw_header(v, 0);
  if (v->help_open) {
    draw_help(v, 0);
  } else if (v->setup_open) {
    draw_setup(v, 0);
  } else if (v->net_open) {
    draw_net_test(v, 0);
  } else if (cur_mode == MODE_FILES) {
    sync_play_mark(v);
    tick_sel_marquee(v);
    ocp_draw_fft_stereo(67 * VGA_FW, 24 * VGA_FH, 23 * VGA_FH, 48, 5, 4, 1, 0);
  } else {
    render_mode(v, 0);
  }
  draw_footer(v);
  cur_idle = 0;
}

static void cubic_progress(const player_view_t *v) {
  cur_idle = v ? v->idle : 0;
  cp_target(v->fb);
  draw_header(v, 0);
  draw_footer(v);
  cur_idle = 0;
}

static void cubic_list(const player_view_t *v) {
  cur_idle = v ? v->idle : 0;
  cp_target(v->fb);
  if (cur_mode != MODE_FILES) {
    cur_mode = MODE_FILES;
    draw_header(v, 1);
    draw_files_full(v);
    draw_footer(v);
    cur_idle = 0;
    return;
  }
  int path_changed = (strcmp(v->path ? v->path : "", last_path) != 0);
  if (path_changed || v->top != last_top || v->list_gen != last_list_gen) {
    draw_files_rows_only(v, path_changed);
  } else if (v->sel != last_sel) {
    marq_t0 = R_US;
    marq_off = 0;
    draw_file_row(v, last_sel);
    draw_file_row(v, v->sel);
    char cnt[24], *q = str_cpy(cnt, " ");
    q = u2s(q, (uint32_t)(v->nent > 0 ? v->sel + 1 : 0), 0);
    *q++ = '/';
    q = u2s(q, (uint32_t)v->nent, 0);
    str_cpy(q, " ");
    cp_fill_cells(3, 47, 14, 0xC4, C_BLU, C_BLK);
    cp_puts(3, 47, cnt, C_LCYN, C_BLK);
    last_sel = v->sel;
    sync_play_mark(v);
  } else {
    sync_play_mark(v);
    tick_sel_marquee(v);
  }
  draw_footer(v);
  cur_idle = 0;
}

static int cubic_event(const skin_event_t *e) {
  if (!e || e->type != SKIN_EV_KEY) return 0;
  if (e->key == K_A) {
    graph_pal = (graph_pal + 1) % 4;
    mode_dirty = 1;
    return 1;
  }
  int nm = -1;
  switch (e->key) {
    case K_F: nm = MODE_FILES; break;
    case K_C:
      if (cur_mode == MODE_CHANNELS) chan_short = !chan_short;
      nm = MODE_CHANNELS;
      break;
    case K_T:
      if (cur_mode == MODE_TRACK) trk_ch_off += TRK_COLS;
      nm = MODE_TRACK;
      break;
    case K_I: nm = MODE_INSTR; break;
    case K_N:
      if (cur_mode == MODE_NOTEDOTS) dots_style = (dots_style + 1) % 3;
      nm = MODE_NOTEDOTS;
      break;
    case K_G:
      if (cur_mode == MODE_SPECTRUM) graph_mode = !graph_mode;
      nm = MODE_SPECTRUM;
      break;
    case K_O:
      if (cur_mode == MODE_SCOPE) scope_mode = !scope_mode;
      nm = MODE_SCOPE;
      break;
    case K_P:
      if (cur_mode == MODE_PHASE) phase_mode = !phase_mode;
      nm = MODE_PHASE;
      break;
    case K_W: nm = MODE_WURFEL; break;
    default: return 0;
  }
  cur_mode = nm;
  mode_dirty = 1;
  return 1;
}

static int cubic_init(void) {
  pal_loaded[0] = pal_loaded[1] = 0;
  memset(scr_cells, 0, sizeof(scr_cells));
  reset_visual_deltas();
  mode_dirty = 1;
  last_top = last_sel = -1;
  return 0;
}

static int cubic_list_rows(void) { return FILE_LIST_ROWS; }

static int cubic_theme_count(void) { return THEME_COUNT; }
static const char *cubic_theme_name(int t) { return t >= 0 && t < THEME_COUNT ? theme_names[t] : ""; }
static void cubic_theme_set(int t) {
  if (t < 0 || t >= THEME_COUNT || t == theme) return;
  theme = t;
  /* both screen banks at once: the shown one changes color now, without a redraw */
  for (int b = 0; b < 2; b++) cp_load_palette(b);
}

/* The visualization (mode and its toggles), packed for the resume record:
 * bits 0-3 mode, 4 chan_short, 5-6 dots_style, 7 graph_mode, 8 scope_mode, 9 phase_mode,
 * 10-11 graph_pal, 31 set (0 = nothing stored). */
static uint32_t cubic_vis_get(void) {
  return 0x80000000u | (uint32_t) cur_mode | (uint32_t) chan_short << 4 | (uint32_t) dots_style << 5 |
         (uint32_t) graph_mode << 7 | (uint32_t) scope_mode << 8 | (uint32_t) phase_mode << 9 |
         (uint32_t) graph_pal << 10;
}

static void cubic_vis_set(uint32_t v) {
  if (!(v & 0x80000000u)) return;
  int m = (int) (v & 15u), ds = (int) ((v >> 5) & 3u);
  if (m >= MODE_COUNT || ds > 2) return;
  cur_mode = m;
  chan_short = (int) ((v >> 4) & 1u);
  dots_style = ds;
  graph_mode = (int) ((v >> 7) & 1u);
  scope_mode = (int) ((v >> 8) & 1u);
  phase_mode = (int) ((v >> 9) & 1u);
  graph_pal = (int) ((v >> 10) & 3u);
  trk_ch_off = 0;
  mode_dirty = 1;
}

const ui_skin_t skin_cubic = {
  "cubic",
  cubic_init,
  cubic_draw,
  cubic_update,
  cubic_progress,
  cubic_list,
  cubic_event,
  NULL,
  cubic_list_rows,
  cubic_vis_get,
  cubic_vis_set,
  cubic_theme_count,
  cubic_theme_name,
  cubic_theme_set
};
