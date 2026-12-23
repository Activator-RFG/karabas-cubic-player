// ESP8266 Wi-Fi AT-command HTTP client & Online Module Browser (ModArchive, Modland, ZXArt.ee)
#pragma once
#include <stdint.h>

#define NET_LOG_MAX    26
#define NET_LOG_COLS   96
#define NET_MAX_ITEMS  1024

enum {
  NET_COL_INFO = 0,
  NET_COL_OK   = 1,
  NET_COL_WARN = 2,
  NET_COL_ERR  = 3,
  NET_COL_HEAD = 4,
};

enum {
  NET_SRC_ROOT = 0,
  NET_SRC_MODARCHIVE,
  NET_SRC_MODLAND,
  NET_SRC_ZXART,
  NET_SRC_DIAG,
};

typedef struct {
  char name[72];      // Display name (filename / title / folder name)
  char host[40];      // Download/browse host (e.g. "api.modarchive.org")
  char path[160];     // Request path (e.g. "/downloads.php?moduleid=57925")
  char fname[72];     // Clean filename with extension for format detection & SD2 save
  char info[16];      // Right-column info: file size ("143 KB"), duration/rating, or "<DIR>"
  uint8_t is_dir;     // 1 = folder/category, 0 = playable module
  uint8_t action;     // Internal action ID for root menu items
} net_item_t;

typedef struct {
  int running;
  int done;
  int nlines;
  char lines[NET_LOG_MAX][NET_LOG_COLS];
  uint8_t colors[NET_LOG_MAX];
} net_test_view_t;

typedef struct {
  int mode;                 // NET_SRC_*
  int busy;                 // 1 while fetching list or downloading module
  int search_active;        // 1 while typing ModArchive search query
  char search_buf[48];
  int search_len;
  char title[84];           // Current location/header
  char status[96];          // Live status / progress message
  uint32_t dl_got;          // Bytes downloaded so far
  uint32_t dl_total;        // Content-Length (0 if unknown)
  int nitems;
  int sel;
  int top;
  const net_item_t *items;  // Pointer to SDRAM-backed item array
  int has_last_dl;          // 1 if a module is staged in SDRAM ready to save to SD2
  char last_fname[72];
  uint32_t last_size;
} net_browser_view_t;

typedef void (*net_redraw_fn)(void);
typedef void (*net_idle_fn)(void);
typedef int  (*net_abort_fn)(void);

// Initialize root menu (no network traffic).
void esp_net_init_root(void);

// Open selected item:
//   - If folder/category/random: fetches list or random track info.
//   - If playable module (or ModArchive Random): downloads into SDRAM staging buffer and
//     sets *out_buf, *out_size, *out_fname, returning 1 (ready to play!).
//   - Returns 0 if list/navigation updated, -1 on error/cancel.
int esp_net_activate(int idx, const uint8_t **out_buf, uint32_t *out_size, const char **out_fname,
                     net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn);

// Go up one level (Modland parent folder, or back to Online Root).
int esp_net_back(net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn);

// Clear cached entry for current view so next reload fetches fresh data from network.
void esp_net_cache_invalidate_cur(void);

// Context-aware search: searches ModArchive, ZXArt.ee, or jumps in current Modland folder.
int esp_net_search(const char *query, net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn);

// Page navigation (+1 = next page, -1 = prev page) for ModArchive A-Z / Search and ZXArt.
int esp_net_page(int delta, net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn);

// Get staged download buffer (for saving to SD2).
const uint8_t *esp_net_last_buf(uint32_t *out_size, const char **out_fname);

// Diagnostics test (from root menu item).
void esp_net_run_test(net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn);
const net_test_view_t *esp_net_test_view(void);

// View state & navigation helpers.
net_browser_view_t *esp_net_view(void);
void esp_net_release(void);
