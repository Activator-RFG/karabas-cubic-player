// ESP8266 Wi-Fi AT-command HTTP client & Online Module Browser (ModArchive, Modland, ZXArt.ee)
// Uses SDRAM upper staging windows (16..24 MB) so SRAM heap stays 100% untouched.
#include <string.h>
#include "esp_net.h"
#include "mmio.h"

// SDRAM staging layout (safe from 0..16 MB active module and 26..32 MB FUR/ZXD/SF2):
#define NET_STAGE_BASE   (SDRAM_BASE + 0x01000000u) // 16..21 MB: downloaded module binary (up to 5 MB)
#define NET_STAGE_MAX    (5u * 1024u * 1024u)
#define NET_WORK_BASE    (SDRAM_BASE + 0x01500000u) // 21..21.5 MB: HTML/JSON response buffer (512 KB)
#define NET_WORK_MAX     (512u * 1024u)
#define NET_CACHE_BASE   (SDRAM_BASE + 0x01580000u) // 21.5..23.5 MB: 5-slot directory/page cache (2 MB)
#define NET_CACHE_SLOTS  5
#define NET_ITEMS_BASE   (SDRAM_BASE + 0x01780000u) // 23.5..24 MB: active net_item_t[NET_MAX_ITEMS]

typedef struct {
  uint32_t stamp;
  int mode;
  int nitems;
  int sel;
  int top;
  char key[176];
  char title[84];
  char ml_path[160];
  net_item_t items[NET_MAX_ITEMS];
} net_cache_slot_t;

enum {
  ACT_NONE = 0,
  ACT_MA_TOP_RATED,
  ACT_MA_TOP_DL,
  ACT_MA_RANDOM,
  ACT_MA_SEARCH,
  ACT_MA_AZ,
  ACT_MA_LETTER,
  ACT_ML_DIR,
  ACT_ZX_FMT,
  ACT_PAGE_PREV,
  ACT_PAGE_NEXT,
  ACT_DIAG,
};

static net_test_view_t NT;
static net_browser_view_t NB;
static char ml_cur_path[160] = "/pub/modules/";
static char cur_cache_key[176] = "";
static int  cur_page_kind = 0; // 0=none, 1=ZXArt fmt, 2=ModArchive A-Z, 3=ModArchive Search, 4=ZXArt Search
static int  cur_page_num = 1;  // 1-based page number
static char cur_page_arg[64] = "";
static uint32_t cache_clock = 0;
static int cache_inited = 0;
static int esp_inited = 0;
static uint32_t esp_baud = 115200u;
static uint16_t esp_cur_div = 651u;

static inline net_cache_slot_t *cache_slot(int i) {
  return ((net_cache_slot_t *)(uintptr_t)NET_CACHE_BASE) + i;
}

static void cache_ensure_init(void) {
  if (cache_inited) return;
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1) && (uint32_t)(R_US - t0) < 200000u) {}
  for (int i = 0; i < NET_CACHE_SLOTS; i++) {
    cache_slot(i)->stamp = 0;
    cache_slot(i)->key[0] = 0;
  }
  cache_inited = 1;
}

static void cache_save_cursor(void) {
  if (!cache_inited || !cur_cache_key[0]) return;
  for (int i = 0; i < NET_CACHE_SLOTS; i++) {
    net_cache_slot_t *s = cache_slot(i);
    if (s->stamp && strcmp(s->key, cur_cache_key) == 0) {
      s->sel = NB.sel;
      s->top = NB.top;
      return;
    }
  }
}

static int cache_load(const char *key) {
  cache_ensure_init();
  for (int i = 0; i < NET_CACHE_SLOTS; i++) {
    net_cache_slot_t *s = cache_slot(i);
    if (s->stamp && strcmp(s->key, key) == 0) {
      s->stamp = ++cache_clock;
      NB.mode = s->mode;
      NB.nitems = s->nitems;
      NB.sel = s->sel;
      NB.top = s->top;
      if (NB.sel >= NB.nitems) NB.sel = NB.nitems > 0 ? NB.nitems - 1 : 0;
      if (NB.top > NB.sel) NB.top = NB.sel;
      memcpy(NB.title, s->title, sizeof(NB.title));
      memcpy(ml_cur_path, s->ml_path, sizeof(ml_cur_path));
      memcpy((void *)(uintptr_t)NET_ITEMS_BASE, s->items, (size_t)s->nitems * sizeof(net_item_t));
      memcpy(cur_cache_key, key, sizeof(cur_cache_key));
      return 1;
    }
  }
  return 0;
}

static void cache_store(const char *key) {
  cache_ensure_init();
  int victim = 0;
  uint32_t oldest = 0xFFFFFFFFu;
  for (int i = 0; i < NET_CACHE_SLOTS; i++) {
    net_cache_slot_t *s = cache_slot(i);
    if (s->stamp && strcmp(s->key, key) == 0) { victim = i; break; }
    if (s->stamp == 0) { victim = i; break; }
    if (s->stamp < oldest) { oldest = s->stamp; victim = i; }
  }
  net_cache_slot_t *s = cache_slot(victim);
  s->stamp = ++cache_clock;
  s->mode = NB.mode;
  s->nitems = NB.nitems;
  s->sel = NB.sel;
  s->top = NB.top;
  strncpy(s->key, key, sizeof(s->key) - 1); s->key[sizeof(s->key) - 1] = 0;
  memcpy(s->title, NB.title, sizeof(s->title));
  memcpy(s->ml_path, ml_cur_path, sizeof(s->ml_path));
  if (NB.nitems > 0)
    memcpy(s->items, (const void *)(uintptr_t)NET_ITEMS_BASE, (size_t)NB.nitems * sizeof(net_item_t));
  strncpy(cur_cache_key, key, sizeof(cur_cache_key) - 1); cur_cache_key[sizeof(cur_cache_key) - 1] = 0;
}

void esp_net_cache_invalidate_cur(void) {
  if (!cache_inited || !cur_cache_key[0]) return;
  for (int i = 0; i < NET_CACHE_SLOTS; i++) {
    net_cache_slot_t *s = cache_slot(i);
    if (s->stamp && strcmp(s->key, cur_cache_key) == 0) {
      s->stamp = 0;
      s->key[0] = 0;
      return;
    }
  }
}

static net_redraw_fn g_redraw = 0;
static net_idle_fn   g_idle   = 0;
static net_abort_fn  g_abort  = 0;
static int g_aborted = 0;

static inline net_item_t *item_arr(void) {
  return (net_item_t *)(uintptr_t)NET_ITEMS_BASE;
}

static char *s_cat_raw(char *d, const char *end, const char *s) {
  while (s && *s && d + 1 < end) *d++ = *s++;
  *d = 0;
  return d;
}

static char *s_cat(char *d, const char *end, const char *s) {
  while (s && *s && d + 1 < end) {
    unsigned char c = (unsigned char)*s++;
    *d++ = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  *d = 0;
  return d;
}

static char *s_u32(char *d, const char *end, uint32_t v) {
  char tmp[12];
  int n = 0;
  if (v == 0) tmp[n++] = '0';
  else while (v && n < 11) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
  while (n > 0 && d + 1 < end) *d++ = tmp[--n];
  *d = 0;
  return d;
}

static void nb_status(const char *s) {
  char *p = NB.status, *end = NB.status + sizeof(NB.status);
  *p = 0;
  s_cat(p, end, s);
  if (g_redraw) g_redraw();
}

static void net_log(uint8_t col, const char *s) {
  if (!s) s = "";
  int idx = NT.nlines;
  if (idx >= NET_LOG_MAX) {
    memmove(NT.lines[0], NT.lines[1], (NET_LOG_MAX - 1) * NET_LOG_COLS);
    memmove(&NT.colors[0], &NT.colors[1], NET_LOG_MAX - 1);
    idx = NET_LOG_MAX - 1;
  } else {
    NT.nlines++;
  }
  int i = 0;
  for (; s[i] && i < NET_LOG_COLS - 1; i++) {
    unsigned char c = (unsigned char)s[i];
    NT.lines[idx][i] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  NT.lines[idx][i] = 0;
  NT.colors[idx] = col;
  if (g_redraw) g_redraw();
}

static void net_log2(uint8_t col, const char *a, const char *b) {
  char buf[NET_LOG_COLS];
  char *p = buf, *end = buf + sizeof(buf);
  *p = 0;
  p = s_cat(p, end, a);
  p = s_cat(p, end, b);
  net_log(col, buf);
}

static void wait_us(uint32_t us) {
  uint32_t t0 = R_US;
  while ((uint32_t)(R_US - t0) < us) {
    if (g_idle) g_idle();
    if (g_abort && g_abort()) { g_aborted = 1; return; }
  }
}

static void esp_flush_rx(void) {
  for (int i = 0; i < 4096; i++) {
    if ((R_ESP & 0x100u) == 0) break;
  }
}

static void esp_set_own_div(int own, uint16_t div) {
  esp_cur_div = div;
  R_ESP_OWN = ((uint32_t)(div & 0xFFFu) << 4) | (own ? 1u : 0u);
}

static void esp_tx_bytes(const char *s, int len) {
  // Pace TX writes gently so 256-byte TX FIFO never overflows
  uint32_t pace_us = (esp_baud >= 900000u) ? 800u : 6500u;
  for (int i = 0; i < len; i++) {
    R_ESP = (uint8_t)s[i];
    if ((i & 63) == 63) wait_us(pace_us);
  }
}

static void esp_tx_str(const char *s) {
  int n = 0;
  while (s[n]) n++;
  esp_tx_bytes(s, n);
}

static int esp_read_until(char *out, int cap, const char *match1, const char *match2, uint32_t timeout_ms) {
  int len = 0;
  if (cap > 0) out[0] = 0;
  uint32_t t0 = R_US;
  uint32_t lim_us = timeout_ms * 1000u;
  int m1_len = match1 ? (int)strlen(match1) : 0;
  int m2_len = match2 ? (int)strlen(match2) : 0;

  while ((uint32_t)(R_US - t0) < lim_us) {
    uint32_t v = R_ESP;
    if (v & 0x100u) {
      char ch = (char)(v & 0xFFu);
      if (len + 1 < cap) {
        out[len++] = ch;
        out[len] = 0;
      }
      if (m1_len && len >= m1_len && memcmp(out + len - m1_len, match1, (size_t)m1_len) == 0) return 1;
      if (m2_len && len >= m2_len && memcmp(out + len - m2_len, match2, (size_t)m2_len) == 0) return 2;
      continue;
    }
    if (g_idle) g_idle();
    if (g_abort && g_abort()) { g_aborted = 1; return -1; }
  }
  return 0;
}

static int esp_at(const char *cmd, char *resp, int cap, uint32_t timeout_ms) {
  esp_flush_rx();
  esp_tx_str(cmd);
  esp_tx_str("\r\n");
  int len = 0;
  if (cap > 0) resp[0] = 0;
  uint32_t t0 = R_US;
  uint32_t lim_us = timeout_ms * 1000u;
  while ((uint32_t)(R_US - t0) < lim_us) {
    uint32_t v = R_ESP;
    if (v & 0x100u) {
      char ch = (char)(v & 0xFFu);
      if (len + 1 < cap) {
        resp[len++] = ch;
        resp[len] = 0;
      }
      if (len >= 4 && memcmp(resp + len - 4, "OK\r\n", 4) == 0) return 1;
      if (len >= 7 && memcmp(resp + len - 7, "ERROR\r\n", 7) == 0) return 0;
      if (len >= 6 && memcmp(resp + len - 6, "FAIL\r\n", 6) == 0) return 0;
      if (len >= 13 && memcmp(resp + len - 13, "ALREADY CONNE", 13) == 0) return 1;
      continue;
    }
    if (g_idle) g_idle();
    if (g_abort && g_abort()) { g_aborted = 1; return -1; }
  }
  return -2;
}

static int esp_try_baud(uint32_t baud, uint16_t div, const char *at_cmd) {
  char resp[128];
  if (esp_at(at_cmd, resp, (int)sizeof(resp), 500u) != 1) return 0;
  wait_us(15000u);
  esp_set_own_div(1, div);
  wait_us(15000u);
  esp_flush_rx();
  for (int tries = 0; tries < 3 && !g_aborted; tries++) {
    if (esp_at("AT", resp, (int)sizeof(resp), 400u) == 1) {
      esp_baud = baud;
      return 1;
    }
    wait_us(30000u);
  }
  return 0;
}

static int esp_probe_baud(uint32_t baud, uint16_t div, int tries, uint32_t timeout_ms) {
  char resp[128];
  esp_baud = baud;
  esp_set_own_div(1, div);
  wait_us(15000u);
  esp_flush_rx();
  for (int i = 0; i < tries && !g_aborted; i++) {
    if (esp_at("AT", resp, (int)sizeof(resp), timeout_ms) == 1) return 1;
    wait_us(30000u);
  }
  return 0;
}

static int esp_ensure_ready(void) {
  if (esp_inited) {
    esp_set_own_div(1, esp_cur_div);
    esp_flush_rx();
    return 1;
  }
  uint16_t prev_div = esp_cur_div;
  // Check if FPGA bitstream supports programmable UART divider (R_ESP_OWN[15:4] != 0)
  esp_set_own_div(1, 651u);
  int has_div = (((R_ESP_OWN >> 4) & 0xFFFu) != 0u);

  // Auto-detect current ESP8266 baud rate: ESP8266 is not reset when FPGA resets,
  // and Diagnostics may run right after an online session at 1.5 Mbps!
  int ok = 0;
  if (has_div) {
    if (prev_div == 50u && esp_probe_baud(1500000u, 50u, 2, 350u)) ok = 1;
    else if (esp_probe_baud(115200u, 651u, 2, 350u))               ok = 1;
    else if (prev_div != 50u && esp_probe_baud(1500000u, 50u, 2, 350u)) ok = 1;
    else if (esp_probe_baud(921600u, 81u, 2, 350u))                ok = 1;
    else if (esp_probe_baud(115200u, 651u, 2, 500u))               ok = 1;
  } else {
    ok = esp_probe_baud(115200u, 651u, 3, 600u);
  }
  if (!ok) return 0;

  char resp[256];
  esp_at("ATE0", resp, (int)sizeof(resp), 400u);
  if (has_div) {
    if (esp_baud == 1500000u) {
      // Already at 1.5 Mbps — just ensure CTS flow control is enabled
      esp_at("AT+UART_CUR=1500000,8,1,0,2", resp, (int)sizeof(resp), 400u);
    } else if (!esp_try_baud(1500000u, 50u, "AT+UART_CUR=1500000,8,1,0,2")) {
      // Fall back to 921,600 baud (75 MHz / 81 = 0.47% error, ~90 KB/s)
      esp_set_own_div(1, 651u);
      wait_us(15000u);
      if (!esp_try_baud(921600u, 81u, "AT+UART_CUR=921600,8,1,0,2")) {
        esp_set_own_div(1, 651u);
        esp_baud = 115200u;
        esp_at("AT+UART_CUR=115200,8,1,0,2", resp, (int)sizeof(resp), 400u);
      }
    }
  } else {
    // Old fixed-115200 bitstream: still enable CTS flow control
    esp_at("AT+UART_CUR=115200,8,1,0,2", resp, (int)sizeof(resp), 400u);
  }
  esp_at("AT+CIPMUX=0", resp, (int)sizeof(resp), 400u);
  esp_at("AT+CIPCLOSE", resp, (int)sizeof(resp), 400u);
  esp_inited = 1;
  return 1;
}

// Case-insensitive substring search in a small header buffer.
static const char *stristr_n(const char *hay, int hlen, const char *needle) {
  int nlen = (int)strlen(needle);
  if (nlen == 0 || nlen > hlen) return 0;
  for (int i = 0; i <= hlen - nlen; i++) {
    int j = 0;
    for (; j < nlen; j++) {
      char a = hay[i + j], b = needle[j];
      if (a >= 'A' && a <= 'Z') a += 32;
      if (b >= 'A' && b <= 'Z') b += 32;
      if (a != b) break;
    }
    if (j == nlen) return hay + i;
  }
  return 0;
}

static uint32_t parse_u32(const char *p) {
  uint32_t v = 0;
  while (*p == ' ' || *p == '\t') p++;
  while (*p >= '0' && *p <= '9') { v = v * 10u + (uint32_t)(*p - '0'); p++; }
  return v;
}

// Strict binary HTTP/1.0 GET over ESP8266 AT (+IPD state machine).
// Writes body directly into `dst` (up to `max_bytes`), sets `*out_len`, `*out_status`.
// Returns 0 on success (HTTP 200), -1 on error, -2 on user cancel.
static int esp_http_get(const char *host, const char *path, uint8_t *dst, uint32_t max_bytes,
                        uint32_t *out_len, int *out_status, int show_progress) {
  *out_len = 0;
  if (out_status) *out_status = 0;
  if (!esp_ensure_ready()) {
    nb_status("ESP8266 not responding (AT failed)");
    return -1;
  }

  char cmd[256], resp[256];
  char *p = cmd, *end = cmd + sizeof(cmd);
  *p = 0;
  p = s_cat(p, end, "AT+CIPSTART=\"TCP\",\"");
  p = s_cat(p, end, host);
  p = s_cat(p, end, "\",80");
  if (esp_at(cmd, resp, (int)sizeof(resp), 8000u) != 1) {
    esp_at("AT+CIPCLOSE", resp, (int)sizeof(resp), 800u);
    if (g_aborted) return -2;
    nb_status("TCP connect failed");
    return -1;
  }

  char req[384];
  p = req; end = req + sizeof(req);
  *p = 0;
  p = s_cat_raw(p, end, "GET ");
  p = s_cat_raw(p, end, path);
  p = s_cat_raw(p, end, " HTTP/1.0\r\nHost: ");
  p = s_cat_raw(p, end, host);
  p = s_cat_raw(p, end, "\r\nUser-Agent: CubicPlayer/1.3\r\nAccept-Encoding: identity\r\nConnection: close\r\n\r\n");
  int rlen = (int)(p - req);

  p = cmd; end = cmd + sizeof(cmd);
  *p = 0;
  p = s_cat(p, end, "AT+CIPSEND=");
  p = s_u32(p, end, (uint32_t)rlen);
  esp_flush_rx();
  esp_tx_str(cmd);
  esp_tx_str("\r\n");
  if (esp_read_until(resp, (int)sizeof(resp), ">", "ERROR", 3000u) != 1) {
    esp_at("AT+CIPCLOSE", resp, (int)sizeof(resp), 800u);
    if (g_aborted) return -2;
    nb_status("AT+CIPSEND failed");
    return -1;
  }
  esp_tx_bytes(req, rlen);

  // Strict +IPD,<len>: binary receiver + HTTP header splitter
  enum { ST_SCAN = 0, ST_LEN = 1, ST_DATA = 2 };
  int st = ST_SCAN;
  uint32_t ipd_rem = 0;
  char scan[8];
  int scan_n = 0;

  char hdr[1024];
  int hdr_len = 0;
  int hdr_done = 0;
  int http_status = 0;
  uint32_t content_len = 0;
  uint32_t body_got = 0;
  uint32_t last_rx_us = R_US;
  uint32_t last_ui_us = R_US;
  NB.dl_got = 0;
  NB.dl_total = 0;

  int closed = 0;
  while (!closed) {
    uint32_t v = R_ESP;
    if (v & 0x100u) {
      uint8_t b = (uint8_t)(v & 0xFFu);
      last_rx_us = R_US;

      if (st == ST_SCAN) {
        if (scan_n < 7) scan[scan_n++] = (char)b;
        else { memmove(scan, scan + 1, 6); scan[6] = (char)b; }
        scan[scan_n] = 0;
        if (scan_n >= 5 && memcmp(scan + scan_n - 5, "+IPD,", 5) == 0) {
          ipd_rem = 0;
          st = ST_LEN;
          scan_n = 0;
        } else if (scan_n >= 6 && memcmp(scan + scan_n - 6, "CLOSED", 6) == 0) {
          closed = 1;
        }
      } else if (st == ST_LEN) {
        if (b >= '0' && b <= '9') {
          ipd_rem = ipd_rem * 10u + (uint32_t)(b - '0');
        } else if (b == ':') {
          st = (ipd_rem > 0) ? ST_DATA : ST_SCAN;
        } else {
          st = ST_SCAN;
        }
      } else { // ST_DATA
        if (!hdr_done) {
          if (hdr_len + 1 < (int)sizeof(hdr)) {
            hdr[hdr_len++] = (char)b;
            hdr[hdr_len] = 0;
          }
          if (hdr_len >= 4 && memcmp(hdr + hdr_len - 4, "\r\n\r\n", 4) == 0) {
            hdr_done = 1;
            const char *sp = strchr(hdr, ' ');
            if (sp) http_status = (int)parse_u32(sp + 1);
            const char *cl = stristr_n(hdr, hdr_len, "content-length:");
            if (cl) content_len = parse_u32(cl + 15);
            NB.dl_total = content_len;
          }
        } else {
          if (body_got < max_bytes) {
            dst[body_got++] = b;
          } else {
            // Buffer full (e.g. truncated huge Modland directory listing) — stop cleanly
            closed = 1;
          }
        }
        if (--ipd_rem == 0) {
          st = ST_SCAN;
          scan_n = 0;
          if (hdr_done && content_len > 0 && body_got >= content_len) closed = 1;
        }
      }
      continue;
    }

    // Idle while waiting for UART bytes: keep audio playing & update UI progress
    if (g_idle) g_idle();
    if (g_abort && g_abort()) {
      g_aborted = 1;
      esp_at("AT+CIPCLOSE", resp, (int)sizeof(resp), 600u);
      return -2;
    }
    uint32_t now = R_US;
    if (show_progress && (uint32_t)(now - last_ui_us) >= 400000u) {
      last_ui_us = now;
      NB.dl_got = body_got;
      char sb[96];
      char *q = sb, *qe = sb + sizeof(sb);
      *q = 0;
      q = s_cat(q, qe, "Downloading: ");
      q = s_u32(q, qe, body_got / 1024u);
      if (content_len > 0) {
        q = s_cat(q, qe, " / ");
        q = s_u32(q, qe, (content_len + 1023u) / 1024u);
        q = s_cat(q, qe, " KB (");
        q = s_u32(q, qe, (uint32_t)(((uint64_t)body_got * 100u) / content_len));
        q = s_cat(q, qe, "%)  [Esc: cancel]");
      } else {
        q = s_cat(q, qe, " KB...  [Esc: cancel]");
      }
      nb_status(sb);
    }
    // Idle timeout: 10s before first byte, 12s after body started (handles internet stalls)
    uint32_t idle_lim = hdr_done ? 12000000u : 10000000u;
    if ((uint32_t)(now - last_rx_us) > idle_lim) break;
  }

  esp_at("AT+CIPCLOSE", resp, (int)sizeof(resp), 600u);
  if (out_status) *out_status = http_status;
  *out_len = body_got;
  NB.dl_got = body_got;
  if (http_status != 200 || body_got == 0) {
    char sb[80];
    char *q = sb, *qe = sb + sizeof(sb);
    *q = 0;
    q = s_cat(q, qe, "HTTP error ");
    q = s_u32(q, qe, (uint32_t)http_status);
    nb_status(sb);
    return -1;
  }
  if (content_len > 0 && body_got < content_len && body_got < max_bytes) {
    char sb[96];
    char *q = sb, *qe = sb + sizeof(sb);
    *q = 0;
    q = s_cat(q, qe, "Incomplete download: ");
    q = s_u32(q, qe, body_got / 1024u);
    q = s_cat(q, qe, " / ");
    q = s_u32(q, qe, (content_len + 1023u) / 1024u);
    q = s_cat(q, qe, " KB (retry Enter)");
    nb_status(sb);
    return -1;
  }
  return 0;
}

// ---- URL decode & HTML helpers ----

static int hex_val(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static void url_decode(const char *src, char *dst, int cap) {
  int i = 0;
  while (src && *src && i + 1 < cap) {
    if (src[0] == '%' && src[1] && src[2]) {
      int hi = hex_val(src[1]), lo = hex_val(src[2]);
      if (hi >= 0 && lo >= 0) {
        uint8_t ch = (uint8_t)((hi << 4) | lo);
        dst[i++] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : '_';
        src += 3;
        continue;
      }
    }
    unsigned char c = (unsigned char)*src++;
    dst[i++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  dst[i] = 0;
}

static void url_encode_query(const char *src, char *dst, int cap) {
  static const char hx[] = "0123456789ABCDEF";
  int i = 0;
  while (src && *src && i + 4 < cap) {
    unsigned char c = (unsigned char)*src++;
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.') {
      dst[i++] = (char)c;
    } else if (c == ' ') {
      dst[i++] = '+';
    } else {
      dst[i++] = '%';
      dst[i++] = hx[c >> 4];
      dst[i++] = hx[c & 15];
    }
  }
  dst[i] = 0;
}

static void fmt_size_str(uint32_t bytes, char out[16]) {
  char *q = out, *qe = out + 16;
  *q = 0;
  if (bytes >= 1024u * 1024u) {
    uint32_t mb10 = (bytes * 10u) / (1024u * 1024u);
    q = s_u32(q, qe, mb10 / 10u);
    q = s_cat(q, qe, ".");
    q = s_u32(q, qe, mb10 % 10u);
    s_cat(q, qe, " MB");
  } else if (bytes >= 1024u) {
    q = s_u32(q, qe, (bytes + 512u) / 1024u);
    s_cat(q, qe, " KB");
  } else if (bytes > 0) {
    q = s_u32(q, qe, bytes);
    s_cat(q, qe, " B");
  }
}

static void add_item(const char *name, const char *host, const char *path,
                     const char *fname, const char *info, uint8_t is_dir, uint8_t action) {
  if (NB.nitems >= NET_MAX_ITEMS) return;
  net_item_t *it = &item_arr()[NB.nitems++];
  memset(it, 0, sizeof(*it));
  s_cat(it->name, it->name + sizeof(it->name), name);
  s_cat(it->host, it->host + sizeof(it->host), host);
  s_cat(it->path, it->path + sizeof(it->path), path);
  s_cat(it->fname, it->fname + sizeof(it->fname), fname);
  if (info && info[0]) s_cat(it->info, it->info + sizeof(it->info), info);
  else s_cat(it->info, it->info + sizeof(it->info), is_dir ? "<DIR>" : "PLAY");
  it->is_dir = is_dir;
  it->action = action;
}

// ---- Root Menu ----

void esp_net_init_root(void) {
  // Wait briefly for SDRAM if needed
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1) && (uint32_t)(R_US - t0) < 200000u) {}

  NB.mode = NET_SRC_ROOT;
  NB.busy = 0;
  NB.search_active = 0;
  NB.nitems = 0;
  NB.sel = 0;
  NB.top = 0;
  NB.items = item_arr();
  cur_cache_key[0] = 0;
  cur_page_kind = 0;
  cur_page_num = 1;
  cur_page_arg[0] = 0;
  s_cat(NB.title, NB.title + sizeof(NB.title), "Online Module Archives (Karabas Go Wi-Fi)");
  s_cat(NB.status, NB.status + sizeof(NB.status), "Select an archive and press Enter (/: Search ModArchive)");

  add_item("[ModArchive]  Top Rated (Best 40 Modules)",    "modarchive.org", "/index.php?request=view_chart&query=topscore", "", "<TOP40>", 1, ACT_MA_TOP_RATED);
  add_item("[ModArchive]  Top Downloads (40 Classics)",    "modarchive.org", "/index.php?request=view_chart&query=tophits",  "", "<TOP40>", 1, ACT_MA_TOP_DL);
  add_item("[ModArchive]  Browse All Modules (A - Z)",     "modarchive.org", "",                                             "", "<A-Z>",   1, ACT_MA_AZ);
  add_item("[ModArchive]  Random Module (Instant Play!)",  "modarchive.org", "/index.php?request=view_random",               "", "<RND>",   0, ACT_MA_RANDOM);
  add_item("[ModArchive]  Search by Name / Artist...",     "modarchive.org", "",                                             "", "<FIND>",  1, ACT_MA_SEARCH);

  add_item("[Modland]     Protracker (.mod)",              "ftp.modland.com", "/pub/modules/Protracker/",                    "", "<DIR>",   1, ACT_ML_DIR);
  add_item("[Modland]     Fasttracker 2 (.xm)",            "ftp.modland.com", "/pub/modules/Fasttracker%202/",               "", "<DIR>",   1, ACT_ML_DIR);
  add_item("[Modland]     Impulse Tracker (.it)",          "ftp.modland.com", "/pub/modules/Impulse%20Tracker/",             "", "<DIR>",   1, ACT_ML_DIR);
  add_item("[Modland]     Screamtracker 3 (.s3m)",         "ftp.modland.com", "/pub/modules/Screamtracker%203/",             "", "<DIR>",   1, ACT_ML_DIR);
  add_item("[Modland]     AHX / HivelyTracker",            "ftp.modland.com", "/pub/modules/AHX/",                           "", "<DIR>",   1, ACT_ML_DIR);
  add_item("[Modland]     All Formats (/pub/modules/)",    "ftp.modland.com", "/pub/modules/",                               "", "<DIR>",   1, ACT_ML_DIR);

  add_item("[ZXArt.ee]    Top PT3 (AY / TurboSound)",      "zxart.ee", "pt3", "", "<TOP40>", 1, ACT_ZX_FMT);
  add_item("[ZXArt.ee]    Top VT2 (Vortex Tracker II)",    "zxart.ee", "vt2", "", "<TOP40>", 1, ACT_ZX_FMT);
  add_item("[ZXArt.ee]    Top TS  (TurboSound 6ch)",       "zxart.ee", "ts",  "", "<TOP40>", 1, ACT_ZX_FMT);
  add_item("[ZXArt.ee]    Top TFC (TurboSound FM)",        "zxart.ee", "tfc", "", "<TOP40>", 1, ACT_ZX_FMT);
  add_item("[ZXArt.ee]    Top TFE (TFM Music Maker)",      "zxart.ee", "tfe", "", "<TOP40>", 1, ACT_ZX_FMT);
  add_item("[ZXArt.ee]    Top MTC (MultiTrack AY)",        "zxart.ee", "mtc", "", "<TOP40>", 1, ACT_ZX_FMT);
  add_item("[ZXArt.ee]    Top COP (SAM Coupe SAA1099)",    "zxart.ee", "cop", "", "<TOP40>", 1, ACT_ZX_FMT);
  add_item("[ZXArt.ee]    Top AY  (ZXAY EMUL)",            "zxart.ee", "ay",  "", "<TOP40>", 1, ACT_ZX_FMT);

  add_item("[Diagnostics] ESP8266 Wi-Fi Connection Test",  "", "", "", "<TEST>", 1, ACT_DIAG);
}

// ---- Parsers for ModArchive, Modland, ZXArt ----

static int parse_modarchive_html(const char *html, uint32_t len, const char *title) {
  NB.mode = NET_SRC_MODARCHIVE;
  NB.nitems = 0;
  NB.sel = 0;
  NB.top = 0;
  s_cat(NB.title, NB.title + sizeof(NB.title), title);

  const char *p = html;
  const char *end = html + len;
  while (p < end && NB.nitems < NET_MAX_ITEMS) {
    const char *m = strstr(p, "downloads.php?moduleid=");
    if (!m || m >= end) break;
    m += 23;
    const char *id_s = m;
    while (m < end && *m >= '0' && *m <= '9') m++;
    int id_len = (int)(m - id_s);
    if (id_len <= 0 || id_len > 10 || m >= end || *m != '#') { p = m; continue; }
    m++; // skip '#'
    const char *fn_s = m;
    while (m < end && *m != '"' && *m != '\'' && *m != '<' && *m != ' ' && *m != '\r' && *m != '\n') m++;
    int fn_len = (int)(m - fn_s);
    if (fn_len <= 0) { p = m; continue; }

    char dl_path[64];
    char *q = dl_path, *qe = dl_path + sizeof(dl_path);
    *q = 0;
    q = s_cat(q, qe, "/downloads.php?moduleid=");
    for (int i = 0; i < id_len && q + 1 < qe; i++) *q++ = id_s[i];
    *q = 0;

    // Deduplicate (ModArchive repeats the download link 2-3 times per row)
    int dup = 0;
    net_item_t *arr = item_arr();
    for (int i = 0; i < NB.nitems; i++) {
      if (strcmp(arr[i].path, dl_path) == 0) { dup = 1; break; }
    }
    if (!dup) {
      char raw_fn[72], dec_fn[72], info[16];
      int n = fn_len < 71 ? fn_len : 71;
      memcpy(raw_fn, fn_s, (size_t)n);
      raw_fn[n] = 0;
      url_decode(raw_fn, dec_fn, (int)sizeof(dec_fn));
      // Search results include size like "142.34KB" / "1.2MB" within the same <tr>
      info[0] = 0;
      const char *tr_end = strstr(m, "</tr>");
      const char *lim = (tr_end && tr_end < m + 900) ? tr_end : (m + 600 < end ? m + 600 : end);
      for (const char *s = m; s + 2 < lim; s++) {
        if ((s[0] == 'K' || s[0] == 'M') && s[1] == 'B' && s > m && (s[-1] >= '0' && s[-1] <= '9')) {
          const char *ns = s - 1;
          while (ns > m && ((ns[-1] >= '0' && ns[-1] <= '9') || ns[-1] == '.')) ns--;
          int slen = (int)((s + 2) - ns);
          if (slen > 2 && slen < 12) {
            memcpy(info, ns, (size_t)slen);
            info[slen] = 0;
            break;
          }
        }
      }
      if (!info[0]) {
        char *iq = info, *ie = info + sizeof(info);
        *iq = 0;
        iq = s_cat(iq, ie, "#");
        s_u32(iq, ie, (uint32_t)(NB.nitems + 1));
      }
      add_item(dec_fn, "api.modarchive.org", dl_path, dec_fn, info, 0, ACT_NONE);
    }
    p = m;
  }
  return NB.nitems;
}

static int parse_modland_html(const char *html, uint32_t len, const char *dir_path) {
  NB.mode = NET_SRC_MODLAND;
  NB.nitems = 0;
  NB.sel = 0;
  NB.top = 0;
  s_cat(ml_cur_path, ml_cur_path + sizeof(ml_cur_path), dir_path);
  char tit[84];
  char *tp = tit, *te = tit + sizeof(tit);
  *tp = 0;
  tp = s_cat(tp, te, "Modland: ");
  s_cat(tp, te, dir_path);
  s_cat(NB.title, NB.title + sizeof(NB.title), tit);

  const char *p = html;
  const char *end = html + len;
  while (p < end && NB.nitems < NET_MAX_ITEMS) {
    const char *a = strstr(p, "<a href=\"");
    if (!a || a >= end) break;
    a += 9;
    const char *hs = a;
    while (a < end && *a != '"') a++;
    if (a >= end) break;
    int hlen = (int)(a - hs);
    p = a + 1;
    if (hlen <= 0 || hlen > 120) continue;
    // Skip query sort links, parent link, absolute external links
    if (hs[0] == '?' || hs[0] == '/' || (hlen >= 3 && memcmp(hs, "../", 3) == 0)) continue;
    if (hlen >= 4 && memcmp(hs, "http", 4) == 0) continue;

    char href[128];
    memcpy(href, hs, (size_t)hlen);
    href[hlen] = 0;

    uint8_t is_dir = (href[hlen - 1] == '/') ? 1 : 0;
    char full_path[160];
    char *q = full_path, *qe = full_path + sizeof(full_path);
    *q = 0;
    q = s_cat(q, qe, dir_path);
    q = s_cat(q, qe, href);

    char dec[72], disp[72], info[16];
    url_decode(href, dec, (int)sizeof(dec));
    info[0] = 0;
    if (is_dir) {
      char *dp = disp, *de = disp + sizeof(disp);
      *dp = 0;
      dp = s_cat(dp, de, "[DIR] ");
      s_cat(dp, de, dec);
      s_cat(info, info + sizeof(info), "<DIR>");
    } else {
      s_cat(disp, disp + sizeof(disp), dec);
      // Modland HTML has: <td class="size">   146528</td> right after the link
      const char *sz_p = strstr(p, "class=\"size\">");
      if (sz_p && sz_p < p + 200) {
        uint32_t sz_b = parse_u32(sz_p + 13);
        if (sz_b > 0) fmt_size_str(sz_b, info);
      }
    }
    add_item(disp, "ftp.modland.com", full_path, dec, info, is_dir, is_dir ? ACT_ML_DIR : ACT_NONE);
  }
  return NB.nitems;
}

// Tiny JSON string extractor: finds `"key":"value"` starting at `p`, writes unescaped value.
static const char *json_str_field(const char *p, const char *end, const char *key, char *out, int cap) {
  int klen = (int)strlen(key);
  while (p < end) {
    const char *f = strstr(p, key);
    if (!f || f >= end) return 0;
    f += klen;
    while (f < end && (*f == ' ' || *f == ':')) f++;
    if (f >= end || *f != '"') { p = f; continue; }
    f++;
    int i = 0;
    while (f < end && *f != '"') {
      if (*f == '\\' && f + 1 < end) {
        f++;
        char c = *f++;
        if (c == 'u' && f + 4 <= end) { f += 4; if (i + 1 < cap) out[i++] = '?'; continue; }
        if (i + 1 < cap) out[i++] = (c == '/' || c == '"' || c == '\\') ? c : ' ';
      } else {
        unsigned char c = (unsigned char)*f++;
        if (i + 1 < cap) out[i++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
      }
    }
    out[i] = 0;
    return (f < end) ? (f + 1) : end;
  }
  return 0;
}

static int parse_zxart_json(const char *json, uint32_t len, const char *fmt) {
  NB.mode = NET_SRC_ZXART;
  NB.nitems = 0;
  NB.sel = 0;
  NB.top = 0;
  char tit[84];
  char *tp = tit, *te = tit + sizeof(tit);
  *tp = 0;
  tp = s_cat(tp, te, "ZXArt.ee Top: ");
  s_cat(tp, te, fmt);
  s_cat(NB.title, NB.title + sizeof(NB.title), tit);

  const char *p = json;
  const char *end = json + len;
  while (p < end && NB.nitems < NET_MAX_ITEMS) {
    const char *id_k = strstr(p, "\"id\":");
    if (!id_k || id_k >= end) break;
    const char *id_v = id_k + 5;
    while (id_v < end && (*id_v == ' ' || *id_v == '"')) id_v++;
    uint32_t id = parse_u32(id_v);
    if (id == 0) { p = id_v + 1; continue; }

    // Bound this object roughly to the next `"id":`
    const char *next_id = strstr(id_v, "\"id\":");
    const char *obj_end = (next_id && next_id < end) ? next_id : end;

    char title[64]; title[0] = 0;
    char orig[160]; orig[0] = 0;
    char tm[16];    tm[0] = 0;
    char rat[12];   rat[0] = 0;
    json_str_field(id_v, obj_end, "\"title\"", title, (int)sizeof(title));
    json_str_field(id_v, obj_end, "\"time\"", tm, (int)sizeof(tm));
    json_str_field(id_v, obj_end, "\"rating\"", rat, (int)sizeof(rat));
    json_str_field(id_v, obj_end, "\"originalUrl\"", orig, (int)sizeof(orig));

    if (orig[0]) {
      // Extract clean filename after "filename:" if present, else "<id>.<fmt>"
      char fn[72];
      const char *fn_p = strstr(orig, "filename:");
      if (fn_p) {
        url_decode(fn_p + 9, fn, (int)sizeof(fn));
      } else {
        char *fq = fn, *fe = fn + sizeof(fn);
        *fq = 0;
        fq = s_u32(fq, fe, id);
        fq = s_cat(fq, fe, ".");
        s_cat(fq, fe, fmt);
      }
      // ZXArt sometimes uses .mt3 for TurboSound PT3; map .mt3 -> .pt3 so fmt_by_ext matches!
      int fl = (int)strlen(fn);
      if (fl >= 4 && (memcmp(fn + fl - 4, ".mt3", 4) == 0 || memcmp(fn + fl - 4, ".MT3", 4) == 0)) {
        fn[fl - 3] = 'p';
      }

      char dl_path[48];
      char *dq = dl_path, *de = dl_path + sizeof(dl_path);
      *dq = 0;
      dq = s_cat(dq, de, "/file/id:");
      s_u32(dq, de, id);

      char disp[72], info[16];
      if (title[0]) {
        char *dp = disp, *dpe = disp + sizeof(disp);
        *dp = 0;
        dp = s_cat(dp, dpe, title);
        dp = s_cat(dp, dpe, "  [");
        dp = s_cat(dp, dpe, fmt);
        s_cat(dp, dpe, "]");
      } else {
        s_cat(disp, disp + sizeof(disp), fn);
      }
      info[0] = 0;
      {
        char *iq = info, *ie = info + sizeof(info);
        *iq = 0;
        // Strip fractional seconds from "3:14.88" -> "3:14"
        char *dot = strchr(tm, '.');
        if (dot) *dot = 0;
        if (tm[0]) iq = s_cat(iq, ie, tm);
        if (rat[0]) {
          if (tm[0]) iq = s_cat(iq, ie, " *");
          else iq = s_cat(iq, ie, "*");
          if (rat[0] && rat[1] && rat[2]) { rat[3] = 0; }
          s_cat(iq, ie, rat);
        }
      }
      add_item(disp, "zxart.ee", dl_path, fn, info, 0, ACT_NONE);
    }
    p = obj_end;
  }
  return NB.nitems;
}

// ---- Actions ----

static int fetch_and_play_module(const char *host, const char *path, const char *fname,
                                 const uint8_t **out_buf, uint32_t *out_size, const char **out_fname) {
  NB.busy = 1;
  char sb[96];
  char *q = sb, *qe = sb + sizeof(sb);
  *q = 0;
  q = s_cat(q, qe, "Connecting to ");
  q = s_cat(q, qe, host);
  q = s_cat(q, qe, "...");
  nb_status(sb);

  uint8_t *stage = (uint8_t *)(uintptr_t)NET_STAGE_BASE;
  uint32_t got = 0;
  int st = 0;
  int rc = esp_http_get(host, path, stage, NET_STAGE_MAX, &got, &st, 1);
  NB.busy = 0;
  R_ESP_OWN = 0;
  if (rc != 0) {
    if (rc == -2) nb_status("Download cancelled");
    return -1;
  }

  NB.has_last_dl = 1;
  NB.last_size = got;
  s_cat(NB.last_fname, NB.last_fname + sizeof(NB.last_fname), fname);

  q = sb; *q = 0;
  q = s_cat(q, qe, "Loaded ");
  q = s_u32(q, qe, got / 1024u);
  q = s_cat(q, qe, " KB: ");
  q = s_cat(q, qe, fname);
  nb_status(sb);

  if (out_buf) *out_buf = stage;
  if (out_size) *out_size = got;
  if (out_fname) *out_fname = NB.last_fname;
  return 1;
}

static void add_page_nav_items(int page, int has_more) {
  if (page > 1) {
    char lbl[40];
    char *q = lbl, *qe = lbl + sizeof(lbl); *q = 0;
    q = s_cat(q, qe, "[<- Prev Page (Page "); q = s_u32(q, qe, (uint32_t)(page - 1)); s_cat(q, qe, ")]");
    add_item(lbl, "", "", "", "<PREV>", 1, ACT_PAGE_PREV);
  }
  if (has_more) {
    char lbl[40];
    char *q = lbl, *qe = lbl + sizeof(lbl); *q = 0;
    q = s_cat(q, qe, "[Next Page -> (Page "); q = s_u32(q, qe, (uint32_t)(page + 1)); s_cat(q, qe, ")]");
    add_item(lbl, "", "", "", "<NEXT>", 1, ACT_PAGE_NEXT);
  }
}

static int load_paged_view(int kind, const char *arg, int page) {
  if (page < 1) page = 1;
  cache_save_cursor();
  cur_page_kind = kind;
  cur_page_num = page;
  s_cat(cur_page_arg, cur_page_arg + sizeof(cur_page_arg), arg);

  char ckey[176];
  char *ck = ckey, *ce = ckey + sizeof(ckey); *ck = 0;
  ck = s_cat(ck, ce, kind == 1 ? "ZXP:" : kind == 2 ? "MAZ:" : kind == 3 ? "MAS:" : "ZXS:");
  ck = s_cat(ck, ce, arg);
  ck = s_cat(ck, ce, "#");
  s_u32(ck, ce, (uint32_t)page);

  if (cache_load(ckey)) {
    nb_status("Loaded from cache  (Enter: play, [/]: prev/next page, S: save SD2)");
    return 0;
  }

  uint8_t *work = (uint8_t *)(uintptr_t)NET_WORK_BASE;
  uint32_t got = 0;
  int st = 0;
  char path[220], tit[84];
  char *p = path, *end = path + sizeof(path); *p = 0;
  char *tp = tit, *te = tit + sizeof(tit); *tp = 0;

  if (kind == 1 || kind == 4) { // ZXArt.ee (format or search)
    uint32_t start = (uint32_t)(page - 1) * 40u;
    p = s_cat(p, end, "/api/export:zxMusic/limit:40/start:");
    p = s_u32(p, end, start);
    if (kind == 1) {
      p = s_cat(p, end, "/order:rating,desc/filter:zxMusicFormat=");
      s_cat(p, end, arg);
    } else {
      char enc[128];
      url_encode_query(arg, enc, (int)sizeof(enc));
      p = s_cat(p, end, "/order:rating,desc/filter:zxMusicSearch=");
      s_cat(p, end, enc);
    }
    NB.busy = 1;
    nb_status(kind == 4 ? "Searching ZXArt.ee..." : "Loading ZXArt.ee page...");
    int rc = esp_http_get("zxart.ee", path, work, NET_WORK_MAX - 1, &got, &st, 1);
    NB.busy = 0; R_ESP_OWN = 0;
    if (rc != 0) return -1;
    work[got] = 0;
    int n = parse_zxart_json((const char *)work, got, kind == 1 ? arg : "zx");
    tp = s_cat(tp, te, kind == 4 ? "ZXArt Search: " : "ZXArt.ee: "); tp = s_cat(tp, te, arg);
    tp = s_cat(tp, te, "  (Page "); tp = s_u32(tp, te, (uint32_t)page); s_cat(tp, te, ")");
    s_cat(NB.title, NB.title + sizeof(NB.title), tit);
    add_page_nav_items(page, n >= 40);
    cache_store(ckey);
    char sb[96]; char *q = sb, *qe = sb + sizeof(sb); *q = 0;
    q = s_u32(q, qe, (uint32_t)n);
    s_cat(q, qe, " tracks  (Enter: play, [/]: page, S: save SD2)");
    nb_status(sb);
    return 0;
  }

  if (kind == 2) { // ModArchive A-Z
    p = s_cat(p, end, "/index.php?request=view_by_list&query=");
    p = s_cat(p, end, arg);
    p = s_cat(p, end, "&page=");
    s_u32(p, end, (uint32_t)page);
    tp = s_cat(tp, te, "ModArchive ["); tp = s_cat(tp, te, arg);
    tp = s_cat(tp, te, "]  (Page "); tp = s_u32(tp, te, (uint32_t)page); s_cat(tp, te, ")");
  } else { // ModArchive Search
    char enc[128];
    url_encode_query(arg, enc, (int)sizeof(enc));
    p = s_cat(p, end, "/index.php?request=search&query=");
    p = s_cat(p, end, enc);
    p = s_cat(p, end, "&submit=Find&search_type=filename_or_songtitle&page=");
    s_u32(p, end, (uint32_t)page);
    tp = s_cat(tp, te, "ModArchive Search: "); tp = s_cat(tp, te, arg);
    tp = s_cat(tp, te, " (P"); tp = s_u32(tp, te, (uint32_t)page); s_cat(tp, te, ")");
  }

  NB.busy = 1;
  nb_status("Loading ModArchive page...");
  int rc = esp_http_get("modarchive.org", path, work, NET_WORK_MAX - 1, &got, &st, 1);
  NB.busy = 0; R_ESP_OWN = 0;
  if (rc != 0) return -1;
  work[got] = 0;
  int n = parse_modarchive_html((const char *)work, got, tit);
  add_page_nav_items(page, n >= 20);
  cache_store(ckey);
  char sb[96]; char *q = sb, *qe = sb + sizeof(sb); *q = 0;
  q = s_u32(q, qe, (uint32_t)n);
  s_cat(q, qe, " modules  (Enter: play, [/]: page, S: save SD2)");
  nb_status(sb);
  return 0;
}

int esp_net_page(int delta, net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn) {
  g_redraw = redraw; g_idle = idle; g_abort = abort_fn; g_aborted = 0;
  if (cur_page_kind == 0) return 0;
  int next_p = cur_page_num + delta;
  if (next_p < 1) return 0;
  return load_paged_view(cur_page_kind, cur_page_arg, next_p);
}

int esp_net_search(const char *query, net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn) {
  g_redraw = redraw; g_idle = idle; g_abort = abort_fn; g_aborted = 0;
  if (!query || !query[0]) return 0;
  if (NB.mode == NET_SRC_ZXART) {
    return load_paged_view(4, query, 1);
  }
  if (NB.mode == NET_SRC_MODLAND && NB.items && NB.nitems > 0) {
    // Instant jump to first matching folder/file in current Modland listing
    for (int i = 0; i < NB.nitems; i++) {
      const char *nm = NB.items[i].name;
      if (stristr_n(nm, (int)strlen(nm), query)) {
        NB.sel = i;
        NB.top = i > 4 ? i - 4 : 0;
        nb_status("Jumped to match in current Modland folder");
        return 0;
      }
    }
    nb_status("Not found in current Modland folder");
    return 0;
  }
  return load_paged_view(3, query, 1);
}

int esp_net_activate(int idx, const uint8_t **out_buf, uint32_t *out_size, const char **out_fname,
                     net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn) {
  g_redraw = redraw; g_idle = idle; g_abort = abort_fn; g_aborted = 0;
  if (idx < 0 || idx >= NB.nitems) return -1;

  // Copy item fields locally because item_arr() will be overwritten when fetching a new list!
  net_item_t cur = item_arr()[idx];
  uint8_t *work = (uint8_t *)(uintptr_t)NET_WORK_BASE;
  uint32_t got = 0;
  int st = 0;

  if (cur.action == ACT_DIAG) {
    NB.mode = NET_SRC_DIAG;
    esp_net_run_test(redraw, idle, abort_fn);
    return 0;
  }
  if (cur.action == ACT_MA_SEARCH) {
    NB.search_active = 1;
    NB.search_buf[0] = 0;
    NB.search_len = 0;
    nb_status("Type search query and press Enter (Esc to cancel)");
    return 0;
  }
  if (cur.action == ACT_PAGE_PREV) {
    return load_paged_view(cur_page_kind, cur_page_arg, cur_page_num - 1);
  }
  if (cur.action == ACT_PAGE_NEXT) {
    return load_paged_view(cur_page_kind, cur_page_arg, cur_page_num + 1);
  }
  if (cur.action == ACT_MA_AZ) {
    cache_save_cursor();
    NB.mode = NET_SRC_MODARCHIVE;
    NB.nitems = 0; NB.sel = 0; NB.top = 0;
    cur_cache_key[0] = 0; cur_page_kind = 0;
    s_cat(NB.title, NB.title + sizeof(NB.title), "ModArchive: Browse All Modules (A - Z)");
    add_item("[0-9]  Modules starting with numbers / symbols", "modarchive.org", "0-9", "", "<DIR>", 1, ACT_MA_LETTER);
    for (char c = 'A'; c <= 'Z'; c++) {
      char lbl[40], qs[4];
      qs[0] = c; qs[1] = 0;
      char *q = lbl, *qe = lbl + sizeof(lbl); *q = 0;
      q = s_cat(q, qe, "["); q = s_cat(q, qe, qs); s_cat(q, qe, "]    Modules starting with ");
      s_cat(lbl + strlen(lbl), qe, qs);
      add_item(lbl, "modarchive.org", qs, "", "<DIR>", 1, ACT_MA_LETTER);
    }
    nb_status("Select a letter and press Enter (Backspace: back)");
    return 0;
  }
  if (cur.action == ACT_MA_LETTER) {
    return load_paged_view(2, cur.path, 1);
  }
  if (cur.action == ACT_MA_TOP_RATED || cur.action == ACT_MA_TOP_DL) {
    cur_page_kind = 0;
    cache_save_cursor();
    char ckey[176];
    char *ck = ckey, *ce = ckey + sizeof(ckey); *ck = 0;
    ck = s_cat(ck, ce, "MA:"); s_cat(ck, ce, cur.path);
    if (cache_load(ckey)) {
      nb_status("Loaded from cache  (Enter: play, S: save SD2, Backspace: back)");
      return 0;
    }
    NB.busy = 1;
    nb_status("Loading ModArchive chart...");
    int rc = esp_http_get(cur.host, cur.path, work, NET_WORK_MAX - 1, &got, &st, 1);
    NB.busy = 0;
    R_ESP_OWN = 0;
    if (rc != 0) return -1;
    work[got] = 0;
    int n = parse_modarchive_html((const char *)work, got, cur.name);
    cache_store(ckey);
    char sb[80];
    char *q = sb, *qe = sb + sizeof(sb);
    *q = 0;
    q = s_u32(q, qe, (uint32_t)n);
    q = s_cat(q, qe, " modules loaded  (Enter: play, S: save to SD2)");
    nb_status(sb);
    return 0;
  }
  if (cur.action == ACT_MA_RANDOM) {
    NB.busy = 1;
    nb_status("Picking a random module from ModArchive...");
    int rc = esp_http_get(cur.host, cur.path, work, NET_WORK_MAX - 1, &got, &st, 0);
    NB.busy = 0;
    if (rc != 0) { R_ESP_OWN = 0; return -1; }
    work[got] = 0;
    // Parse single random module without clobbering root menu!
    const char *m = strstr((const char *)work, "downloads.php?moduleid=");
    if (!m) { R_ESP_OWN = 0; nb_status("Random module parse failed"); return -1; }
    m += 23;
    const char *id_s = m;
    while (*m >= '0' && *m <= '9') m++;
    int id_len = (int)(m - id_s);
    if (id_len <= 0 || *m != '#') { R_ESP_OWN = 0; nb_status("Random module ID not found"); return -1; }
    m++;
    const char *fn_s = m;
    while (*m && *m != '"' && *m != '\'' && *m != '<' && *m != ' ') m++;
    int fn_len = (int)(m - fn_s);
    char dl_path[64], raw_fn[72], dec_fn[72];
    char *q = dl_path, *qe = dl_path + sizeof(dl_path);
    *q = 0;
    q = s_cat(q, qe, "/downloads.php?moduleid=");
    for (int i = 0; i < id_len && q + 1 < qe; i++) *q++ = id_s[i];
    *q = 0;
    int n = fn_len < 71 ? fn_len : 71;
    memcpy(raw_fn, fn_s, (size_t)n); raw_fn[n] = 0;
    url_decode(raw_fn, dec_fn, (int)sizeof(dec_fn));
    return fetch_and_play_module("api.modarchive.org", dl_path, dec_fn, out_buf, out_size, out_fname);
  }
  if (cur.action == ACT_ML_DIR) {
    cache_save_cursor();
    char ckey[176];
    char *ck = ckey, *ce = ckey + sizeof(ckey); *ck = 0;
    ck = s_cat(ck, ce, "ML:"); s_cat(ck, ce, cur.path);
    if (cache_load(ckey)) {
      nb_status("Cached directory  (Enter: open/play, Backspace: up)");
      return 0;
    }
    NB.busy = 1;
    nb_status("Loading Modland directory...");
    int rc = esp_http_get("ftp.modland.com", cur.path, work, NET_WORK_MAX - 1, &got, &st, 1);
    NB.busy = 0;
    R_ESP_OWN = 0;
    if (rc != 0) return -1;
    work[got] = 0;
    int n = parse_modland_html((const char *)work, got, cur.path);
    cache_store(ckey);
    char sb[80];
    char *q = sb, *qe = sb + sizeof(sb);
    *q = 0;
    q = s_u32(q, qe, (uint32_t)n);
    q = s_cat(q, qe, " entries  (Enter: open/play, Backspace: up)");
    nb_status(sb);
    return 0;
  }
  if (cur.action == ACT_ZX_FMT) {
    return load_paged_view(1, cur.path, 1);
  }

  // Regular playable module item
  return fetch_and_play_module(cur.host, cur.path, cur.fname, out_buf, out_size, out_fname);
}

int esp_net_back(net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn) {
  g_redraw = redraw; g_idle = idle; g_abort = abort_fn; g_aborted = 0;
  cache_save_cursor();
  if (NB.mode == NET_SRC_MODLAND) {
    // Strip last segment from ml_cur_path (e.g. "/pub/modules/Protracker/4-Mat/" -> "/pub/modules/Protracker/")
    int len = (int)strlen(ml_cur_path);
    if (len > 13 && memcmp(ml_cur_path, "/pub/modules/", 13) == 0) {
      int pos = len - 2; // before trailing '/'
      while (pos > 0 && ml_cur_path[pos] != '/') pos--;
      if (pos >= 12) {
        char parent[160];
        memcpy(parent, ml_cur_path, (size_t)(pos + 1));
        parent[pos + 1] = 0;
        char ckey[176];
        char *ck = ckey, *ce = ckey + sizeof(ckey); *ck = 0;
        ck = s_cat(ck, ce, "ML:"); s_cat(ck, ce, parent);
        if (cache_load(ckey)) {
          nb_status("Cached directory  (Enter: open/play, Backspace: up)");
          return 0;
        }
        NB.busy = 1;
        nb_status("Loading parent directory...");
        uint8_t *work = (uint8_t *)(uintptr_t)NET_WORK_BASE;
        uint32_t got = 0; int st = 0;
        int rc = esp_http_get("ftp.modland.com", parent, work, NET_WORK_MAX - 1, &got, &st, 1);
        NB.busy = 0;
        R_ESP_OWN = 0;
        if (rc == 0) {
          work[got] = 0;
          parse_modland_html((const char *)work, got, parent);
          cache_store(ckey);
          nb_status("Enter: open/play   Backspace: up");
          return 0;
        }
      }
    }
  }
  esp_net_init_root();
  return 0;
}

const uint8_t *esp_net_last_buf(uint32_t *out_size, const char **out_fname) {
  if (!NB.has_last_dl || !NB.last_size) return 0;
  if (out_size) *out_size = NB.last_size;
  if (out_fname) *out_fname = NB.last_fname;
  return (const uint8_t *)(uintptr_t)NET_STAGE_BASE;
}

net_browser_view_t *esp_net_view(void) { return &NB; }
void esp_net_release(void) {
  if (esp_inited && esp_baud != 115200u) {
    char resp[64];
    esp_set_own_div(1, esp_cur_div);
    esp_at("AT+UART_CUR=115200,8,1,0,2", resp, (int)sizeof(resp), 300u);
    wait_us(10000u);
  }
  esp_inited = 0;
  esp_baud = 115200u;
  esp_set_own_div(0, 651u);
}
const net_test_view_t *esp_net_test_view(void) { return &NT; }

// ---- Diagnostics Test ----

static void log_nonempty_lines(uint8_t col, const char *prefix, const char *text, int max_lines) {
  const char *p = text;
  int shown = 0;
  while (*p && shown < max_lines) {
    while (*p == '\r' || *p == '\n') p++;
    if (!*p) break;
    const char *e = p;
    while (*e && *e != '\r' && *e != '\n') e++;
    int n = (int)(e - p);
    if (n > 0 && !((n == 2 && memcmp(p, "OK", 2) == 0) ||
                   (n >= 2 && memcmp(p, "AT", 2) == 0 && (n == 2 || p[2] == '+' || p[2] == 'E')))) {
      char line[NET_LOG_COLS];
      char *d = line, *end = line + sizeof(line);
      *d = 0;
      d = s_cat(d, end, prefix);
      for (int i = 0; i < n && d + 1 < end; i++) {
        unsigned char c = (unsigned char)p[i];
        *d++ = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
      }
      *d = 0;
      net_log(col, line);
      shown++;
    }
    p = e;
  }
}

static void diag_http(const char *label, const char *host, const char *path) {
  if (g_aborted) return;
  net_log2(NET_COL_WARN, label, " -> testing...");
  uint32_t t0 = R_US;
  uint8_t *work = (uint8_t *)(uintptr_t)NET_WORK_BASE;
  uint32_t got = 0; int st = 0;
  int rc = esp_http_get(host, path, work, 2048, &got, &st, 0);
  uint32_t ms = (uint32_t)(R_US - t0) / 1000u;
  char msg[NET_LOG_COLS];
  char *q = msg, *qe = msg + sizeof(msg);
  *q = 0;
  if (rc == 0) {
    q = s_cat(q, qe, "  OK (HTTP "); q = s_u32(q, qe, (uint32_t)st);
    q = s_cat(q, qe, ", "); q = s_u32(q, qe, got);
    q = s_cat(q, qe, " B, "); q = s_u32(q, qe, ms);
    q = s_cat(q, qe, " ms)");
    net_log(NET_COL_OK, msg);
  } else {
    q = s_cat(q, qe, "  FAIL (HTTP "); q = s_u32(q, qe, (uint32_t)st);
    q = s_cat(q, qe, ", "); q = s_u32(q, qe, ms);
    q = s_cat(q, qe, " ms)");
    net_log(NET_COL_ERR, msg);
  }
}

void esp_net_run_test(net_redraw_fn redraw, net_idle_fn idle, net_abort_fn abort_fn) {
  memset(&NT, 0, sizeof(NT));
  NT.running = 1;
  NT.done = 0;
  g_redraw = redraw; g_idle = idle; g_abort = abort_fn; g_aborted = 0;
  esp_inited = 0;

  net_log(NET_COL_HEAD, "ESP8266 Wi-Fi & Online Archive Diagnostics");
  R_ESP_OWN = 1;
  wait_us(40000u);
  esp_flush_rx();

  char resp[512];
  if (!esp_ensure_ready()) {
    net_log(NET_COL_ERR, "FAIL: ESP8266 did not answer AT");
    goto finish;
  }
  {
    char bm[64];
    char *q = bm, *qe = bm + sizeof(bm);
    *q = 0;
    q = s_cat(q, qe, "1. AT: OK (");
    q = s_u32(q, qe, esp_baud);
    s_cat(q, qe, " baud 8N1 + CTS)");
    net_log(NET_COL_OK, bm);
  }
  if (esp_at("AT+GMR", resp, (int)sizeof(resp), 1500u) == 1) {
    net_log(NET_COL_OK, "2. Firmware:");
    log_nonempty_lines(NET_COL_INFO, "   ", resp, 3);
  }
  if (esp_at("AT+CWJAP?", resp, (int)sizeof(resp), 1500u) == 1) {
    net_log(NET_COL_OK, "3. Wi-Fi:");
    log_nonempty_lines(NET_COL_INFO, "   ", resp, 2);
  }
  if (esp_at("AT+CIFSR", resp, (int)sizeof(resp), 1500u) == 1) {
    net_log(NET_COL_OK, "4. IP:");
    log_nonempty_lines(NET_COL_INFO, "   ", resp, 2);
  }

  diag_http("5. ModArchive HTTP", "modarchive.org", "/index.php?request=view_random");
  diag_http("6. Modland HTTP",    "ftp.modland.com", "/pub/modules/");
  diag_http("7. ZXArt.ee HTTP",   "zxart.ee", "/api/export:zxMusic/limit:1/filter:zxMusicFormat=pt3");

finish:
  esp_net_release();
  NT.running = 0;
  NT.done = 1;
  net_log(NET_COL_HEAD, "Done! Backspace: back to Online menu   Esc / F4: close");
}
