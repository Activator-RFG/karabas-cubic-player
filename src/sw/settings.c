// The player's own state in the kgo2 file /config/musicplayer.ini (SD1, written by the firmware):
// [player] dir=..., file=..., volume=...
#include <string.h>
#include <stdlib.h>
#include "settings.h"
#include "rpc.h"

#define SECT "player"

static char *put(char *p, const char *s) {
  while (s && *s) *p++ = *s++;
  *p++ = 0;
  return p;
}

static void copy(char *d, int cap, const char *s) {
  int i = 0;
  for (; s && s[i] && i < cap - 1; i++) d[i] = s[i];
  if (cap > 0) d[i] = 0;
}

static int get_value(const uint8_t **q, const uint8_t *end, char *out, int cap) {
  if (*q >= end) return 0;
  int found = *(*q)++;
  const char *s = (const char *) *q;
  while (*q < end && **q) (*q)++;
  if (*q < end) (*q)++;
  if (found) copy(out, cap, s);
  return found;
}

int settings_load(char *dir, int dir_cap, char *file, int file_cap, int *volume) {
  if (dir_cap > 0) copy(dir, dir_cap, "/");
  if (file_cap > 0) file[0] = 0;
  *volume = -1;
  if (!rpc_enabled()) return -1;

  char req[96], *p = req;
  p = put(p, "1");
  p = put(p, SECT); p = put(p, "dir");
  p = put(p, SECT); p = put(p, "file");
  p = put(p, SECT); p = put(p, "volume");
  uint8_t resp[192];
  uint16_t rn = 0;
  int rc = rpc_call(RPC_CFG, 0, req, (uint16_t) (p - req), resp, sizeof(resp), &rn, 1500);
  if (rc != RPC_OK) return rc;

  char v[96];
  const uint8_t *q = resp, *end = resp + rn;
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v)) && v[0] == '/') copy(dir, dir_cap, v);
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v))) copy(file, file_cap, v);
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v)) && v[0]) {
    int n = atoi(v);
    if (n < 0) n = 0;
    if (n > 64) n = 64;
    *volume = n;
  }
  return 0;
}

int settings_save(const char *dir, const char *file, int volume) {
  if (!rpc_enabled()) return -1;
  char num[8], *q = num;
  if (volume < 0) volume = 0;
  if (volume > 64) volume = 64;
  if (volume >= 10) *q++ = (char) ('0' + volume / 10);
  *q++ = (char) ('0' + volume % 10);
  *q = 0;

  char req[384], *p = req;
  p = put(p, "1");
  p = put(p, SECT); p = put(p, "dir");  p = put(p, dir ? dir : "/");
  p = put(p, SECT); p = put(p, "file"); p = put(p, file ? file : "");
  p = put(p, SECT); p = put(p, "volume"); p = put(p, num);
  uint8_t resp[16];
  uint16_t rn = 0;
  int rc = rpc_call(RPC_CFG, 1, req, (uint16_t) (p - req), resp, sizeof(resp), &rn, 1500);
  if (rc != RPC_OK) return rc;
  // file 1 is written at once by the firmware; SAVE is kept for a staged implementation
  rpc_call(RPC_CFG, 2, "1", 2, resp, sizeof(resp), &rn, 1500);
  return 0;
}

int settings_load_banks(char *sf2_path, int sf2_cap, char *rom_path, int rom_cap, int *midi_sf2, int *hw_mixer) {
  if (sf2_path && sf2_cap > 0) sf2_path[0] = 0;
  if (rom_path && rom_cap > 0) rom_path[0] = 0;
  if (midi_sf2) *midi_sf2 = -1;
  if (hw_mixer) *hw_mixer = -1;
  if (!rpc_enabled()) return -1;

  char req[128], *p = req;
  p = put(p, "1");
  p = put(p, SECT); p = put(p, "sf2");
  p = put(p, SECT); p = put(p, "opl4_rom");
  p = put(p, SECT); p = put(p, "midi_sf2");
  p = put(p, SECT); p = put(p, "hw_mixer");
  uint8_t resp[464];
  uint16_t rn = 0;
  int rc = rpc_call(RPC_CFG, 0, req, (uint16_t)(p - req), resp, sizeof(resp), &rn, 1500);
  if (rc != RPC_OK) return rc;

  char v[192];
  const uint8_t *q = resp, *end = resp + rn;
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v)) && v[0] == '/' && sf2_path) copy(sf2_path, sf2_cap, v);
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v)) && v[0] == '/' && rom_path) copy(rom_path, rom_cap, v);
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v)) && v[0] && midi_sf2) *midi_sf2 = (v[0] == '1') ? 1 : 0;
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v)) && v[0] && hw_mixer) *hw_mixer = (v[0] == '0') ? 0 : 1;
  return 0;
}

int settings_save_banks(const char *sf2_path, const char *rom_path, int midi_sf2, int hw_mixer) {
  if (!rpc_enabled()) return -1;
  char req[480], *p = req;
  p = put(p, "1");
  p = put(p, SECT); p = put(p, "sf2");      p = put(p, sf2_path ? sf2_path : "");
  p = put(p, SECT); p = put(p, "opl4_rom"); p = put(p, rom_path ? rom_path : "");
  p = put(p, SECT); p = put(p, "midi_sf2"); p = put(p, midi_sf2 ? "1" : "0");
  p = put(p, SECT); p = put(p, "hw_mixer"); p = put(p, hw_mixer ? "1" : "0");
  uint8_t resp[16];
  uint16_t rn = 0;
  int rc = rpc_call(RPC_CFG, 1, req, (uint16_t)(p - req), resp, sizeof(resp), &rn, 1500);
  if (rc != RPC_OK) return rc;
  rpc_call(RPC_CFG, 2, "1", 2, resp, sizeof(resp), &rn, 1500);
  return 0;
}

// The .m3u My Playlist edits (L): [player] pl_file=/path.m3u
int settings_load_pl_file(char *path, int cap) {
  if (cap > 0) path[0] = 0;
  if (!rpc_enabled()) return -1;
  char req[32], *p = req;
  p = put(p, "1");
  p = put(p, SECT); p = put(p, "pl_file");
  uint8_t resp[300];
  uint16_t rn = 0;
  int rc = rpc_call(RPC_CFG, 0, req, (uint16_t) (p - req), resp, sizeof(resp), &rn, 1500);
  if (rc != RPC_OK) return rc;
  char v[260];
  const uint8_t *q = resp, *end = resp + rn;
  v[0] = 0;
  if (get_value(&q, end, v, sizeof(v)) && v[0] == '/') copy(path, cap, v);
  return 0;
}

int settings_save_pl_file(const char *path) {
  if (!rpc_enabled()) return -1;
  char req[300], *p = req;
  if (!path || strlen(path) > 255) return -2;
  p = put(p, "1");
  p = put(p, SECT); p = put(p, "pl_file"); p = put(p, path);
  uint8_t resp[16];
  uint16_t rn = 0;
  int rc = rpc_call(RPC_CFG, 1, req, (uint16_t) (p - req), resp, sizeof(resp), &rn, 1500);
  if (rc != RPC_OK) return rc;
  rpc_call(RPC_CFG, 2, "1", 2, resp, sizeof(resp), &rn, 1500);
  return 0;
}
