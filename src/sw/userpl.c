#include <string.h>
#include <stdlib.h>
#include "userpl.h"
#include "playlist.h"

static fs_entry_t ent[USERPL_MAX];
static int count;
static int loaded;
static int dirty;
static char file[FS_PATH_MAX];

int userpl_loaded(void) { return loaded; }
const char *userpl_file(void) { return file; }
int userpl_count(void) { return count; }
fs_entry_t *userpl_entries(void) { return ent; }
int userpl_dirty(void) { return dirty; }

static int set_entry(fs_entry_t *e, const char *path, uint32_t size) {
  int len = (int) strlen(path);
  if (len < 2 || len > USERPL_PATH_MAX || path[0] != '/') return -2;
  char *p = malloc((size_t) len + 1);
  if (!p) return -3;
  memcpy(p, path, (size_t) len + 1);
  char *nm = strrchr(p, '/');
  e->path = p;
  e->name = nm + 1;
  e->size = size;
  e->dir = 0;
  return 0;
}

static void free_all(fs_entry_t *a, int n) {
  for (int i = 0; i < n; i++) { free(a[i].path); memset(&a[i], 0, sizeof(a[i])); }
}

const char *userpl_open_error(int rc) {
  switch (rc) {
    case -1: return "SD2: no card";
    case -3: return "no memory for the playlist";
    case -4: return "playlist file too large";
    case -5: return "playlist too long to edit (500 max)";
    case -6: return "playlist has too long paths";
    case -7: return "only .m3u playlists can be edited";
    default: return "can't read the playlist";
  }
}

int userpl_open(const char *m3u_path) {
  if (!m3u_path || !playlist_is_m3u(m3u_path)) return -7;
  if ((int) strlen(m3u_path) + 5 >= (int) sizeof(file)) return -2;
  if (fs_mount() != 0) return -1;

  char src[FS_PATH_MAX];
  strcpy(src, m3u_path);
  int recovered = 0;
  if (!fs_file_exists(src)) {
    strcat(src, ".bak");                 // an interrupted save left only the old version
    if (fs_file_exists(src)) recovered = 1;
    else src[0] = 0;                     // a new playlist
  }

  // load into a scratch array first: the open list stays if anything fails
  static fs_entry_t tmp[USERPL_MAX];
  int n = 0;
  if (src[0]) {
    fs_entry_t *lst = NULL;
    int got = playlist_load_all(src, &lst);
    if (got < 0) return got == -3 ? -3 : got == -4 ? -4 : got == -1 ? -1 : -2;
    if (got > USERPL_MAX) { fs_free_list(lst, got); return -5; }
    for (int i = 0; i < got; i++) {
      int rc = set_entry(&tmp[n], lst[i].path, 0);
      if (rc) {
        free_all(tmp, n);
        fs_free_list(lst, got);
        return rc == -3 ? -3 : -6;
      }
      n++;
    }
    fs_free_list(lst, got);
  }
  free_all(ent, count);
  memcpy(ent, tmp, (size_t) n * sizeof(ent[0]));
  memset(tmp, 0, sizeof(tmp));
  count = n;
  strcpy(file, m3u_path);
  loaded = 1;
  dirty = recovered;                     // write the .bak's list back under the real name
  return 0;
}

int userpl_add(const char *path, uint32_t size) {
  if (!path) return -2;
  if (count >= USERPL_MAX) return -1;
  int rc = set_entry(&ent[count], path, size);
  if (rc) return rc;
  count++;
  dirty = 1;
  return 0;
}

int userpl_remove(int i) {
  if (i < 0 || i >= count) return -1;
  free(ent[i].path);
  memmove(&ent[i], &ent[i + 1], (size_t) (count - i - 1) * sizeof(ent[0]));
  count--;
  memset(&ent[count], 0, sizeof(ent[0]));
  dirty = 1;
  return 0;
}

int userpl_swap(int i, int j) {
  if (i < 0 || j < 0 || i >= count || j >= count) return -1;
  if (i == j) return 0;
  fs_entry_t t = ent[i];
  ent[i] = ent[j];
  ent[j] = t;
  dirty = 1;
  return 0;
}

void userpl_clear(void) {
  free_all(ent, count);
  count = 0;
  dirty = 1;
}

// A line the reader (playlist.c) would take for something else gets "./" in front: a comment
// (# ;), an AYL block (< >), spaces trimmed away, a quoted name, an AYL "Key=" line.
static int needs_dot(const char *rel) {
  char c = rel[0];
  if (c == '#' || c == ';' || c == '<' || c == '>' || c == ' ' || c == '\t' || c == '"') return 1;
  for (const char *p = rel; *p && *p != '/'; p++) if (*p == '=') return 1;
  return 0;
}

// #EXTM3U, then one path a line (CRLF): relative to the playlist's directory when the track is
// under it (the list then works on a PC too), else absolute from the card root.
static char *build(uint32_t *len_out) {
  char base[FS_PATH_MAX];
  strcpy(base, file);
  char *sl = strrchr(base, '/');
  if (sl) sl[sl == base ? 1 : 0] = 0;   // "/a/b.m3u" -> "/a", "/b.m3u" -> "/"
  int bl = (int) strlen(base);
  int root = (bl == 1);

  uint32_t cap = 16;
  for (int i = 0; i < count; i++) cap += (uint32_t) strlen(ent[i].path) + 4;
  if (cap > PLAYLIST_MAX) return NULL;
  char *buf = malloc(cap + 1);
  if (!buf) return NULL;
  char *q = buf;
  memcpy(q, "#EXTM3U\r\n", 9); q += 9;
  for (int i = 0; i < count; i++) {
    const char *pth = ent[i].path;
    const char *rel = NULL;
    if (root) rel = pth + 1;
    else if (!strncmp(pth, base, (size_t) bl) && pth[bl] == '/') rel = pth + bl + 1;
    const char *w = rel ? rel : pth;
    if (rel && needs_dot(rel)) { *q++ = '.'; *q++ = '/'; }
    size_t n = strlen(w);
    memcpy(q, w, n); q += n;
    *q++ = '\r'; *q++ = '\n';
  }
  *q = 0;
  *len_out = (uint32_t) (q - buf);
  return buf;
}

int userpl_save(userpl_idle_t idle) {
  if (!loaded || !dirty) return FS_SAVE_OK;
  uint32_t len = 0;
  char *buf = build(&len);
  if (!buf) return FS_SAVE_PATH;
  int rc = fs_save_file(file, buf, len, idle);
  free(buf);
  if (rc == FS_SAVE_OK) dirty = 0;
  return rc;
}
