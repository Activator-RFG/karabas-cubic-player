#include <string.h>
#include <stdlib.h>
#include "fs.h"
#include "sd.h"
#include "diskio.h"
#include "diskio_guard.h"

static FATFS fs;
static int mounted = 0;
static FRESULT last_fr = FR_OK;

int fs_last_fr(void) { return (int) last_fr; }

static void full(const char *path, char *out, int size) {
  int i = 0;
  out[i++] = '0';
  out[i++] = ':';
  if (*path != '/') out[i++] = '/';
  while (*path && i < size - 1) out[i++] = *path++;
  out[i] = 0;
}

int fs_mount(void) {
  if (mounted) return 0;
  last_fr = f_mount(&fs, "0:", 1);
  if (last_fr != FR_OK) return -1;
  mounted = 1;
  return 0;
}

static int hidden(const FILINFO *fi) {
  if (fi->fname[0] == '.') return 1;
  if (fi->fattrib & (AM_HID | AM_SYS)) return 1;
  return 0;
}

static int lower(int c) { return c >= 'A' && c <= 'Z' ? c + 32 : c; }

static char *name_copy(const char *s) {
  size_t n = strlen(s) + 1;
  char *p = malloc(n);
  if (p) memcpy(p, s, n);
  return p;
}

static void free_names(fs_entry_t *list, int n) {
  for (int i = 0; i < n; i++) {
    free(list[i].name); list[i].name = NULL;
    free(list[i].path); list[i].path = NULL;
  }
}

void fs_free_names(fs_entry_t *list, int n) { free_names(list, n); }
void fs_free_list(fs_entry_t *list, int n) { if (!list) return; free_names(list, n); free(list); }

static int cmp(const fs_entry_t *a, const fs_entry_t *b) {
  if (a->dir != b->dir) return a->dir ? -1 : 1;
  const char *p = a->name, *q = b->name;
  while (*p && *q) {
    int d = lower(*p) - lower(*q);
    if (d) return d;
    p++; q++;
  }
  return lower(*p) - lower(*q);
}

int fs_list(const char *path, fs_entry_t *out, int max, fs_keep_t keep) {
  static DIR d;
  static FILINFO fi;
  char p[FS_PATH_MAX + 3];
  int n = 0;
  if (fs_mount() != 0) return -1;
  full(path, p, sizeof(p));
  if (f_opendir(&d, p) != FR_OK) return -2;
  while (n < max && f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
    if (hidden(&fi)) continue;
    int dir = (fi.fattrib & AM_DIR) != 0;
    if (keep && !keep(fi.fname, dir)) continue;
    char *nm = name_copy(fi.fname);
    if (!nm) { free_names(out, n); f_closedir(&d); return -3; }
    out[n].name = nm;
    out[n].path = NULL;
    out[n].size = (uint32_t) fi.fsize;
    out[n].dir = (uint8_t) dir;
    n++;
  }
  f_closedir(&d);
  // directories first, then the names without the case (the lists stay short)
  for (int i = 1; i < n; i++) {
    fs_entry_t t = out[i];
    int j = i - 1;
    while (j >= 0 && cmp(&out[j], &t) > 0) { out[j + 1] = out[j]; j--; }
    out[j + 1] = t;
  }
  return n;
}

static fs_idle_t s_sort_idle = NULL;
static uint32_t  s_sort_cnt = 0;

static int cmp_q(const void *a, const void *b) {
  if (s_sort_idle && (++s_sort_cnt & 127u) == 0) s_sort_idle();
  return cmp((const fs_entry_t *) a, (const fs_entry_t *) b);
}

// The same as fs_list, but without the caller's fixed array: the list grows as the directory is
// read. The caller frees *out. This is the list of the file panel, so there is no 400-entry limit.
int fs_list_alloc(const char *path, fs_entry_t **out, fs_keep_t keep, fs_idle_t idle) {
  static DIR d;
  static FILINFO fi;
  char p[FS_PATH_MAX + 3];
  fs_entry_t *arr = NULL;
  int n = 0, cap = 0, seen = 0;
  *out = NULL;
  if (fs_mount() != 0) return -1;
  full(path, p, sizeof(p));
  if (f_opendir(&d, p) != FR_OK) return -2;
  while (f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
    if (idle && (++seen & 7) == 0) idle(); // keep audio FIFO fed even across skipped/LFN entries
    if (hidden(&fi)) continue;
    int dir = (fi.fattrib & AM_DIR) != 0;
    if (keep && !keep(fi.fname, dir)) continue;
    if (n == cap) {
      int nc = cap ? cap * 2 : 64;
      fs_entry_t *na = realloc(arr, (size_t) nc * sizeof(fs_entry_t));
      if (!na) { free_names(arr, n); free(arr); f_closedir(&d); return -3; }
      arr = na;
      cap = nc;
    }
    char *nm = name_copy(fi.fname);
    if (!nm) { free_names(arr, n); free(arr); f_closedir(&d); return -3; }
    arr[n].name = nm;
    arr[n].path = NULL;
    arr[n].size = (uint32_t) fi.fsize;
    arr[n].dir = (uint8_t) dir;
    n++;
  }
  f_closedir(&d);
  if (idle) idle();
  if (n > 1) {
    s_sort_idle = idle;
    s_sort_cnt = 0;
    qsort(arr, (size_t) n, sizeof(fs_entry_t), cmp_q);
    s_sort_idle = NULL;
  }
  if (idle) idle();
  *out = arr;
  return n;
}

int fs_open(const char *path, FIL *f) {
  char p[FS_PATH_MAX + 3];
  if (fs_mount() != 0) return -1;
  full(path, p, sizeof(p));
  return f_open(f, p, FA_READ) == FR_OK ? 0 : -2;
}

int fs_dir_exists(const char *path) {
  static DIR d;
  char p[FS_PATH_MAX + 3];
  if (fs_mount() != 0) return 0;
  full(path, p, sizeof(p));
  if (f_opendir(&d, p) != FR_OK) return 0;
  f_closedir(&d);
  return 1;
}

void fs_path_up(char *path) {
  int n = (int) strlen(path);
  while (n > 1 && path[n - 1] != '/') n--;
  if (n > 1) n--;
  path[n] = 0;
  if (!path[0]) { path[0] = '/'; path[1] = 0; }
}

int fs_file_exists(const char *path) {
  static FILINFO fi;
  char p[FS_PATH_MAX + 3];
  if (fs_mount() != 0) return 0;
  full(path, p, sizeof(p));
  return f_stat(p, &fi) == FR_OK && !(fi.fattrib & AM_DIR);
}

/* ---- the safe save of a whole small file to SD2 ----
 * 1. checks: a FAT12/16/32 volume (no exFAT), the target is not a directory and not read-only;
 * 2. diskio's write guard opens for the FAT, root directory and data sectors of this volume only;
 * 3. the data goes to "<name>.tmp" (hidden), which is closed and read back and compared;
 * 4. only then the old file becomes "<name>.bak", the .tmp becomes the file, the .bak is deleted.
 *    A failed step puts the old file back. Whenever the power goes, the old version or the new
 *    one exists (as the file or as its .bak, which the loaders read when the file is missing).
 * FSInfo is never written (FF_FS_NOFSINFO 3), the boot sectors and the MBR can't be. */
static int save_ranges(LBA_t *lo, LBA_t *hi) {
  if (fs.fs_type < FS_FAT12 || fs.fs_type > FS_FAT32) return -1;
  if (fs.fatbase <= fs.volbase || !fs.fsize || !fs.n_fats || !fs.csize || fs.n_fatent < 3) return -1;
  int n = 0;
  lo[n] = fs.fatbase; hi[n] = fs.fatbase + (LBA_t) fs.fsize * fs.n_fats; n++;
  if (fs.fs_type != FS_FAT32) {
    if (fs.dirbase < hi[0] || fs.database <= fs.dirbase) return -1;
    lo[n] = fs.dirbase; hi[n] = fs.database; n++;
  }
  if (fs.database < hi[n - 1]) return -1;
  lo[n] = fs.database; hi[n] = fs.database + (LBA_t) (fs.n_fatent - 2) * fs.csize; n++;
  uint32_t card = sd_sectors();
  if (card && hi[n - 1] > card) return -1;
  return n;
}

static void remount(void) {
  // after a refused write FatFs may hold sectors it could not write: drop them, read anew
  f_mount(NULL, "0:", 0);
  mounted = 0;
  fs_mount();
}

int fs_save_file(const char *path, const void *data, uint32_t len, fs_idle_t idle) {
  static FILINFO fi;
  static FIL f;
  static uint8_t cmp[2048];
  char p[FS_PATH_MAX + 3], tmp[FS_PATH_MAX + 8], bak[FS_PATH_MAX + 8];
  if ((int) strlen(path) + 8 > FS_PATH_MAX) return FS_SAVE_PATH;
  if (disk_guard_fault()) return FS_SAVE_LOCKED;
  if (fs_mount() != 0) return FS_SAVE_MOUNT;
  full(path, p, sizeof(p));
  strcpy(tmp, p); strcat(tmp, ".tmp");
  strcpy(bak, p); strcat(bak, ".bak");

  LBA_t lo[DISK_GUARD_RANGES], hi[DISK_GUARD_RANGES];
  int nr = save_ranges(lo, hi);
  if (nr < 0) return FS_SAVE_FSTYPE;
  int exists = 0;
  FRESULT r = f_stat(p, &fi);
  if (r == FR_OK) {
    if (fi.fattrib & (AM_DIR | AM_RDO)) return FS_SAVE_READONLY;
    exists = 1;
  } else if (r != FR_NO_FILE) {
    return FS_SAVE_NODIR;
  }
  int g = disk_guard_open(lo, hi, nr);
  if (g) return g == -4 ? FS_SAVE_LOCKED : FS_SAVE_CARD;

  int rc = FS_SAVE_OK;
  const uint8_t *d = (const uint8_t *) data;
  if (f_open(&f, tmp, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) { rc = FS_SAVE_WRITE; goto out; }
  for (uint32_t off = 0; off < len; ) {
    UINT n = (len - off > 512u) ? 512u : (UINT) (len - off), bw = 0;
    if (f_write(&f, d + off, n, &bw) != FR_OK || bw != n) { f_close(&f); rc = FS_SAVE_WRITE; goto drop_tmp; }
    off += n;
    if (idle) idle();
  }
  if (f_close(&f) != FR_OK) { rc = FS_SAVE_WRITE; goto drop_tmp; }
  if (idle) idle();
  f_chmod(tmp, AM_HID, AM_HID);

  // read the new file back from the card and compare it with what was meant
  if (f_open(&f, tmp, FA_READ) != FR_OK) { rc = FS_SAVE_VERIFY; goto drop_tmp; }
  if (f_size(&f) != len) { f_close(&f); rc = FS_SAVE_VERIFY; goto drop_tmp; }
  for (uint32_t off = 0; off < len; ) {
    UINT n = (len - off > sizeof(cmp)) ? (UINT) sizeof(cmp) : (UINT) (len - off), br = 0;
    if (f_read(&f, cmp, n, &br) != FR_OK || br != n || memcmp(cmp, d + off, n) != 0) {
      f_close(&f); rc = FS_SAVE_VERIFY; goto drop_tmp;
    }
    off += n;
    if (idle) idle();
  }
  f_close(&f);

  if (exists) {
    f_unlink(bak);                                  // a leftover of an interrupted save
    if (f_rename(p, bak) != FR_OK) { rc = FS_SAVE_REPLACE; goto drop_tmp; }
    if (f_rename(tmp, p) != FR_OK) { f_rename(bak, p); rc = FS_SAVE_REPLACE; goto drop_tmp; }
    f_chmod(p, 0, AM_HID);
    f_unlink(bak);
  } else {
    if (f_rename(tmp, p) != FR_OK) { rc = FS_SAVE_REPLACE; goto drop_tmp; }
    f_chmod(p, 0, AM_HID);
  }
  goto out;
drop_tmp:
  if (!disk_guard_fault()) f_unlink(tmp);
out:
  disk_guard_close();
  if (disk_guard_fault()) {
    remount();
    rc = FS_SAVE_LOCKED;       // the card failed a write: that is the news, whatever step it was
  }
  return rc;
}

/* ---- in-place slots: a small file whose sectors are rewritten where they are ----
 * fs_slots_open() finds the sectors of an existing file of FS_SLOT_N * 512 bytes (made once,
 * through fs_save_file, when missing) and checks that the card returns the same bytes at those
 * sectors as FatFs does through the file. fs_slot_write() then rewrites one such sector straight
 * on the card: the FAT, the directory entry and every other sector stay untouched, and the guard
 * window is that one sector. A power cut can only tear the slot being written. */
int fs_slots_open(const char *path, LBA_t *lba) {
  static FIL f;
  static FILINFO fi;
  static uint8_t a[512], b[512];
  char p[FS_PATH_MAX + 3];
  if ((int) strlen(path) + 8 > FS_PATH_MAX) return FS_SAVE_PATH;
  if (fs_mount() != 0) return FS_SAVE_MOUNT;
  LBA_t lo[DISK_GUARD_RANGES], hi[DISK_GUARD_RANGES];
  int nr = save_ranges(lo, hi);
  if (nr < 0) return FS_SAVE_FSTYPE;
  full(path, p, sizeof(p));
  FRESULT r = f_stat(p, &fi);
  if (r == FR_NO_FILE) {
    static uint8_t zero[FS_SLOT_N * 512];
    int rc = fs_save_file(path, zero, sizeof(zero), NULL);
    if (rc != FS_SAVE_OK) return rc;
    r = f_stat(p, &fi);
  }
  if (r != FR_OK) return FS_SAVE_NODIR;
  if (fi.fattrib & (AM_DIR | AM_RDO)) return FS_SAVE_READONLY;
  if (fi.fsize != FS_SLOT_N * 512u) return FS_SAVE_VERIFY;    /* not ours: never touch it */
  if (f_open(&f, p, FA_READ) != FR_OK) return FS_SAVE_VERIFY;
  int rc = FS_SAVE_OK;
  for (int i = 0; i < FS_SLOT_N && rc == FS_SAVE_OK; i++) {
    UINT br = 0;
    /* one byte through the sector buffer of the FIL: FatFs leaves its sector number in f.sect */
    if (f_lseek(&f, (FSIZE_t) i * 512) != FR_OK || f_read(&f, a, 1, &br) != FR_OK || br != 1) { rc = FS_SAVE_VERIFY; break; }
    lba[i] = f.sect;
    if (lba[i] < lo[nr - 1] || lba[i] >= hi[nr - 1]) { rc = FS_SAVE_VERIFY; break; }  /* data area only */
    for (int j = 0; j < i; j++) if (lba[j] == lba[i]) rc = FS_SAVE_VERIFY;
    if (f_lseek(&f, (FSIZE_t) i * 512) != FR_OK || f_read(&f, a, 512, &br) != FR_OK || br != 512) { rc = FS_SAVE_VERIFY; break; }
    if (disk_read(0, b, lba[i], 1) != RES_OK || memcmp(a, b, 512) != 0) rc = FS_SAVE_VERIFY;
  }
  f_close(&f);
  return rc;
}

int fs_slot_read(LBA_t lba, void *buf) {
  if (!mounted) return FS_SAVE_MOUNT;
  return disk_read(0, (BYTE *) buf, lba, 1) == RES_OK ? FS_SAVE_OK : FS_SAVE_CARD;
}

int fs_slot_write(LBA_t lba, const void *buf) {
  if (disk_guard_fault()) return FS_SAVE_LOCKED;
  if (!mounted) return FS_SAVE_MOUNT;
  LBA_t lo = lba, hi = lba + 1;
  int g = disk_guard_open(&lo, &hi, 1);
  if (g) return g == -4 ? FS_SAVE_LOCKED : FS_SAVE_CARD;
  DRESULT d = disk_write(0, (const BYTE *) buf, lba, 1);
  disk_guard_close();
  if (d != RES_OK || disk_guard_fault()) return FS_SAVE_LOCKED;
  return FS_SAVE_OK;
}

const char *fs_save_error(int rc) {
  switch (rc) {
    case FS_SAVE_OK:       return "saved";
    case FS_SAVE_MOUNT:    return "SD2: no card";
    case FS_SAVE_FSTYPE:   return "SD2: saving needs FAT32/FAT16";
    case FS_SAVE_READONLY: return "file is read-only";
    case FS_SAVE_NODIR:    return "SD2: no such directory";
    case FS_SAVE_CARD:     return "SD2: card refused CRC mode";
    case FS_SAVE_LOCKED:   return "SD2 write error: writes off";
    case FS_SAVE_WRITE:    return "SD2: write failed (full?)";
    case FS_SAVE_VERIFY:   return "SD2: verify failed, not saved";
    case FS_SAVE_REPLACE:  return "SD2: rename failed";
    case FS_SAVE_PATH:     return "path too long";
    default:               return "SD2: save failed";
  }
}
