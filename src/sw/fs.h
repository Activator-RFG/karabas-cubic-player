// The files of SD2 (the FPGA card) through FatFs: the player lists a directory and reads a file;
// the only write is fs_save_file() (the playlists), behind the guard of diskio.c. The card is the one the core owns: see rtl/spi/spi_master.v and sw/sd.c.
#pragma once
#include <stdint.h>
#include "ff.h"

#define FS_NAME_MAX 256
#define FS_PATH_MAX 1024

typedef struct {
  char *name;               // UTF-8, owned by the list (see fs_free_*)
  char *path;               // full path for a playlist entry, NULL for a directory listing
  uint32_t size;
  uint8_t dir;
} fs_entry_t;

int fs_mount(void);                                       // 0 ok
int fs_last_fr(void);                                     // last FatFs FRESULT
// the entries, <0 on an error; keep (may be NULL) gets every non-hidden entry: 1 to list it
typedef int (*fs_keep_t)(const char *name, int dir);
int fs_list(const char *path, fs_entry_t *out, int max, fs_keep_t keep);
// the whole directory, dynamically grown (NULL when empty). -1 mount, -2 open, -3 no memory.
typedef void (*fs_idle_t)(void);
int fs_list_alloc(const char *path, fs_entry_t **out, fs_keep_t keep, fs_idle_t idle);
void fs_free_names(fs_entry_t *list, int n);              // the names of a fs_list() array
void fs_free_list(fs_entry_t *list, int n);               // fs_list_alloc(): names and the array
int fs_open(const char *path, FIL *f);                     // FA_READ
int fs_dir_exists(const char *path);                       // 1: the directory opens
void fs_path_up(char *path);                               // "/a/b" -> "/a"
int fs_file_exists(const char *path);                       // 1: a file (not a directory)

// Save a whole small file safely: written to "<path>.tmp", read back and compared, then put in
// place of the old file (kept as "<path>.bak" until the new one is in). FAT12/16/32 only.
enum { FS_SAVE_OK = 0, FS_SAVE_MOUNT = -1, FS_SAVE_FSTYPE = -2, FS_SAVE_READONLY = -3,
       FS_SAVE_NODIR = -4, FS_SAVE_CARD = -5, FS_SAVE_LOCKED = -6, FS_SAVE_WRITE = -7,
       FS_SAVE_VERIFY = -8, FS_SAVE_REPLACE = -9, FS_SAVE_PATH = -10 };
int fs_save_file(const char *path, const void *data, uint32_t len, fs_idle_t idle);
const char *fs_save_error(int rc);

// In-place slots (the resume position): a file of FS_SLOT_N sectors, created once when missing,
// then rewritten one sector at a time without touching the FAT or the directory.
#define FS_SLOT_N 2
int fs_slots_open(const char *path, LBA_t *lba);    // lba[FS_SLOT_N]; FS_SAVE_*
int fs_slot_read(LBA_t lba, void *buf);             // 512 bytes
int fs_slot_write(LBA_t lba, const void *buf);      // 512 bytes, written and read back
