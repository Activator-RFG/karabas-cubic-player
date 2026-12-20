// The editable playlist ("My Playlist"): an .m3u file on SD2, edited on the device (Ins/Q add in
// the file selector, Del removes, Shift+arrows reorder) and written back with fs_save_file() (the
// guarded, verified, tmp + rename save of fs.c). The default file is /playlist.m3u; L on an .m3u
// in the file selector edits that file instead.
// The entries are a fixed array: the pointer of userpl_entries() never changes, only the count.
#pragma once
#include <stdint.h>
#include "fs.h"

#define USERPL_MAX      500
#define USERPL_PATH_MAX 255
#define USERPL_DEFAULT  "/playlist.m3u"

typedef void (*userpl_idle_t)(void);

// Read an .m3u for editing (a missing file is a new empty list; a missing file with a <file>.bak
// left by an interrupted save reads the .bak). On an error the list that was open stays.
// 0 ok, -1 no card, -2 can't read, -3 no memory, -4 file too large, -5 more than USERPL_MAX
// entries, -6 a path longer than USERPL_PATH_MAX (a save would lose them: not opened), -7 not .m3u.
int userpl_open(const char *m3u_path);
int userpl_loaded(void);
const char *userpl_file(void);         // the .m3u being edited, "" before userpl_open()
const char *userpl_open_error(int rc);

int userpl_count(void);
fs_entry_t *userpl_entries(void);      // name is the last component of path; never free them

// 0 ok, -1 full, -2 bad / too long path, -3 no memory
int userpl_add(const char *path, uint32_t size);
int userpl_remove(int i);              // 0 ok, -1 bad index
int userpl_swap(int i, int j);         // 0 ok, -1 bad index
void userpl_clear(void);

int userpl_dirty(void);                // 1: there are changes not written yet
// Write the list to its .m3u: FS_SAVE_OK or an FS_SAVE_* error (fs_save_error() names it),
// FS_SAVE_PATH when the file would be too large. The list stays dirty on an error.
int userpl_save(userpl_idle_t idle);
