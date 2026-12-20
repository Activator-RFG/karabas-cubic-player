// User playlists (AYL now): the list lines are paths of tracks; the file looks like a directory
// of the tracks. A new playlist format only needs its own line parser in playlist.c.
#pragma once
#include "fs.h"

#define PLAYLIST_MAX (256u * 1024u)   // the largest playlist file read (and written)

int playlist_supported(const char *name);                 // 1: a playlist file
// Parse a playlist and return its entries (NULL when empty). Every entry has name and path;
// path is the absolute track path, name is its last component.
// Returns the count, -1 mount, -2 open/format, -3 no memory, -4 too large.
int playlist_load(const char *path, fs_entry_t **out);
// The same, keeping the lines of formats the player does not know (for editing: a save must not
// drop them). The file is read as .m3u whatever its name (also "<name>.m3u.bak").
int playlist_load_all(const char *path, fs_entry_t **out);
int playlist_is_m3u(const char *name);                   // 1: .m3u (the editable kind)

const char *playlist_extensions(void);   // "ayl, m3u"
