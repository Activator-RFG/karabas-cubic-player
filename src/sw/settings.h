// The saved state of the player, kept by the firmware in /config/musicplayer.ini:
// [player] dir=... file=... volume=...  (kgo2 core settings, SD1).
#pragma once

int settings_load(char *dir, int dir_cap, char *file, int file_cap, int *volume);
int settings_save(const char *dir, const char *file, int volume);
int settings_load_banks(char *sf2_path, int sf2_cap, char *rom_path, int rom_cap, int *midi_sf2, int *hw_mixer);
int settings_save_banks(const char *sf2_path, const char *rom_path, int midi_sf2, int hw_mixer);
int settings_load_pl_file(char *path, int cap);   // the .m3u My Playlist edits ("" if not set)
int settings_save_pl_file(const char *path);
