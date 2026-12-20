# Cubic Player 1.1 (Karabas Edition)

**English** | **[Русский](#русский)**

---

## English

Hardware-accelerated multi-format music player for **Karabas Go**, **Karabas Mini (rev A–F)**, and **Karabas Mini G / G2** (Spartan-6 `xc6slx25`) featuring a classic **Open Cubic Player** inspired interface (800×600, 100×50 text/graphics mode), live 256-point stereo FFT analyzers, full FAT32 Long File Name (LFN) + Cyrillic UTF-8 support, subsong navigation, and **130 supported music formats**.

### Changes in this fork

- **On-device playlist editor** (`L` / `F3`): add (`Ins`/`Q`), remove (`Del`/`X`), reorder (`Shift+↑/↓/Home/End`), clear (`Shift+Del` twice) and save (`S`) `.m3u` playlists of up to 500 tracks right on the device; autosave 5 s after the last edit; the playing track is marked with ♫; paths are relative to the playlist folder, so the lists also open on a PC.
- **Safe SD2 writes:** a playlist is written to a hidden `.tmp`, read back and compared, then swapped in through a `.bak` (the loader falls back to the `.bak`), so after a power cut either the old or the new version is on the card. Every sector write goes through a guard: only the FAT, the root directory and the data area, only inside a save window, with the card's CRC check on and a read-back compare (3 tries); the first failure turns writes off until a reset. FSInfo is never written.
- **`Esc` cancels loading** of MOD/XM/IT/S3M/MP3 and the other formats and stops playback; it also stops the auto-advance to the next track.
- **Autoplay** (`F2`): at core start the last playlist resumes from the track where it stopped (found by its path if the list was edited), with the visualization mode it had. Hold `Esc` while the core starts to skip it. The state lives in `/CUBICPL.POS` on SD2: two 512-byte slots rewritten in place by turns, each with a sequence number and CRC-32, so the FAT and the directory are never written after the file is made.
- **Color themes** (`F2`): Classic DOS, Midnight, Solarized, Amber CRT, Green CRT, Paper White and the light Light Modern; switched at once and restored at the next start.
- **Build fix:** `tremor/libogg/include/ogg/config_types.h` was missing from the repository (ignored by libogg's `.gitignore`), so a fresh clone did not build.
- All storage changes were tested on a host with the real FatFs on a RAM card (FAT32/FAT16), including a power cut after every sector write and a torn write at every byte of a slot; not yet tested on every board.

### Key Features

- **FPGA Hardware Acceleration (75 MHz VexRiscv RV32IM + 32 MB SDRAM + 3 MB SRAM):**
  - **32-voice hardware TDM mixer (`HW_MIXER`) + Optimized Software Mixer (`SW CPU`):** live A/B switching via `M` hotkey, `F2` Setup, or `Menu+Esc` OSD (`[HW]` / `[SW]` indicator in header).
    - **HW FPGA Mixer v2:** 15-bit DSP48A1 gain precision, 8-entry LUTRAM demand miss FIFO, loop-wrap & partial-line prefetch, zero-click `hold_seen` clearing on voice retrigger/seek, atomic voice commits, and hardware tick-batch burst rendering (`MIX_BATCH`) into the 8192-sample DAC FIFO for 100% jitter-free rhythm at ~1–3% CPU.
    - **SW CPU Mixer:** 48 kHz 15-bit linear interpolation (all 32 channels), full 16-bit RV32IM `mulh` gain precision, register sample caching for SDRAM reads, and zero per-sample SRAM stalls.
  - **Hardware 18-channel 4-operator OPL3 FM synthesizer (`HW-OPL3`)** in FPGA (`src/rtl/sound/opl3_fm_gen.v`) — crisp, cycle-accurate AdLib, Furnace, and VGM/VGZ OPL2/OPL3 playback.
  - **Dual hardware AY-3-8910 / YM2149 (Turbo Sound)** and **hardware SID 8580** in FPGA.
  - **Dual MIDI Engine:** live hot-switching between the onboard **SAM2695** General MIDI chip and the **32-voice SoundFont 2 (`.sf2`)** synthesizer on the FPGA HW Mixer (banks up to 24 MB cached in upper SDRAM so normal tracks don't evict them).
  - **Dedicated Retro CPU & Chip Synthesizers on RV32IM:** Z80 (`.ay`, `.kss`), 6502/65C02/SM83/SPC700 (`.nsf`, `.nsfe`, `.sap`, `.hes`, `.gbs`, `.spc`), Motorola 68000 (`.sndh`, `.sc68`, `.mdx`), Paula 4/7-ch Amiga synths (`.ahx`, `.hvl`, `.fc`, `.bp`, `.tfmx`/`.mdat`), 3×AY NextDAW (`.daw`), 2×YM2203 TurboSound FM (`.tfc`/`.tfd`/`.tfe`), SAA1099 (`.cop`), and Furnace/DefleMask (`.fur`, `.dmf`).
- **Classic Cubic Player UI (9 Visualization Modes + Subsongs):**
  - `[F]` File Selector (SD2, FAT32/LFN + Cyrillic UTF-8) with live stereo FFT analyzer
  - `[C]` Channels View (16/32 channels, bidirectional LED volume meters)
  - `[T]` Track / Pattern View (centered scrolling pattern, channel page switching)
  - `[I]` Instruments / Samples / SF2 Presets list
  - `[N]` Note Dots (dots / stereo cones / bars)
  - `[G]` Graphic Spectrum Analyzer (Waterfall / 128-bin Stereo FFT)
  - `[O]` Oscilloscopes (per-channel / master stereo)
  - `[P]` Phase Graph (Dual Phase / Stereo Lissajous)
  - `[W]` 3D Wurfel Wireframe Mode
  - `[A]` Cycle 4 analyzer color palettes
  - `[M]` Toggle Tracker Mixer (`HW FPGA` / `SW CPU`) with instant live reload for A/B comparison
  - `[` / `]` (or `,` / `.`) Switch subsongs in multi-track formats (`[Sub X/Y]` indicator in status bar)
  - `[F1]` / `[H]` Built-in Help overlay (all controls & supported formats)
  - `[F2]` Sound Banks, MIDI Synth & Tracker Mixer Setup (`.sf2`, `yrw801.rom`, mixer mode saved to `/config/cubicplayer.ini`)
  - `[L]` / `[F3]` **Playlist editor** — build and edit `.m3u` playlists right on the device: `L` on an `.m3u` edits that file, elsewhere it opens the last one (default `/playlist.m3u`). `Ins`/`Q` adds the selected track (or every track of a directory / `.m3u` / `.ayl`), `Del`/`X` removes, `Shift+↑/↓` (`Shift+Home/End`) reorders, `S` saves now, `Shift+Del` twice clears. Up to 500 tracks; saved to SD2 automatically 5 s after the last edit and when leaving the editor; playback continues through the playlist after leaving its view (♫ marks the playing entry). Paths are written relative to the playlist folder, so the lists also work on a PC
  - **Autoplay** (`F2` → *Autoplay at start*) — when the core starts, the last playlist resumes from the track where it stopped, with the visualization mode that was on. Hold `Esc` while the core starts to skip it; `Esc` during loading cancels. The position is kept on SD2 in `/CUBICPL.POS`: two 512-byte slots rewritten in place by turns (the FAT and the directory are never written after the file is made, so a power cut can tear only the slot being written while the other keeps the previous position). Stored 5 s into each track and 3 s after the last visualization key, only while Autoplay is on
  - **Color themes** (`F2` → *Color Theme*, `←`/`→`): Classic DOS, Midnight, Solarized, Amber CRT, Green CRT, Paper White, Light Modern (a light theme in the spirit of VS Code). The theme recolors the whole interface at once and is restored at the next start (kept in `/CUBICPL.POS` on SD2, see above); the analyzer palettes stay on `A`
  - **Safe SD2 writes** (the only thing the player ever writes to SD2 is an `.m3u`): FAT12/16/32 only (exFAT stays read-only); the file is written to a hidden `.tmp`, read back and compared, then swapped in by rename (the old version is kept as `.bak` until then and is read if a save was interrupted); writes are allowed only into the FAT / directory / data sectors of the volume (never the MBR, boot sector or FSInfo), each block goes with the card's CRC check on at ≤6.25 MHz, is status-checked and read back; the first failed write turns SD2 writes off until reset; read-only `.m3u` files are never overwritten

### Supported Formats (130 extensions + playlists & sound banks)

| Category | Formats | Engine |
|---|---|---|
| **Tracker Modules (46)** | `MOD`, `XM`, `S3M`, `STM`, `IT`, `669`, `MTM`, `ULT`, `FAR`, `OKT`, `PTM`, `MDL`, `MED`, `MMD0`–`MMD3`, `AMF`, `GDM`, `IMF`, `PSM`, `J2B`, `DBM`, `DIGI`, `RTM`, `STX`, `LIQ`, `MGT`, `SFX`, `UMX`, `DTM`, `EMOD`, `FNK`, `WOW`, `NST`, `M15`, `FLT`, `SYM`, `XMF`, `IMS`, `ABK`, `ICE`, `HMN` | Native engines + `libxmp` on 32-voice FPGA `HW_MIXER` / `SW CPU` |
| **AY / YM / TurboSound / NextDAW (23)** | `PT3`, `PT2`, `PT1`, `VT2`, `TXT`, `STC`, `ST1`, `ST3`, `ASC`, `PSC`, `SQT`, `STP`, `FTC`, `GTR`, `VTX`, `PSG`, `YM` (incl. LHA YM5/YM6), `FYM`, `AYC`, `AY` (Z80 + Beeper/AY), `TS`, `MTC`, `DAW` (ZX Spectrum Next 9-ch 3×AY) | Dual hardware **YM2149** in FPGA + Z80/Beeper & 3×AY NextDAW synth |
| **ZX Digital DAC (7)** | `CHI`, `DMM`, `DST`, `PDT`, `SQD`, `STR`, `ET1` | 3/4-channel ZX Spectrum sample tracker engine |
| **TurboSound FM (5)** | `TFC`, `TFD`, `TFM`, `TF0`, `TFE` | Dual YM2203 (OPN FM + SSG) synthesizer |
| **SAA1099 (1)** | `COP` (E-Tracker), plus SAA1099 in `VGM`/`VGZ` | High-accuracy stereo SAA1099 synthesizer |
| **Furnace / DefleMask (2)** | `FUR`, `DMF` | Multi-chip tracker (AY/TS, HW OPL/OPL3, OPN/YM2612, SAA1099, SN76489, GB, NES, SCC, PCE) |
| **VGM / S98 Logs (3)** | `VGM`, `VGZ`, `S98` | HW OPL2/OPL3, OPL4 (`yrw801.rom`), YM2612, OPN/OPNA/OPM, AY, SAA1099, SN76489, SCC, GB, NES, HuC6280, OPLL |
| **Amiga Synth (10)** | `AHX`, `HVL` (HivelyTracker), `FC`, `FC13`, `FC14`, `SMOD` (Future Composer), `BP`, `BP3` (SoundMon V2/V3), `TFMX`, `MDAT` (4/7-ch TFMX) | Dedicated Amiga Paula 4/7-ch synth engines |
| **Console & 68k (11)** | `NSF`, `NSFE` (NES), `SPC` (SNES S-DSP), `GBS` (Game Boy), `SAP` (Atari POKEY), `HES` (PC Engine), `KSS` (MSX/SMS), `GYM` (Genesis), `MDX` (Sharp X68000 YM2151+ADPCM), `SNDH`, `SC68` (Atari ST 68k + YM2149 SID/DigiDrums) | Native 6502 / 65C02 / SM83 / SPC700 / Z80 / 68000 CPU cores + chip synths |
| **AdLib / OPL2 / OPL3 (12)** | `DRO`, `RAW`, `WLF`, `CMF`, `HSC`, `RAD`, `AMD`, `SA2`, `SAT`, `LDS`, `D00`, `A2M` (AdLib Tracker II) | Hardware 18-ch 4-op **OPL3** in FPGA |
| **General MIDI & Game MIDI (5)** | `MID`, `MIDI`, `RMI`, `MUS` (Doom/DMX), `XMI` (Miles AIL) | Onboard **SAM2695** hardware OR 32-voice **SF2 SoundFont** on FPGA `HW_MIXER` |
| **Digital Audio (4)** | `MP3` (ID3v2.2/2.3/2.4 + ID3v1 UTF-8/UTF-16/CP1251), `FLAC` (8/16/24-bit lossless), `OGG` (Ogg Vorbis), `WAV` (PCM 8/16-bit) | Optimized fixed-point decoders (Helix 32-bit `mulh`, `dr_flac`, Tremor) + 4-pt cubic Hermite resampler → 48 kHz DAC FIFO |
| **Commodore 64 (1)** | `SID` (PSID / RSID) | 6502 CPU core + hardware **SID 8580** in FPGA |
| **Playlists & Banks** | `M3U`, `AYL`, `SF2` (SoundFont 2), `ROM` (Yamaha `yrw801.rom` for OPL4) | Load via `Enter` in file browser or `F2` Setup |

### Controls

| Key | Action |
|---|---|
| `↑` / `↓`, `←` / `→` (`PgUp`/`PgDn`), `Home`/`End` | Navigate file list |
| `Enter` | Open directory/playlist, Play, Next track, or Load `.sf2` / `.rom` |
| `Backspace` | Parent directory |
| `Space` | Pause / Resume |
| `Esc` | Stop playback / Close Help or Setup overlay |
| `-` / `=` (`+`) | Volume Down / Up (0..64) |
| `[` / `]` or `,` / `.` | Previous / Next subsong (for multi-track formats) |
| `F`, `C`, `T`, `I`, `N`, `G`, `O`, `P`, `W` | Visualization modes (press again to toggle sub-mode) |
| `A` | Cycle analyzer color palette |
| `M` | Toggle Tracker Mixer (`HW FPGA` / `SW CPU`) with live A/B reload |
| `F1` / `H` | Toggle Help screen |
| `F2` | Sound Banks, MIDI Synth & Tracker Mixer Setup |
| `L` / `F3` | Open / close the playlist editor (on an `.m3u`: edit that file) |
| `Ins` / `Q` | Add the selected track / directory / `.m3u` to the edited playlist |
| `Del` / `X` | Remove the selected entry (in the editor) |
| `Shift+↑` / `Shift+↓`, `Shift+Home` / `Shift+End` | Move the entry up / down, to the top / end (in the editor) |
| `S` | Save the `.m3u` now (in the editor) |
| `Shift+Del` (twice) | Clear the playlist |
| `Menu + Esc` | Karabas OSD (Volume, MIDI Synth, Mixer) |
| `F12` | Soft reset player |

### Installation on Karabas (Go / Mini / Mini G)

1. Download **`cubicplayer.kg`** from [Releases](../../releases).
2. Copy `cubicplayer.kg` to the system **SD1** card into the Karabas cores folder.
3. Put your music files (and optional `.sf2` banks / `yrw801.rom`) onto the **SD2** card.
4. Select **Cubic Player** in the Karabas boot menu.

### Building from Source

#### RISC-V Firmware + `cubicplayer.kg` Packaging (no Xilinx ISE required)

Prebuilt FPGA bitstreams for **all three boards** ([`src/prebuilt/karabas_go.bin`](src/prebuilt/karabas_go.bin), [`karabas_mini.bin`](src/prebuilt/karabas_mini.bin), [`karabas_minig.bin`](src/prebuilt/karabas_minig.bin) — all with hardware OPL3 and 32-voice `HW_MIXER`) are included, so you can rebuild the firmware and universal `.kg` core in ~1 minute:

1. Install Python 3 and **xPack `riscv-none-elf-gcc`** (RV32IM) — add it to `PATH` or set `RISCV_TOOLCHAIN`.
2. Run:
   ```bash
   python build_win.py
   ```
3. The resulting core is written to `cubicplayer.kg`.

#### Rebuilding the FPGA Bitstreams (optional)

Verilog RTL sources live in `src/rtl/` (`src/karabas_go.*`, `src/karabas_mini.*`, `src/karabas_minig.*`, `src/Makefile`). Synthesis and P&R for `xc6slx25` require Xilinx ISE 14.7.

---

## Русский

**[English](#english)** | **Русский**

Аппаратно-ускоренный мультиформатный музыкальный плеер для **Karabas Go**, **Karabas Mini (rev A–F)** и **Karabas Mini G / G2** (Spartan-6 `xc6slx25`) с классическим интерфейсом в стиле **Open Cubic Player** (800×600, 100×50 символов), живыми 256-точечными стерео FFT-анализаторами, поддержкой длинных имён файлов (LFN + кириллица UTF-8), переключением субтреков и **130 музыкальных форматов**.

### Изменения в этом форке

- **Редактор плейлистов на устройстве** (`L` / `F3`): добавление (`Ins`/`Q`), удаление (`Del`/`X`), перестановка (`Shift+↑/↓/Home/End`), очистка (`Shift+Del` дважды) и сохранение (`S`) плейлистов `.m3u` до 500 треков прямо на устройстве; автосохранение через 5 с после последней правки; играющий трек отмечен ♫; пути относительно папки плейлиста, поэтому списки открываются и на ПК.
- **Безопасная запись на SD2:** плейлист пишется в скрытый `.tmp`, читается обратно и сверяется, затем подменяет старый через `.bak` (загрузчик читает `.bak`, если файла нет), так что после отключения питания на карте старая или новая версия. Каждая запись сектора проходит защиту: только FAT, корневой каталог и область данных, только внутри окна сохранения, с проверкой CRC картой и сверкой чтением (3 попытки); первая же ошибка отключает запись до перезагрузки. FSInfo не пишется никогда.
- **`Esc` прерывает загрузку** MOD/XM/IT/S3M/MP3 и остальных форматов и отменяет воспроизведение; также останавливает автопереход к следующему треку.
- **Автостарт** (`F2`): при запуске ядра последний плейлист продолжает играть с трека, на котором остановились (трек ищется по пути, если список правили), с тем же режимом визуализации. Удержание `Esc` при запуске пропускает автостарт. Состояние хранится в `/CUBICPL.POS` на SD2: два слота по 512 байт перезаписываются на месте по очереди, у каждого номер и CRC-32, поэтому FAT и каталог после создания файла не пишутся.
- **Цветовые темы** (`F2`): Classic DOS, Midnight, Solarized, Amber CRT, Green CRT, Paper White и светлая Light Modern; переключаются мгновенно и восстанавливаются при следующем запуске.
- **Исправление сборки:** в репозитории не было `tremor/libogg/include/ogg/config_types.h` (его исключал `.gitignore` libogg), поэтому чистый клон не собирался.
- Все изменения хранения проверены на ПК с настоящим FatFs на карте в памяти (FAT32/FAT16), включая обрыв питания после каждой записи сектора и обрыв записи слота на каждом байте; на всех платах ещё не проверялось.

### Основные возможности

- **Аппаратное ускорение на FPGA (75 МГц VexRiscv RV32IM + 32 МБ SDRAM + 3 МБ SRAM):**
  - **32-голосый аппаратный TDM-микшер (`HW_MIXER`) + оптимизированный программный микшер (`SW CPU`):** мгновенное переключение на лету клавишей `M`, в меню `F2` или в OSD `Menu+Esc` (индикатор `[HW]` / `[SW]` в шапке).
    - **Аппаратный микшер v2 (FPGA):** 15-битная точность громкости в DSP48A1, 8-слотовая LUTRAM-очередь кэш-промахов, предвыборка на границе петли (`loop_s`) и неполных строк, сброс `hold_seen` при перезапуске/перемотке ноты без щелчков, атомарный коммит голосов и аппаратный пакетный рендер тиков (`MIX_BATCH`) в 8192-сэмпловый DAC FIFO — идеально ровный ритм без джиттера при ~1–3% CPU.
    - **Программный микшер (CPU):** 48 кГц с 15-битной линейной интерполяцией (на всех 32 каналах), полная 16-битная точность громкости через RV32IM `mulh`, регистровый кэш SDRAM-сэмплов и нулевые лишние записи в SRAM.
  - **Аппаратный 18-канальный 4-операторный FM-синтезатор OPL3 (`HW-OPL3`)** в FPGA (`src/rtl/sound/opl3_fm_gen.v`) — чистое воспроизведение AdLib, Furnace и VGM/VGZ OPL2/OPL3.
  - **Двойной аппаратный AY-3-8910 / YM2149 (Turbo Sound)** и **аппаратный SID 8580** в FPGA.
  - **Двойной MIDI-движок:** переключение на лету между встроенным чипом **SAM2695** и **32-голосым SoundFont 2 (`.sf2`)** синтезатором на аппаратном FPGA-микшере (кэширование банка до 24 МБ в верхней области SDRAM — обычные треки его не затирают).
  - **Нативные эмуляторы ретро-CPU и чипов на RV32IM:** Z80 (`.ay`, `.kss`), 6502/65C02/SM83/SPC700 (`.nsf`, `.nsfe`, `.sap`, `.hes`, `.gbs`, `.spc`), Motorola 68000 (`.sndh`, `.sc68`, `.mdx`), синтезаторы Amiga Paula 4/7 кан. (`.ahx`, `.hvl`, `.fc`, `.bp`, `.tfmx`/`.mdat`), 3×AY NextDAW (`.daw`), 2×YM2203 TurboSound FM (`.tfc`/`.tfd`/`.tfe`), SAA1099 (`.cop`) и Furnace/DefleMask (`.fur`, `.dmf`).
- **Классический интерфейс Cubic Player (9 режимов визуализации + субтреки):**
  - `[F]` Файловый менеджер (SD2, FAT32/LFN + кириллица UTF-8) со встроенным живым стерео-спектроанализатором
  - `[C]` Каналы (16/32 канала, двунаправленные LED-индикаторы)
  - `[T]` Трекерный вид (центрированный паттерн, переключение страниц каналов)
  - `[I]` Список инструментов / сэмплов / пресетов SF2
  - `[N]` Note Dots (точки / конусы / полосы)
  - `[G]` Графический спектроанализатор (Waterfall / Stereo 128-bin FFT)
  - `[O]` Осциллографы (поканальные / мастер стерео)
  - `[P]` Фазовый график (Dual Phase / Lissajous)
  - `[W]` 3D Wurfel Mode
  - `[A]` Переключение 4 цветовых палитр анализаторов
  - `[M]` Переключение трекерного микшера (`HW FPGA` / `SW CPU`) с мгновенным перезапуском трека для A/B-сравнения
  - `[` / `]` (или `,` / `.`) Переключение субтреков в мультитрековых форматах (индикатор `[Sub X/Y]` в нижней строке статуса)
  - `[F1]` / `[H]` Встроенное окно справки (клавиши управления и список всех форматов)
  - `[F2]` Настройка звуковых банков, MIDI-синтезатора и микшера (`.sf2`, `yrw801.rom`, режим микшера в `/config/cubicplayer.ini`)
  - `[L]` / `[F3]` **Редактор плейлистов** — создание и правка `.m3u` прямо на устройстве: `L` на файле `.m3u` открывает его, в остальных случаях — последний редактировавшийся (по умолчанию `/playlist.m3u`). `Ins`/`Q` добавляет выбранный трек (или все треки папки / `.m3u` / `.ayl`), `Del`/`X` удаляет, `Shift+↑/↓` (`Shift+Home/End`) меняет порядок, `S` — сохранить сейчас, `Shift+Del` дважды — очистка. До 500 треков; сохраняется на SD2 через 5 с после последней правки и при выходе из редактора; воспроизведение идёт по плейлисту и после выхода из него (♫ отмечает играющий трек). Пути пишутся относительно папки плейлиста — файл работает и на ПК
  - **Автостарт** (`F2` → *Autoplay at start*) — при запуске ядра последний плейлист продолжает играть с трека, на котором остановились, с тем же режимом визуализации. Удерживайте `Esc` при запуске ядра, чтобы пропустить автостарт; `Esc` во время загрузки отменяет её. Позиция хранится на SD2 в `/CUBICPL.POS`: два слота по 512 байт перезаписываются на месте по очереди (FAT и каталог после создания файла не пишутся, поэтому отключение питания может испортить только записываемый слот, а другой сохраняет предыдущую позицию). Запись — через 5 с после начала каждого трека и через 3 с после последнего переключения визуализации, только при включённом автостарте
  - **Цветовые темы** (`F2` → *Color Theme*, `←`/`→`): Classic DOS, Midnight, Solarized, Amber CRT, Green CRT, Paper White, Light Modern (светлая, в духе VS Code). Тема перекрашивает весь интерфейс сразу и восстанавливается при следующем запуске (хранится в `/CUBICPL.POS` на SD2, см. выше); палитры анализатора по-прежнему на `A`
  - **Безопасная запись на SD2** (плеер пишет на SD2 только `.m3u`): только FAT12/16/32 (exFAT — только чтение); файл пишется во скрытый `.tmp`, перечитывается и сравнивается, затем подменяет старый переименованием (старая версия до этого хранится как `.bak` и читается, если сохранение прервалось); запись разрешена только в сектора FAT / каталогов / данных тома (MBR, загрузочный сектор и FSInfo недоступны), каждый блок пишется с включённой проверкой CRC в карте на ≤6.25 МГц, проверяется статус и читается обратно; первая же ошибка записи отключает запись на SD2 до сброса; `.m3u` с атрибутом «только чтение» не перезаписываются

### Поддерживаемые форматы (130 расширений + плейлисты и банки)

| Категория | Форматы | Движок |
|---|---|---|
| **Трекерные модули (46)** | `MOD`, `XM`, `S3M`, `STM`, `IT`, `669`, `MTM`, `ULT`, `FAR`, `OKT`, `PTM`, `MDL`, `MED`, `MMD0`–`MMD3`, `AMF`, `GDM`, `IMF`, `PSM`, `J2B`, `DBM`, `DIGI`, `RTM`, `STX`, `LIQ`, `MGT`, `SFX`, `UMX`, `DTM`, `EMOD`, `FNK`, `WOW`, `NST`, `M15`, `FLT`, `SYM`, `XMF`, `IMS`, `ABK`, `ICE`, `HMN` | Нативные движки + `libxmp` на 32-голосом FPGA `HW_MIXER` / `SW CPU` |
| **AY / YM / TurboSound / NextDAW (23)** | `PT3`, `PT2`, `PT1`, `VT2`, `TXT`, `STC`, `ST1`, `ST3`, `ASC`, `PSC`, `SQT`, `STP`, `FTC`, `GTR`, `VTX`, `PSG`, `YM` (вкл. LHA YM5/YM6), `FYM`, `AYC`, `AY` (Z80 + Beeper/AY), `TS`, `MTC`, `DAW` (ZX Spectrum Next 9-кан. 3×AY) | Двойной аппаратный **YM2149** в FPGA + Z80/Beeper и 3×AY NextDAW синтезатор |
| **ZX Digital DAC (7)** | `CHI`, `DMM`, `DST`, `PDT`, `SQD`, `STR`, `ET1` | 3/4-канальные сэмпловые трекеры ZX Spectrum |
| **TurboSound FM (5)** | `TFC`, `TFD`, `TFM`, `TF0`, `TFE` | Двойной синтезатор YM2203 (OPN FM + SSG) |
| **SAA1099 (1)** | `COP` (E-Tracker), а также SAA1099 в `VGM`/`VGZ` | Точный стерео-синтезатор SAA1099 |
| **Furnace / DefleMask (2)** | `FUR`, `DMF` | Мультичиповые трекеры (AY/TS, HW OPL/OPL3, OPN/YM2612, SAA1099, SN76489, GB, NES, SCC, PCE) |
| **VGM / S98 логи (3)** | `VGM`, `VGZ`, `S98` | Аппаратный OPL2/OPL3, OPL4 (`yrw801.rom`), YM2612, OPN/OPNA/OPM, AY, SAA1099, SN76489, SCC, GB, NES, HuC6280, OPLL |
| **Amiga Synth (10)** | `AHX`, `HVL` (HivelyTracker), `FC`, `FC13`, `FC14`, `SMOD` (Future Composer), `BP`, `BP3` (SoundMon V2/V3), `TFMX`, `MDAT` (4/7-кан. TFMX) | Нативные синтезаторы Amiga Paula 4/7 каналов |
| **Консоли и 68k (11)** | `NSF`, `NSFE` (NES), `SPC` (SNES S-DSP), `GBS` (Game Boy), `SAP` (Atari POKEY), `HES` (PC Engine), `KSS` (MSX/SMS), `GYM` (Genesis), `MDX` (Sharp X68000 YM2151+ADPCM), `SNDH`, `SC68` (Atari ST 68k + YM2149 SID/DigiDrums) | Ядра 6502 / 65C02 / SM83 / SPC700 / Z80 / 68000 + синтез звуковых чипов |
| **AdLib / OPL2 / OPL3 (12)** | `DRO`, `RAW`, `WLF`, `CMF`, `HSC`, `RAD`, `AMD`, `SA2`, `SAT`, `LDS`, `D00`, `A2M` (AdLib Tracker II) | Аппаратный 18-канальный 4-op **OPL3** в FPGA |
| **General MIDI и игровой MIDI (5)** | `MID`, `MIDI`, `RMI`, `MUS` (Doom/DMX), `XMI` (Miles AIL) | Аппаратный **SAM2695** или 32-голосый **SF2 SoundFont** на FPGA `HW_MIXER` |
| **Цифровое аудио (4)** | `MP3` (ID3v2.2/2.3/2.4 + ID3v1 UTF-8/UTF-16/CP1251), `FLAC` (8/16/24-bit lossless), `OGG` (Ogg Vorbis), `WAV` (PCM 8/16-bit) | Оптимизированные fixed-point декодеры (Helix 32-bit `mulh`, `dr_flac`, Tremor) + 4-точечный кубический ресемплер Эрмита → 48 кГц DAC FIFO |
| **Commodore 64 (1)** | `SID` (PSID / RSID) | Эмулятор 6502 + аппаратный **SID 8580** в FPGA |
| **Плейлисты и банки** | `M3U`, `AYL`, `SF2` (SoundFont 2), `ROM` (Yamaha `yrw801.rom` для OPL4) | Загрузка по `Enter` в браузере или через меню `F2` |

### Управление

| Клавиша | Действие |
|---|---|
| `↑` / `↓`, `←` / `→` (`PgUp`/`PgDn`), `Home`/`End` | Навигация по списку файлов |
| `Enter` | Открыть папку/плейлист, воспроизвести файл, следующий трек, загрузить `.sf2` / `.rom` |
| `Backspace` | Выйти в родительскую папку |
| `Space` | Пауза / продолжить |
| `Esc` | Остановить воспроизведение / закрыть окно |
| `-` / `=` (`+`) | Уменьшить / увеличить громкость (0..64) |
| `[` / `]` или `,` / `.` | Предыдущий / следующий субтрек (для мультитрековых форматов) |
| `F`, `C`, `T`, `I`, `N`, `G`, `O`, `P`, `W` | Режимы отображения и анализаторы (повторное нажатие переключает подрежим) |
| `A` | Сменить цветовую палитру анализаторов |
| `M` | Переключить трекерный микшер (`HW FPGA` / `SW CPU`) с мгновенным A/B-перезапуском |
| `F1` / `H` | Открыть / закрыть окно справки (Help) |
| `F2` | Настройка банков `.sf2` / `yrw801.rom`, MIDI-синтезатора и микшера |
| `L` / `F3` | Открыть / закрыть редактор плейлиста (на `.m3u` — править этот файл) |
| `Ins` / `Q` | Добавить выбранный трек / папку / `.m3u` в редактируемый плейлист |
| `Del` / `X` | Удалить выбранную запись (в редакторе) |
| `Shift+↑` / `Shift+↓`, `Shift+Home` / `Shift+End` | Переместить запись вверх / вниз, в начало / конец (в редакторе) |
| `S` | Сохранить `.m3u` сейчас (в редакторе) |
| `Shift+Del` (дважды) | Очистить плейлист |
| `Menu + Esc` | Системное OSD-меню Karabas (Громкость, MIDI Synth, Mixer) |
| `F12` | Мягкий сброс плеера |

### Установка на Karabas (Go / Mini / Mini G)

1. Скачайте готовый файл **`cubicplayer.kg`** из раздела [Releases](../../releases).
2. Скопируйте `cubicplayer.kg` на системную карту **SD1** в папку с ядрами Karabas.
3. Поместите музыкальные файлы (а при желании и банки `.sf2` / `yrw801.rom`) на карту **SD2**.
4. Выберите **Cubic Player** в меню загрузки Karabas.

### Сборка из исходников

#### Прошивка RISC-V + упаковка `cubicplayer.kg` (без Xilinx ISE)

В репозиторий включены готовые FPGA-битстримы для **всех трёх плат** ([`src/prebuilt/karabas_go.bin`](src/prebuilt/karabas_go.bin), [`karabas_mini.bin`](src/prebuilt/karabas_mini.bin), [`karabas_minig.bin`](src/prebuilt/karabas_minig.bin) — все с аппаратным OPL3 и 32-голосым `HW_MIXER`), поэтому прошивку плеера и универсальный `.kg` можно пересобрать за ~1 минуту:

1. Установите Python 3 и тулчейн **xPack `riscv-none-elf-gcc`** (RV32IM) — добавьте его в `PATH` или укажите путь в переменной окружения `RISCV_TOOLCHAIN`.
2. Запустите:
   ```bash
   python build_win.py
   ```
3. Готовое ядро появится в корне репозитория: `cubicplayer.kg`.

#### Пересборка FPGA-битстримов (опционально)

Исходники Verilog находятся в `src/rtl/` (`src/karabas_go.*`, `src/karabas_mini.*`, `src/karabas_minig.*`, `src/Makefile`). Для синтеза и трассировки под `xc6slx25` требуется Xilinx ISE 14.7.

---

## License / Лицензии

See [`LICENSE`](LICENSE) and [`THIRD_PARTY.md`](THIRD_PARTY.md).
