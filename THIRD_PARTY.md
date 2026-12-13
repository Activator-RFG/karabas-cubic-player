# Third-Party Components & Licenses

Cubic Player 1.0 (Karabas Edition) incorporates the following open-source libraries and HDL cores:

- **Open Cubic Player (OCP)** — visual interface design inspiration & analyzer architecture (GPL-2.0+)
- **libxmp** (`third_party/libxmp/`) — extended tracker module player library (MIT)
- **Helix MP3 Decoder** (`src/sw/helix/`) — fixed-point MPEG-1/2/2.5 Layer III decoder (RPSL / RCSL)
- **dr_flac** (`src/sw/flac/dr_flac.h`) — single-header public-domain / MIT-0 lossless FLAC decoder
- **Xiph.Org Tremor (`libvorbisidec`) + libogg** (`src/sw/tremor/`) — integer-only Ogg Vorbis decoder (BSD-3-Clause)
- **FatFs R0.15** (`src/sw/fatfs/`) — FAT/exFAT filesystem module by ChaN (BSD-style)
- **VexRiscv** (`src/rtl/soc/vexriscv/`) — 32-bit RISC-V soft CPU core (MIT)
- **MiSTer SID 8580** (`src/rtl/sound/sid_mister8580/`) — RTL SID 8580 synthesizer core (GPL-3.0)
- **OPL3 FPGA core** (`src/rtl/sound/opl3_fm_gen.v`) — RTL 18-channel 4-op FM OPL3 synthesizer
- **YM2149 RTL** (`src/rtl/sound/ym2149.v`) — PSG sound chip core
