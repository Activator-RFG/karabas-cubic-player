# The program of the player core (rtl/soc/menu_soc.v): player.bin is the ROM of musicplayer.kg.
XPACK  ?= $(HOME)/opt/xpack-riscv-none-elf-gcc-15.2.0-1/bin
CROSS  := $(XPACK)/riscv-none-elf-
# Build id shown on screen: <A|N><core.json build>-<git rev>
#   A = custom ALU instructions compiled in, N = C fallback (no ALU).
# Override with e.g. `make ALU=1`. Never let two different binaries show the
# same id: the whole point is to tell flashed builds apart.
BUILD_BASE := $(shell sed -n 's/.*"build"[^"]*"\([^"]*\)".*/\1/p' ../core.json)
GITREV     := $(shell git -C .. rev-parse --short=6 HEAD 2>/dev/null || echo nogit)
# Voice/CPU diagnostics in the footer: OFF on the release branch (a debug build: `make DIAG=1`).
DIAG       ?= 0
ifeq ($(DIAG),1)
FM_DIAG_TAG := p
else
FM_DIAG_TAG :=
endif
ALU        ?= 0
ifeq ($(ALU),1)
FM_ALU_TAG := A
FM_ALU_CFLAGS := -DFM_CUSTOM_CPU=1
else
FM_ALU_TAG := N
FM_ALU_CFLAGS :=
endif
# Hardware voice mixer for the IT player: needs a bitstream built with HW_MIXER=1
# in menu_soc, which is what the release bitstreams are. ON by default on the
# release branch (tag H); `make HW_MIX=0` builds the fastmix A/B path.
HW_MIX     ?= 1
ifeq ($(HW_MIX),1)
FM_HW_TAG := H
FM_HW_CFLAGS := -DIT_HW_MIX=1
else
FM_HW_TAG :=
FM_HW_CFLAGS :=
endif
BUILD_ID := $(FM_ALU_TAG)$(FM_HW_TAG)$(BUILD_BASE)-$(GITREV)$(FM_DIAG_TAG)
ifeq ($(DIAG),1)
CFLAGS_DIAG := -DIT_PROFILE
else
CFLAGS_DIAG :=
endif
CFLAGS := -DPLAYER_BUILD=\"$(BUILD_ID)\" -Ifatfs -Ihelix -DHELIX_STATIC -DNO_DEPACKERS $(FM_ALU_CFLAGS) $(FM_HW_CFLAGS) $(CFLAGS_DIAG) -march=rv32im -mabi=ilp32 -O3 -flto -g -ffreestanding -fno-builtin -ffunction-sections -fdata-sections -fno-tree-loop-distribute-patterns -Wall
CXXFLAGS := $(CFLAGS) -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-unwind-tables
B      := build
# The build id embeds ALU/HW_MIX/DIAG and the git revision: all objects depend on
# it, so switching a flag (or committing) rebuilds instead of reusing stale .o.
CFG    := $(B)/.build_id
$(shell mkdir -p $(B); echo '$(BUILD_ID)' > $(CFG).tmp; if ! cmp -s $(CFG).tmp $(CFG); then mv $(CFG).tmp $(CFG); else rm -f $(CFG).tmp; fi)

all: ../roms/player.bin

# the ROM of musicplayer.kg (core.json roms, loaded to address 0 of the SRAM)
../roms/player.bin: $(B)/player.bin
	mkdir -p ../roms
	cp $< $@

$(B)/%.o: %.c $(wildcard *.h) $(wildcard formats/*.h) $(wildcard fatfs/*.h) | $(B)
	mkdir -p $(dir $@)
	$(CROSS)gcc $(CFLAGS) -c $< -o $@
$(B)/ay_players.o: ay_players.cpp | $(B)
	$(CROSS)g++ $(CXXFLAGS) -c $< -o $@
$(B)/ay/ay_engine.o: ay/ay_engine.cpp $(wildcard ay/players/*.h) | $(B)
	mkdir -p $(dir $@)
	$(CROSS)g++ $(CXXFLAGS) -c $< -o $@

$(B)/%.o: %.S | $(B)
	$(CROSS)gcc $(CFLAGS) -c $< -o $@
SRCS   := main.c player.c player_info.c ui_skin.c skin_graphic.c ui.c fonts.c gfx.c fpga.c xm_fpga.c ay_fpga.c analysis.c sound.c rpc.c settings.c spi.c sd.c diskio.c fs.c browser.c playlist.c userpl.c resume.c syscalls.c \
          it/it_parser.c it/it_player.c src.c fmt.c audio.c mixer.c fastmix.c mod_fpga.c plog.c it_fpga.c s3m_fpga.c stm_fpga.c sid_fpga.c sid_cpu.c mp3_fpga.c resample.c formats/mod.c formats/xm.c formats/s3m.c formats/stm.c formats/it.c formats/pt3.c formats/pt2.c formats/stc.c formats/ay_more.c formats/mp3.c formats/sid.c \
          fatfs/ff.c fatfs/ffunicode.c
HELIX_SRCS := helix/mp3dec.c helix/mp3tabs.c helix/bitstream.c helix/buffers.c helix/dequant.c \
              helix/huffman.c helix/imdct.c helix/scalfact.c helix/stproc.c helix/subband.c \
              helix/dqchan.c helix/dct32.c helix/hufftabs.c helix/polyphase.c helix/trigtabs.c
OBJS   := $(B)/crt0.o $(addprefix $(B)/,$(SRCS:.c=.o)) $(addprefix $(B)/,$(HELIX_SRCS:.c=.o)) $(B)/ay_players.o $(B)/ay/ay_engine.o
$(OBJS): $(CFG)
$(B)/player.o: ../core.json
$(B)/player.elf: $(OBJS) link.ld
	$(CROSS)gcc $(CFLAGS) -nostdlib -nostartfiles -T link.ld -Wl,--gc-sections -o $@ $(OBJS) -lc_nano -lm -lgcc
	$(CROSS)size $@
$(B)/player.bin: $(B)/player.elf
	$(CROSS)objcopy -O binary $< $@
$(B):
	mkdir -p $(B)
fonts:
	python3 tools/mkfonts.py fonts_gen.h
clean:
	rm -rf $(B)
.PHONY: all clean fonts
