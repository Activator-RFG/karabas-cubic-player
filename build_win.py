import os
import sys
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.abspath(__file__))
SW = os.path.join(ROOT, "src", "sw")
BUILD = os.path.join(SW, "build")
LIBXMP_DIR = os.path.join(ROOT, "third_party", "libxmp")
LIBXMP_INC = os.path.join(LIBXMP_DIR, "include")

# Locate RISC-V GCC toolchain (RISCV_TOOLCHAIN env var, PATH, or default local install)
def find_tool(name):
    env_dir = os.environ.get("RISCV_TOOLCHAIN", "")
    candidates = []
    if env_dir:
        candidates.append(os.path.join(env_dir, name))
        candidates.append(os.path.join(env_dir, "bin", name))
    found = shutil.which(name)
    if found:
        candidates.append(found)
    default_bin = r"D:\Spectrum\karabas-go-src\tools\xpack-riscv-none-elf-gcc-15.2.0-1\bin"
    candidates.append(os.path.join(default_bin, name))
    for c in candidates:
        if os.path.isfile(c):
            return c
        if os.path.isfile(c + ".exe"):
            return c + ".exe"
    raise FileNotFoundError(
        f"Cannot find {name}. Install xPack riscv-none-elf-gcc and add it to PATH or set RISCV_TOOLCHAIN."
    )

GCC = find_tool("riscv-none-elf-gcc")
GXX = find_tool("riscv-none-elf-g++")
OBJCOPY = find_tool("riscv-none-elf-objcopy")
SIZE = find_tool("riscv-none-elf-size")

BUILD_ID = "1.0-Karabas"

CFLAGS = [
    f'-DPLAYER_BUILD="{BUILD_ID}"',
    "-Ifatfs", "-Ihelix", "-Itremor/libogg/include", f"-I{LIBXMP_INC}",
    "-DHELIX_STATIC", "-DNO_DEPACKERS",
    "-DIT_HW_MIX=1",
    "-DLIBXMP_STATIC",
    "-march=rv32im", "-mabi=ilp32",
    "-O3", "-flto", "-g",
    "-ffreestanding", "-fno-builtin",
    "-ffunction-sections", "-fdata-sections",
    "-fno-tree-loop-distribute-patterns",
    "-Wall",
]

XMP_CFLAGS = [
    f"-I{LIBXMP_INC}",
    f"-I{os.path.join(LIBXMP_DIR, 'src')}",
    "-DLIBXMP_STATIC",
    "-DLIBXMP_NO_PROWIZARD",
    "-DLIBXMP_NO_DEPACKERS",
    "-DKARABAS_SDRAM_SAMPLES",
    "-DKARABAS_HW_MIXER",
    "-DNDEBUG",
    "-march=rv32im", "-mabi=ilp32",
    "-O2", "-flto",
    "-ffreestanding", "-fno-builtin",
    "-ffunction-sections", "-fdata-sections",
    "-fno-tree-loop-distribute-patterns",
    "-w",
]

XMP_SRCS = [
    "src/virtual.c", "src/format.c", "src/period.c", "src/player.c",
    "src/read_event.c", "src/dataio.c", "src/misc.c", "src/md5.c",
    "src/lfo.c", "src/scan.c", "src/control.c", "src/far_extras.c",
    "src/flt_extras.c", "src/med_extras.c", "src/filter.c", "src/effects.c",
    "src/flow.c", "src/mixer.c", "src/mix_all.c", "src/rng.c",
    "src/load_helpers.c", "src/load.c", "src/hio.c", "src/hmn_extras.c",
    "src/extras.c", "src/smix.c", "src/path.c", "src/memio.c",
    "src/mix_paula.c", "src/miniz_tinfl.c",
    "src/loaders/common.c", "src/loaders/iff.c", "src/loaders/itsex.c",
    "src/loaders/lzw.c", "src/loaders/voltable.c", "src/loaders/sample.c",
    "src/loaders/xm_load.c", "src/loaders/mod_load.c", "src/loaders/s3m_load.c",
    "src/loaders/stm_load.c", "src/loaders/669_load.c", "src/loaders/far_load.c",
    "src/loaders/mtm_load.c", "src/loaders/ptm_load.c", "src/loaders/okt_load.c",
    "src/loaders/ult_load.c", "src/loaders/mdl_load.c", "src/loaders/it_load.c",
    "src/loaders/stx_load.c", "src/loaders/pt3_load.c", "src/loaders/sfx_load.c",
    "src/loaders/flt_load.c", "src/loaders/st_load.c", "src/loaders/emod_load.c",
    "src/loaders/imf_load.c", "src/loaders/digi_load.c", "src/loaders/fnk_load.c",
    "src/loaders/ice_load.c", "src/loaders/liq_load.c", "src/loaders/ims_load.c",
    "src/loaders/masi_load.c", "src/loaders/masi16_load.c", "src/loaders/amf_load.c",
    "src/loaders/stim_load.c", "src/loaders/mmd_common.c", "src/loaders/mmd1_load.c",
    "src/loaders/mmd3_load.c", "src/loaders/rtm_load.c", "src/loaders/dt_load.c",
    "src/loaders/no_load.c", "src/loaders/arch_load.c", "src/loaders/sym_load.c",
    "src/loaders/med2_load.c", "src/loaders/med3_load.c", "src/loaders/med4_load.c",
    "src/loaders/dbm_load.c", "src/loaders/umx_load.c", "src/loaders/gdm_load.c",
    "src/loaders/gal5_load.c", "src/loaders/gal4_load.c", "src/loaders/mfp_load.c",
    "src/loaders/asylum_load.c", "src/loaders/muse_load.c", "src/loaders/hmn_load.c",
    "src/loaders/mgt_load.c", "src/loaders/chip_load.c", "src/loaders/abk_load.c",
    "src/loaders/coco_load.c", "src/loaders/xmf_load.c",
]

CXXFLAGS = CFLAGS + [
    "-fno-exceptions", "-fno-rtti",
    "-fno-threadsafe-statics", "-fno-use-cxa-atexit",
    "-fno-unwind-tables",
]

C_SRCS = [
    "main.c", "player.c", "player_info.c", "ui_skin.c", "skin_cubic.c", "ui.c",
    "fonts.c", "gfx.c", "fpga.c", "xm_fpga.c", "ay_fpga.c", "analysis.c", "sound.c",
    "rpc.c", "settings.c", "spi.c", "sd.c", "diskio.c", "fs.c", "browser.c",
    "playlist.c", "userpl.c", "resume.c", "esp_net.c", "syscalls.c",
    "it/it_parser.c", "it/it_player.c", "src.c", "fmt.c", "audio.c", "mixer.c",
    "fastmix.c", "mod_fpga.c", "plog.c", "it_fpga.c", "s3m_fpga.c", "stm_fpga.c",
    "sid_fpga.c", "sid_cpu.c", "mp3_fpga.c", "xmp_fpga.c", "sf2_synth.c", "midi_fpga.c", "wav_fpga.c", "ogg_fpga.c", "resample.c",
    "lha_dec.c", "ym_fpga.c", "vgm_chips.c", "opl4_wave.c", "saa1099.c", "vgm_fpga.c", "adlib_fpga.c", "adlib_a2m.c", "opl3/fast_opl.c",
    "cop_fpga.c", "tfm_fpga.c", "fur_fpga.c", "z80_mini.c", "ay_emul_fpga.c", "zx_dac_fpga.c",
    "cpu6502.c", "con_fpga.c", "con_gym.c", "con_kss.c", "con_nsf.c", "con_sap.c", "con_gbs.c", "con_hes.c", "con_spc.c", "con_s98.c", "con_ahx.c", "con_mdx.c", "con_sndh.c", "con_amiga.c", "con_daw.c",
    "formats/mod.c", "formats/xm.c", "formats/s3m.c", "formats/stm.c", "formats/it.c",
    "formats/xmp.c", "formats/midi.c", "formats/wav.c", "formats/flac.c", "formats/ogg.c", "formats/ym.c", "formats/vgm.c", "formats/adlib.c",
    "formats/cop.c", "formats/tfm.c", "formats/ts_mtc.c", "formats/fur.c", "formats/ay_emul.c", "formats/zx_dac.c", "formats/console.c",
    "formats/pt3.c", "formats/pt2.c", "formats/stc.c", "formats/ay_more.c",
    "formats/mp3.c", "formats/sid.c",
    "fatfs/ff.c", "fatfs/ffunicode.c",
]

HELIX_CFLAGS = [
    "-Ifatfs", "-Ihelix",
    "-DHELIX_STATIC",
    "-march=rv32im", "-mabi=ilp32",
    "-O2", "-fno-unroll-loops", "-flto",
    "-ffreestanding", "-fno-builtin",
    "-ffunction-sections", "-fdata-sections",
    "-fno-tree-loop-distribute-patterns",
    "-w",
]

HELIX_SRCS = [
    "flac_fpga.c",
    "helix/mp3dec.c", "helix/mp3tabs.c", "helix/bitstream.c", "helix/buffers.c",
    "helix/dequant.c", "helix/huffman.c", "helix/imdct.c", "helix/scalfact.c",
    "helix/stproc.c", "helix/subband.c", "helix/dqchan.c", "helix/dct32.c",
    "helix/hufftabs.c", "helix/polyphase.c", "helix/trigtabs.c",
]

CPP_SRCS = ["ay_players.cpp", "ay/ay_engine.cpp"]
ASM_SRCS = ["crt0.S"]

TREMOR_CFLAGS = [
    "-Itremor", "-Itremor/libogg/include",
    "-DVAR_ARRAYS", "-D_LOW_ACCURACY_",
    "-march=rv32im", "-mabi=ilp32",
    "-O3", "-flto",
    "-ffreestanding", "-fno-builtin",
    "-ffunction-sections", "-fdata-sections",
    "-fno-tree-loop-distribute-patterns",
    "-w",
]

TREMOR_SRCS = [
    "tremor/block.c", "tremor/codebook.c", "tremor/floor0.c", "tremor/floor1.c",
    "tremor/info.c", "tremor/mapping0.c", "tremor/mdct.c", "tremor/registry.c",
    "tremor/res012.c", "tremor/sharedbook.c", "tremor/synthesis.c",
    "tremor/vorbisfile.c", "tremor/window.c",
    "tremor/libogg/src/bitwise.c", "tremor/libogg/src/framing.c",
]

def compile_one(job):
    compiler, flags, src, obj = job
    os.makedirs(os.path.dirname(obj), exist_ok=True)
    cmd = [compiler] + flags + ["-c", src, "-o", obj]
    r = subprocess.run(cmd, cwd=SW, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"Failed {src}:\n{r.stdout}\n{r.stderr}")
    return src, r.stderr

def main():
    os.makedirs(BUILD, exist_ok=True)
    jobs = []
    objs = []
    for s in ASM_SRCS:
        obj = os.path.join("build", os.path.splitext(s)[0] + ".o")
        jobs.append((GCC, CFLAGS, s, os.path.join(SW, obj)))
        objs.append(obj)
    for s in C_SRCS:
        obj = os.path.join("build", os.path.splitext(s)[0] + ".o")
        jobs.append((GCC, CFLAGS, s, os.path.join(SW, obj)))
        objs.append(obj)
    for s in CPP_SRCS:
        obj = os.path.join("build", os.path.splitext(s)[0] + ".o")
        jobs.append((GXX, CXXFLAGS, s, os.path.join(SW, obj)))
        objs.append(obj)
    for s in XMP_SRCS:
        src_abs = os.path.join(LIBXMP_DIR, s)
        obj = os.path.join("build", "libxmp", os.path.splitext(s)[0] + ".o")
        jobs.append((GCC, XMP_CFLAGS, src_abs, os.path.join(SW, obj)))
        objs.append(obj)
    for s in HELIX_SRCS:
        obj = os.path.join("build", os.path.splitext(s)[0] + ".o")
        jobs.append((GCC, HELIX_CFLAGS, s, os.path.join(SW, obj)))
        objs.append(obj)
    for s in TREMOR_SRCS:
        obj = os.path.join("build", os.path.splitext(s)[0] + ".o")
        jobs.append((GCC, TREMOR_CFLAGS, s, os.path.join(SW, obj)))
        objs.append(obj)

    print(f"Compiling {len(jobs)} units...")
    with ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as ex:
        for src, warn in ex.map(compile_one, jobs):
            if warn.strip():
                print(f"[warn {src}] {warn.strip()}")

    elf = os.path.join(BUILD, "player.elf")
    bin_out = os.path.join(BUILD, "player.bin")
    link_cmd = [GCC] + CFLAGS + [
        "-nostdlib", "-nostartfiles", "-T", "link.ld", "-Wl,--gc-sections",
        "-o", elf,
    ] + objs + ["-lc_nano", "-lm", "-lgcc"]
    print("Linking player.elf...")
    r = subprocess.run(link_cmd, cwd=SW, capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stdout)
        print(r.stderr)
        sys.exit(r.returncode)
    subprocess.run([SIZE, elf], check=True)
    subprocess.run([OBJCOPY, "-O", "binary", elf, bin_out], check=True)

    src_dir = os.path.join(ROOT, "src")
    roms_dir = os.path.join(src_dir, "roms")
    os.makedirs(roms_dir, exist_ok=True)
    shutil.copyfile(bin_out, os.path.join(roms_dir, "player.bin"))

    boards = []
    for b in ("go", "mini", "minig"):
        b_bin = os.path.join(src_dir, f"karabas_{b}.bin")
        prebuilt = os.path.join(src_dir, "prebuilt", f"karabas_{b}.bin")
        if not os.path.isfile(b_bin) and os.path.isfile(prebuilt):
            shutil.copyfile(prebuilt, b_bin)
        if os.path.isfile(b_bin):
            boards.append(b)
    if not boards:
        raise FileNotFoundError("No FPGA bitstreams found in src/ or src/prebuilt/")

    out_kg = os.path.join(ROOT, "cubicplayer.kg")
    if os.path.isfile(out_kg):
        os.remove(out_kg)
    make_core = os.path.join(src_dir, "make_core.py")
    r = subprocess.run([sys.executable, make_core, "core.json", out_kg, "--boards", ",".join(boards)],
                       cwd=src_dir, capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stdout)
        print(r.stderr)
        sys.exit(r.returncode)
    print(r.stdout.strip())
    print(f"Built {out_kg}: {os.path.getsize(out_kg)} bytes (ROM={os.path.getsize(bin_out)} B, boards={','.join(boards)})")

if __name__ == "__main__":
    main()
