# Macintosh LC for Game Bub

A port of the [MiSTer Macintosh LC core](https://github.com/danifunker/MacLC_MiSTer) to
[Game Bub](https://gamebub.net/), using the Game Bub Core Framework
(v1.1.0, in `framework/` as a git submodule — never edited here).

**Status: early alpha.** Release 0.1.0 runs on a Game Bub rev 4: it boots
System 7.1 from a floppy or a hard disk image, with colour, the startup
chime and sound. Version 1.0.0 (this branch) moves to framework v1.1.0,
which reads and writes the disk images on the card as the Mac uses them,
so hard disks can be any size. That part is verified in simulation only,
not yet on hardware.
See [Limits](#limits) for what the framework and firmware still rule out. See [docs/PORT_PLAN.md](docs/PORT_PLAN.md) for the
details and [docs/BUILDING.md](docs/BUILDING.md) to build it yourself.

## Try it

You need:
* a **Game Bub rev 4** with firmware **v1.1.0 or later** (`core.json` says
  so; older firmware cannot serve the disks on demand);
* a **FAT32 microSD card with an MBR** partition table;
* a **Mac LC ROM** (512 KiB, the same file as MiSTer's `boot0.rom`). It is
  Apple's copyrighted code and is not included;
* disk images (`.hda` hard disk, `.dsk` floppy).

1. Unzip the newest `releases/MacLC_GameBub_*.zip` at the root of the card.
   It creates `/cores/danifunker.MacLC/`.
2. Copy your ROM into that folder as `MacLC.rom`.
3. Put disk images anywhere on the card (a `mac/` folder works).
4. Start "Macintosh LC" from the Game Bub menu. It asks for a hard disk
   first, then a floppy, then a CD. A bootable floppy boots before the hard
   disk.

Disks:
* **Hard disk** (`.hda`/`.img`/`.vhd`): any size up to FAT32's 4 GiB file
  limit. The firmware insists on a hard disk, so for floppy-only use pick
  any small placeholder image.
* **Floppy** (`.dsk`/`.image`, raw or DiskCopy 4.2): up to 1.44 MB. Turn on
  **Floppy Writes** in the settings before the Mac writes to it.
* **CD-ROM** (SCSI ID 3, read-only): pick the `.cue` or the `.bin` of a
  cue/bin set, or a plain `.iso`/`.toast`. Audio tracks play through the
  Mac (CD audio). The `.cue` and its `.bin` must sit in the same folder
  with the same name (`Game.cue` + `Game.bin`), because the firmware can
  only open files named after the one you picked. A rip that keeps each
  track in its own `.bin` (Redump style) must first be joined on a
  computer: `python3 tools/merge_cue.py "Game.cue"`. A lone `.bin` without
  a cue works as one data track. The Mac needs Apple's CD-ROM software
  (Apple CD-ROM, Foreign File Access, Audio CD Access) to use it. Using the
  hard disk while an audio track plays may make the music skip: the Game
  Bub keeps only one disk file open at a time.
* Disk writes go to the card **as the Mac makes them**, and are flushed once
  the disks have been idle for a quarter of a second. PRAM (the Mac's
  settings and clock) is still saved only when you exit the core normally,
  to `MacLC.nvr` in the core's folder; every disk shares it.
* Apple HD SC Setup refuses the emulated drive. Format new disks with Lido,
  or start from a prepared image.

Controls:

| Button | Mouse mode | Keyboard mode |
|---|---|---|
| D-pad | move the pointer (hold to accelerate) | arrow keys |
| A | mouse button | Return |
| B / X / Y | Space / Shift / N | same |
| L / R | Escape / Option | same |
| Start | Command | same |
| Select | switch mouse ↔ keyboard mode | |

Settings: memory (2 or 10 MB, applied on restart), start in mouse or
keyboard mode, Floppy Writes, Restart Mac, Interrupt (MacsBug), Reset PRAM.

## Limits

These come from the framework (v1.1.0) and firmware, not from the FPGA:
* The disks are chosen when the core starts; there are no disk swaps while
  the Mac runs.
* Video is 512×384 (the 12" RGB monitor) at 9 bits per pixel, dithered,
  because the framework frame buffer lives in block RAM.
* No keyboard or mouse: the 12 buttons are mapped as above.
* No clock from the host: the Mac's date resets unless PRAM was saved.

[docs/FRAMEWORK_ISSUES.md](docs/FRAMEWORK_ISSUES.md) lists these and the bugs
found along the way, written to be filed upstream.

## Layout

| Path | What |
|---|---|
| `framework/` | Game Bub framework (submodule, pinned) |
| `chisel/src/MacLC.scala` | Declares the framework interfaces the core uses |
| `rtl/gamebub/` | Game Bub platform layer: host protocol, block devices, VRAM in SRAM, video, input, clocks, constraints |
| `rtl/maclc/` | The Mac itself, **imported** from the MiSTer core by `scripts/import_maclc.py`; never edit by hand |
| `metadata/` | `core.json`, `files.json`, `settings.json` for the SD card |
| `releases/` | Built cores, ready to unzip onto the SD card |
| `sim/` | Verilator testbenches (`tb_gamebub.sv` boots the core; `tb_blockdev.sv` checks the on-demand disks), a model of the MCU's file commands, Xilinx primitive stubs, Verilog CPU for simulation |
| `scripts/` | `import_maclc.py`, `lint.sh`, `ppm2png.py`, `merge_cue.py` (joins a multi-`.bin` CD rip); `debug/` has the JTAG/ILA tooling |

## Quick start (developers)

```bash
git submodule update --init
scripts/lint.sh                         # Verilator lint, any OS
sim/run_blockdev_tb.sh                  # on-demand disk checks, seconds
sim/run_tb.sh +frames=450 +dump=50      # boot in simulation (sim_out/)
./mill root.buildCore --target gamebub_rev4   # bitstream; needs Vivado (Linux/WSL)
```

## License

**GPL-3.0-or-later** (see [LICENSE](LICENSE)). The machine RTL comes from the
MiSTer Macintosh LC core, based on Sorgelig's MacPlus core and Plus Too. Its
files are GPL-2.0-or-later and GPL-3.0-or-later, and the TG68K CPU is
LGPL-3.0-or-later, so the core as a whole is GPL-3.0-or-later. The Game Bub
framework is used unmodified, under CERN-OHL-W-2.0; since v1.1.0 its
licence (`framework/LICENSE`) also offers GPL-2.0-or-later.
The release bitstreams contain both; their source is this repository and
the pinned framework submodule.

Apple's ROMs and system software are not covered by this license and are not
included.
