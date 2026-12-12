# Building and running the Game Bub Mac LC core

Three machines are involved:

| Where | What runs there |
|---|---|
| **Any machine (this Mac included)** | Editing, `scripts/import_maclc.py`, `scripts/lint.sh`, the Verilator simulation `sim/run_tb.sh` |
| **The "Vivado machine"**: Linux, or Windows with WSL2 | The FPGA build. AMD's Vivado only runs on Linux and Windows. |
| **The Game Bub** | Runs the `.bit` from its microSD card |

"Vivado" is AMD/Xilinx's FPGA build tool, the equivalent of Quartus for
Intel/Altera chips. Game Bub uses a Xilinx Artix-7, so it needs Vivado where
MiSTer and the Pocket needed Quartus.

## Source layout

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

## Quick start

```bash
git submodule update --init
scripts/lint.sh                         # Verilator lint, any OS
sim/run_blockdev_tb.sh                  # on-demand disk checks, seconds
sim/run_tb.sh +frames=450 +dump=50      # boot in simulation (sim_out/)
./mill root.buildCore --target gamebub_rev4   # bitstream; needs Vivado (Linux/WSL)
```

## Licences of the parts

**GPL-3.0-or-later** (see [LICENSE](../LICENSE)). The machine RTL comes from the
MiSTer Macintosh LC core, based on Sorgelig's MacPlus core and Plus Too. Its
files are GPL-2.0-or-later and GPL-3.0-or-later, and the TG68K CPU is
LGPL-3.0-or-later, so the core as a whole is GPL-3.0-or-later. The Game Bub
framework is used unmodified, under CERN-OHL-W-2.0; since v1.1.0 its
licence (`framework/LICENSE`) also offers GPL-2.0-or-later.
The release bitstreams contain both; their source is this repository and
the pinned framework submodule.

Apple's ROMs and system software are not covered by this license and are not
included.

---

## 1. Set up Vivado on WSL2 (one time)

You already run Quartus in WSL, so this follows the same pattern.

1. **Disk and RAM.** Plan for about 40 GB free on the WSL disk for the
   download and install. Vivado needs a few GB of RAM for a chip this size,
   so give WSL at least 8 GB. If WSL is capped lower, raise `memory=` in
   `%UserProfile%\.wslconfig`.
2. **Download.** Create a free AMD account and download the *AMD Unified
   Installer for FPGAs & Adaptive SoCs*, **Linux self-extracting web
   installer** (`FPGAs_AdaptiveSoCs_Unified_<version>_Lin64.bin`), from
   <https://www.xilinx.com/support/download.html>. The framework needs
   **2023.2 or newer**. This core is built with **2025.2**. Avoid 2026.1:
   its free tier needs a license file renewed every year and limits the ILA.
3. **Install from inside WSL.** On Windows 11, WSLg shows the graphical
   installer:
   ```bash
   chmod +x FPGAs_AdaptiveSoCs_Unified_*_Lin64.bin
   ./FPGAs_AdaptiveSoCs_Unified_*_Lin64.bin
   ```
   * Product: **Vivado**. Edition: **Vivado ML Standard**. This edition is
     free and covers the XC7A100T.
   * Devices: tick only **7 Series → Artix-7**. Untick everything else (Zynq,
     UltraScale, Versal, Vitis, DocNav) to save tens of gigabytes.
   * Install location: the default `/tools/Xilinx` is fine (it needs `sudo`),
     or use `~/Xilinx`.
   If WSLg is unavailable, the installer has a text-only batch mode: run it
   with `--noexec --target ~/xinstall`, then `~/xinstall/xsetup -b ConfigGen`,
   edit the generated config, and run `xsetup -b Install -a XilinxEULA,3rdPartyEULA -c <config>`.
4. **Libraries** (Ubuntu): `sudo apt install libtinfo6 libncurses6 libx11-6 libxrender1 libxtst6 libxi6 make`.
   On 22.04/24.04, if Vivado complains about `libtinfo.so.5`, add the
   compatibility symlink AMD documents for your Vivado version.
   Vivado's scripts force `LC_ALL=en_US.UTF-8` and crash without it:
   `sudo locale-gen en_US.UTF-8`.
5. **Put Vivado on your PATH**, adjusting the version and location:
   ```bash
   echo 'source /tools/Xilinx/2025.2/Vivado/settings64.sh' >> ~/.bashrc
   ```
   Check with `vivado -version`. Ubuntu's `.bashrc` stops early in
   non-interactive shells, so a build started from Windows has to source
   the file itself:
   ```bash
   wsl.exe -d Ubuntu-24.04 --exec bash -lc 'source /tools/Xilinx/2025.2/Vivado/settings64.sh && cd /mnt/c/<path>/MacLC_GameBub && ./mill root.buildCore --target gamebub_rev4'
   ```
6. **The framework's other needs:** Python 3.12+ (`sudo apt install python3.12
   python3.12-venv`, or use `uv`/`pyenv`), `git`, and `curl`. Mill downloads
   its own JDK for Chisel, but since framework v1.1.0 (Mill 1.4.1) the Mill
   launcher itself needs **glibc 2.43** for its native build. On older
   systems, Ubuntu 24.04 included, it falls back to the JVM build and stops
   with `exec: java: not found` unless a Java runtime is installed:
   `sudo apt install openjdk-21-jre-headless`.
7. **Building from a Windows checkout** (`/mnt/c/...`): mount Windows drives
   with Linux permissions, or the `mill` launcher cannot `chmod` its files.
   In `/etc/wsl.conf`:
   ```ini
   [automount]
   options = "metadata,uid=1000,gid=1000"
   ```
   then `wsl --shutdown`. The repo's `.gitattributes` checks out LF line
   endings; also run `git -C framework config core.autocrlf false` and
   re-checkout the submodule, or `mill` fails with `sh\r: not found`.
   Don't leave a shell open inside `build/`: Windows then cannot delete the
   folder and the next build fails.

### Or: use a Vivado installed on Windows

Vivado can be installed on Windows instead (`xsetup.exe`, the same
choices as above, default location `C:\AMDDesignTools`). Mill and the
Chisel step still run in WSL, which needs everything in step 6 above but not
Vivado itself, and `scripts/wsl/vivado` hands every Vivado call to the
Windows `vivado.bat`. Synthesis and place & route, nearly all of the build
time, then run natively on Windows. The checkout must be on a Windows drive
(`/mnt/c/...`), since Windows Vivado opens the same build folder:

```bash
PATH="$PWD/scripts/wsl:$PATH" ./mill root.buildCore --target gamebub_rev4
```

The script picks the newest `vivado.bat` under `C:\AMDDesignTools`,
`C:\AMDFPGA` or `C:\Xilinx`; set `VIVADO_BAT` to a Windows path to choose another.

## 2. Build the bitstream (on the Vivado machine)

```bash
git clone --recurse-submodules <your repo URL> MacLC_GameBub
cd MacLC_GameBub
./mill root.buildCore --target gamebub_rev4
```

The first run downloads Mill, Scala and Chisel. The command then:
1. elaborates `chisel/src/MacLC.scala` with the framework to SystemVerilog
   (and prints our module's port template);
2. collects every `.v/.sv/.vhdl/.xdc` under `rtl/`;
3. runs Vivado synthesis, place and route, and bitstream generation.

The result is `build/MacLC-gamebub_rev4/MacLC-gamebub_rev4.bit`. It takes
about 45 minutes on an 8-thread laptop with 6 GB for WSL. Keep these
reports for review:
* `*.runs/impl_1/*_utilization_placed.rpt`: **block RAM** is the resource to
  watch (see `docs/PORT_PLAN.md`).
* `*.runs/impl_1/*_timing_summary_routed.rpt`: look for `WNS` ≥ 0 and read the
  I/O section for the SDRAM/SRAM constraints in `rtl/gamebub/maclc.xdc`.

Release 0.1.0 used 127 of 135 BRAM36 and met timing (WNS +0.56 ns,
WHS +0.036 ns). The on-demand disk cache in `gb_blockdev` adds one BRAM36
(its write buffer is in LUTs).
Release 1.2.1, with the CD-ROM and its cue parser, uses 130 of 135 and
meets timing (WNS +0.437 ns, WHS +0.025 ns).

To publish a build, zip `core.json`, `files.json`, `settings.json`,
`LICENSE.txt` and the `.bit` under `cores/danifunker.MacLC/` (never the ROM),
plus `scripts/merge_cue.py` as `tools/merge_cue.py`, as
`releases/MacLC_GameBub_<yyyymmdd>.zip`.
Before building a release, set `version` and `release_date` in
`metadata/core.json`. Publish it as a GitHub release (not a draft or
pre-release) with that zip attached: the
[Game Bub core directory](https://github.com/gamebub/core-directory) picks up
the newest release on its own and checks `core.json` (`metadata.id` matching
the folder, `version`, top-level `min_firmware`, `description` up to 256
bytes, `url` up to 128 bytes).

## 3. Put it on the Game Bub

The Game Bub needs firmware **v1.1.0 or later**: the core reads and writes
its disks with the on-demand file commands of framework v1.1.0
(`core.json` sets `min_firmware`). On a FAT32 microSD card with an MBR partition table:

```
/cores/danifunker.MacLC/
    core.json                 <- metadata/core.json
    files.json                <- metadata/files.json
    settings.json             <- metadata/settings.json
    MacLC-gamebub_rev4.bit    <- the build output
    MacLC.rom                 <- your Mac LC ROM (512 KiB, same as MiSTer's boot0.rom)
```

Disk images go anywhere on the card; the core asks for them when it starts:
* **Hard Disk**: `.hda`/`.img`/`.vhd`, any size up to FAT32's 4 GiB file
  limit. The firmware always asks for one; for floppy-only use pick a
  small placeholder image.
* **Floppy Disk**: `.dsk`/`.image` (raw or DiskCopy 4.2), up to 1.44 MB.
  "Floppy Writes" must be on before the Mac can write to it.
* **CD-ROM**: the `.cue` or `.bin` of a cue/bin set (data plus CD audio
  tracks; the two files must have the same name), or a plain `.iso`/`.toast`
  (2048-byte sectors). The core reads the `.cue` itself
  (`rtl/gamebub/gb_cue.sv`); files.json lists the `.cue` and `.bin` as
  `dependent_on_0` files of the selected one. A cue that names several
  `.bin` files is joined first with `scripts/merge_cue.py`.

Both disks are `on_demand` files: the core reads and writes sectors on the
card while the Mac runs, and asks the firmware to flush after a quarter of
a second without disk activity. PRAM is still copied in at start and saved
**when you exit the core normally**, to `MacLC.nvr` in the core's folder
(one file shared by every disk; created on the first exit).

### Controls (from the Pocket port)
| Button | Mouse mode | Keyboard mode |
|---|---|---|
| D-pad | move the pointer (holds accelerate) | arrow keys |
| A | mouse button | Return |
| B / X / Y | Space / Shift / N | same |
| L / R | Escape / Option | same |
| Start | Command | same |
| Select | switch mouse ↔ keyboard mode | |

## 4. Simulate first (on any machine with Verilator ≥ 5)

```bash
scripts/lint.sh                      # whole design, ~10 s
sim/run_blockdev_tb.sh               # on-demand disks, seconds (+host_be, +no_floppy)
sim/run_tb.sh +frames=450 +dump=50   # boot the Mac, ~8 min; frames in sim_out/
python3 scripts/ppm2png.py sim_out/frame_0450.ppm
```

The testbench (`sim/tb_gamebub.sv`) stands in for the Game Bub MCU. It loads
the ROM through the real host protocol, sends SetupComplete and CoreRun,
serves the disk images through the on-demand file commands
(`sim/mcu_ondemand.svh`; the images are opened read-only and the Mac's
writes kept in memory), and records what the framework would put on
screen. See its header for plusargs (`+hd=`, `+floppy=`, `+host_be`,
`+od_trace`, ...). `sim/tb_blockdev.sv` checks the disk path alone, byte by
byte, in both host byte orders.

`scripts/lint.sh` waives `PROCASSINIT`, which Verilator 5.032 does not know
yet: on 5.032, drop that waiver when running it by hand.

## 5. Debugging on hardware

See `docs/PORT_PLAN.md` §5. In order of cost:
* **PMOD debug beacon.** Connect a 3.3 V USB-serial adapter's RX to PMOD pin 3
  and GND to GND, and open a terminal at 115200 8N1. Every 0.5 s the core
  prints a line of nine hex words, described in `rtl/gamebub/maclc_gamebub.sv`
  above `gb_debug_uart`. The first word starting `4842` means the core is
  alive.
* **Mac serial port.** PMOD pin 1 is the Mac's modem-port TxD and pin 2 its
  RxD (3.3 V levels).
* **JTAG + Vivado ILA** through J702 with a Digilent JTAG-HS2. The scripts
  and the flow are in `scripts/debug/README.md`.
