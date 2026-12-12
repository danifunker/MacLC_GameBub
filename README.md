# Macintosh LC for Game Bub

An FPGA core for the [Game Bub](https://gamebub.net/) that recreates the
**Apple Macintosh LC** (1990). It runs System 7 and classic Mac games and
software from disk images on the Game Bub's microSD card.

It is a port of the [MiSTer Macintosh LC core](https://github.com/danifunker/MacLC_MiSTer),
which grew out of Sorgelig's MacPlus core and the Plus Too project.

## Features

- **68020 CPU**, the V8 video/sound chip and the Egret system controller of a
  real Mac LC
- **Hard disks of any size**, up to the 4 GB limit of a FAT32 file
- **Floppy disks**: 800K and 1.44 MB, raw or DiskCopy 4.2 images
- **CD-ROM drive** with **CD audio**: `.cue`/`.bin` and `.iso` images
- **Colour display** at 512×384, like Apple's 12" RGB monitor
- **Sound**, including the startup chime and CD audio
- **2 MB or 10 MB** of memory
- **Saves your work**: changes to disk images are written to the card as the
  Mac makes them

## What you need

- A **Game Bub rev 4** with firmware **1.1.0 or later**
- A **microSD card** formatted FAT32
- A **Macintosh LC ROM** file (512 KB, checksum `$350EACF0`, the same file
  MiSTer calls `boot0.rom`). The ROM is copyrighted by Apple and is not
  included.
- A bootable **disk image**, for example a System 7.1 hard disk

## Installation

1. Download the latest zip from the
   [Releases](https://github.com/danifunker/MacLC_GameBub/releases) page.
2. Unzip it at the root of the SD card. This creates
   `cores/danifunker.MacLC/`.
3. Copy your ROM into that folder and name it `MacLC.rom`.
4. Copy your disk images anywhere on the card, for example a `mac/` folder.
5. On the Game Bub, start **Macintosh LC**.

When the core starts it asks for a hard disk, then a floppy, then a CD.
Pick the ones you want; a bootable floppy starts before the hard disk.

## Disk images

| Drive | File types | Notes |
|---|---|---|
| Hard disk | `.hda`, `.img`, `.vhd` | SCSI ID 0. Read and write. |
| Floppy | `.dsk`, `.image` | Turn on **Floppy Writes** before the Mac writes to a floppy. |
| CD-ROM | `.cue`, `.bin`, `.iso`, `.toast` | SCSI ID 3. Read only. |

**CD-ROMs**
- Keep the `.cue` and `.bin` together in one folder with the same name
  (`Game.cue` and `Game.bin`), and pick the `.cue`.
- Some rips keep every track in its own `.bin`. Join them on a computer
  first with the script in the zip: `python3 tools/merge_cue.py "Game.cue"`.
- A `.bin` on its own works as a data disc, without CD audio.
- The Mac needs Apple's CD-ROM software installed: Apple CD-ROM, Foreign File
  Access and Audio CD Access.

**New hard disks**: Apple HD SC Setup doesn't accept the emulated drive.
Format new disks with Lido, or start from a ready-made image.

## Controls

The Game Bub has no keyboard or mouse, so the buttons stand in for them.
Press **Select** to switch between mouse mode and keyboard mode.

| Button | Mouse mode | Keyboard mode |
|---|---|---|
| D-pad | Move the pointer (hold to speed up) | Arrow keys |
| A | Mouse button | Return |
| B | Space | Space |
| X | Shift | Shift |
| Y | N | N |
| L | Escape | Escape |
| R | Option | Option |
| Start | Command | Command |
| Select | Switch to keyboard mode | Switch to mouse mode |

## Settings

| Setting | What it does |
|---|---|
| Memory | 2 MB or 10 MB. Takes effect when the Mac restarts. |
| Start In | Start in mouse mode or keyboard mode. |
| Floppy Writes | Let the Mac write to floppy images. Off by default. |
| Restart Mac | Restart the Mac, like its reset button. |
| Interrupt (MacsBug) | Press the Mac's interrupt switch, for debuggers. |
| Reset PRAM | Clear the Mac's settings memory and restart. |

## Saving

- **Disks** are saved as you go: the core writes changes to the image on
  the card shortly after the Mac makes them.
- **PRAM** holds the Mac's settings, such as the startup disk, volume and
  colours. It is kept in `MacLC.nvr` in the core's folder, shared by all
  your disks, and is saved **when you exit the core** from the Game Bub
  menu. If you switch the Game Bub off without exiting, recent settings
  changes are lost.
- Before you exit, choose **Special → Shut Down** on the Mac, as you would
  on a real one.

## Known limitations

- You can't change disks while the Mac is running; they are picked when the
  core starts.
- The Mac's clock starts at the date the core was built each time you start
  it. The Game Bub doesn't pass the real time to cores, so set the date by
  hand if a program needs it.
- The Game Bub reads one disk file at a time, so CD music can skip while the
  Mac is using the hard disk.
- The display is fixed at 512×384.

## Building from source

See [docs/BUILDING.md](docs/BUILDING.md).

## Credits

- [MiSTer Macintosh LC core](https://github.com/danifunker/MacLC_MiSTer),
  the Mac LC this core runs
- Sorgelig's [MacPlus core](https://github.com/MiSTer-devel/MacPlus_MiSTer)
  and Steve Chamberlin's [Plus Too](http://www.bigmessowires.com/plus-too/),
  which it builds on
- The TG68K CPU core by Tobias Gubener
- The [Game Bub](https://gamebub.net/) and its core framework by Eli Lipsitz
- [MAME](https://www.mamedev.org/), the reference for how the LC's chips
  behave

## License

GPL-3.0-or-later; see [LICENSE](LICENSE). The Game Bub framework inside the
bitstream is CERN-OHL-W-2.0. Apple's ROMs and system software are not
covered by this license and are not included.
