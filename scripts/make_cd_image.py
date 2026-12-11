#!/usr/bin/env python3
"""make_cd_image.py - turn a CD image into one .mcd file for the Game Bub Mac LC.

The Game Bub firmware gives the core one file per drive and cannot read
.cue sheets, so a disc with audio tracks (or a raw 2352-byte .bin) is
converted once, on any computer, into a single .mcd file:

    python3 make_cd_image.py "My Disc.cue"          -> "My Disc.mcd"
    python3 make_cd_image.py disc.bin -o disc.mcd   (raw .bin, no .cue)

Plain 2048-byte images (.iso, .toast, .cdr) need no conversion: select them
directly. They have no audio tracks.

.mcd layout (all integers little-endian):
    0     1024  "MCDA" TOC blob, exactly what MiSTer's Main builds for the
                MacLC core (support/mac/mac_cdrom_resp.cpp mac_cd_build_blob):
                  0  "MCDA"      4  version 1     5  1
                  6  track count 7  data track (1-based, 0 = none)
                  8  lead-out LBA (u32)
                 16+8k  track k: ctrl (0x14 data, 0x10 audio), 0,
                        start LBA (u32), pregap frames (u16)
                992   "GBCD"  996 layout version (1)
                1000  data_off    1004 data_len      1008 capacity (512-blocks)
                1012  audio_off   1016 audio_lba0    1020 audio_frames
    data_off    the data track's 2048-byte user data, sector after sector
    audio_off   raw 2352-byte frames for disc LBAs audio_lba0 .. +audio_frames-1
                (frames that belong to no audio track, e.g. pregaps, are zero)

Disc LBAs are 0-based (no +150), as in MiSTer's Main and the core's TOC.
The core (rtl/gamebub/gb_blockdev.sv) serves:
    data LBA n (512-byte units)  -> data_off + n*512, zeros past data_len
    TOC LBA 0x7FFF0000 + k       -> bytes k*512 .. of this file
    audio LBA 0x40000000 + d     -> one 2352-byte frame at
                                    audio_off + (d - audio_lba0)*2352
"""

import argparse
import os
import struct
import sys

T_AUDIO, T_MODE1, T_MODE2 = 0, 1, 2
ALIGN = 4096
MAX_TRACKS = 99


class Track:
    def __init__(self):
        self.type = T_MODE1
        self.ss = 2352          # bytes per sector in the source file
        self.path = None
        self.start = 0          # disc LBA of INDEX 01
        self.end = 0            # disc LBA one past the last frame
        self.offset = 0         # source frame = disc LBA + offset
        self.pregap = 0


def user_data_offset(t):
    """Byte offset of the 2048 user bytes in a source sector (Main's layout_data_off)."""
    if t.ss == 2048:
        return 0
    if t.ss == 2336:
        return 8
    return 24 if t.type == T_MODE2 else 16


def msf(text):
    m, s, f = (int(x) for x in text.split(":"))
    return (m * 60 + s) * 75 + f


def parse_cue(cue_path):
    """Port of Main_MiSTer support/mac/mac_cdrom.cpp mount_cue()."""
    with open(cue_path, "r", errors="replace") as fh:
        lines = fh.read().splitlines()
    tracks = []
    cue_dir = os.path.dirname(os.path.abspath(cue_path))
    fpath = None
    fsize = 0
    file_base = 0
    synth = 0
    pending_pregap = 0
    cur_type, cur_ss = None, 0
    index0 = None
    prev_in_file = None

    def close_file():
        nonlocal file_base
        if prev_in_file is None:
            return
        p = tracks[prev_in_file]
        ffr = fsize // p.ss
        infile1 = p.start + p.offset
        p.end = p.start + (ffr - infile1 if ffr > infile1 else 0)
        file_base = p.end - synth

    for raw in lines:
        line = raw.strip()
        word = line.split(" ", 1)[0].upper() if line else ""
        if word == "FILE":
            close_file()
            q1 = line.find('"')
            q2 = line.find('"', q1 + 1) if q1 >= 0 else -1
            if q1 < 0 or q2 <= q1 + 1 or "BINARY" not in line[q2 + 1:].upper():
                sys.exit("unsupported FILE line (only quoted BINARY files): " + line)
            fpath = os.path.join(cue_dir, line[q1 + 1:q2])
            if not os.path.isfile(fpath):
                sys.exit("the .cue names a file that is not there: " + fpath)
            fsize = os.path.getsize(fpath)
            prev_in_file = None
        elif word == "TRACK":
            if len(tracks) >= MAX_TRACKS:
                break
            u = line.upper()
            index0 = None
            if "AUDIO" in u:
                cur_type, cur_ss = T_AUDIO, 2352
            elif "MODE1/2352" in u:
                cur_type, cur_ss = T_MODE1, 2352
            elif "MODE1/2048" in u:
                cur_type, cur_ss = T_MODE1, 2048
            elif "MODE2/2352" in u:
                cur_type, cur_ss = T_MODE2, 2352
            elif "MODE2/2336" in u:
                cur_type, cur_ss = T_MODE2, 2336
            else:
                sys.exit("unsupported TRACK type: " + line)
        elif word == "PREGAP":
            pending_pregap += msf(line.split()[1])
        elif word == "INDEX" and cur_type is not None:
            parts = line.split()
            idx = int(parts[1])
            if idx == 0:
                index0 = msf(parts[2])
            elif idx == 1:
                if fpath is None:
                    sys.exit("INDEX before any FILE line")
                index1 = msf(parts[2])
                synth += pending_pregap
                k = Track()
                k.type, k.ss, k.path = cur_type, cur_ss, fpath
                k.start = file_base + synth + index1
                k.offset = index1 - k.start
                k.pregap = (index1 - index0 if index0 is not None else 0) + pending_pregap
                pending_pregap = 0
                if prev_in_file is not None:
                    p = tracks[prev_in_file]
                    bound = index0 if index0 is not None else index1
                    p_in1 = p.start + p.offset
                    p.end = p.start + (bound - p_in1 if bound > p_in1 else 0)
                prev_in_file = len(tracks)
                tracks.append(k)
    close_file()
    if not tracks:
        sys.exit("no tracks found in " + cue_path)
    return tracks


def probe_raw(path):
    """Port of Main's mount_raw(): one data track in a .bin/.img without a .cue."""
    size = os.path.getsize(path)
    cands = [(2048, 0, T_MODE1), (2352, 16, T_MODE1), (2336, 8, T_MODE2), (2352, 24, T_MODE2)]
    found = None
    with open(path, "rb") as fh:
        for ss, off, typ in cands:
            fh.seek(16 * ss + off)
            pvd = fh.read(8)
            if (len(pvd) == 8 and pvd[0] == 1 and pvd[1:6] == b"CD001") or pvd[:6] == b"\x01CDROM":
                found = (ss, typ)
                break
        if found is None:
            fh.seek(0)
            sync = b"\x00" + b"\xff" * 10 + b"\x00"
            found = (2352, T_MODE1) if fh.read(12) == sync else (2048, T_MODE1)
    k = Track()
    k.ss, k.type, k.path = found[0], found[1], path
    k.start, k.offset = 0, 0
    k.end = size // k.ss
    return [k]


def build(tracks, out_path):
    leadout = tracks[-1].end
    data_trk = next((i for i, t in enumerate(tracks) if t.type != T_AUDIO), None)
    audio = [t for t in tracks if t.type == T_AUDIO and t.end > t.start]

    if data_trk is not None:
        dt = tracks[data_trk]
        data_sectors = dt.end - dt.start
        data_len = data_sectors * 2048
        cap_blocks = data_sectors * 4
    else:
        dt = None
        data_sectors = 0
        data_len = 0
        cap_blocks = leadout * 4   # audio-only disc: capacity must not be 0
    if audio:
        audio_lba0 = min(t.start for t in audio)
        audio_frames = max(t.end for t in audio) - audio_lba0
    else:
        audio_lba0, audio_frames = 0, 0

    data_off = ALIGN
    audio_off = data_off + (data_len + ALIGN - 1) // ALIGN * ALIGN
    total = audio_off + audio_frames * 2352
    if total >= 1 << 32:
        sys.exit("the image would be %d bytes; the Game Bub's FAT32 limit is 4 GiB" % total)

    blob = bytearray(1024)
    blob[0:4] = b"MCDA"
    blob[4] = 1          # what Main writes for the MacLC (not the "optimized" cores)
    blob[5] = 1
    blob[6] = len(tracks)
    blob[7] = (data_trk + 1) if data_trk is not None else 0
    struct.pack_into("<I", blob, 8, leadout)
    for i, t in enumerate(tracks):
        e = 16 + 8 * i
        blob[e] = 0x10 if t.type == T_AUDIO else 0x14
        struct.pack_into("<I", blob, e + 2, t.start)
        struct.pack_into("<H", blob, e + 6, min(t.pregap, 0xFFFF))
    blob[992:996] = b"GBCD"
    struct.pack_into("<7I", blob, 996, 1, data_off, data_len, cap_blocks,
                     audio_off, audio_lba0, audio_frames)

    handles = {}

    def src(path):
        if path not in handles:
            handles[path] = open(path, "rb")
        return handles[path]

    with open(out_path, "wb") as out:
        out.write(blob)
        out.write(bytes(data_off - len(blob)))
        if dt is not None:
            uoff = user_data_offset(dt)
            fh = src(dt.path)
            for lba in range(dt.start, dt.end):
                fh.seek((lba + dt.offset) * dt.ss + uoff)
                sec = fh.read(2048)
                out.write(sec + bytes(2048 - len(sec)))
        out.write(bytes(audio_off - data_off - data_len))
        zero = bytes(2352)
        for lba in range(audio_lba0, audio_lba0 + audio_frames):
            t = next((t for t in audio if t.start <= lba < t.end), None)
            if t is None:
                out.write(zero)
                continue
            fh = src(t.path)
            fh.seek((lba + t.offset) * 2352)
            fr = fh.read(2352)
            out.write(fr + bytes(2352 - len(fr)))
    for fh in handles.values():
        fh.close()

    print("%s: %d track(s), lead-out %d" % (out_path, len(tracks), leadout))
    for i, t in enumerate(tracks):
        print("  track %2d %s  start %6d  end %6d  pregap %d" % (
            i + 1, "audio" if t.type == T_AUDIO else "data ", t.start, t.end, t.pregap))
    print("  data: %d sectors   audio: %d frames from LBA %d" % (data_sectors, audio_frames, audio_lba0))


def main():
    ap = argparse.ArgumentParser(description="Convert a .cue/.bin CD image into one .mcd file "
                                             "for the Game Bub Mac LC core.")
    ap.add_argument("image", help=".cue sheet, or a raw .bin/.img without one")
    ap.add_argument("-o", "--output", help="output file (default: the input name with .mcd)")
    args = ap.parse_args()

    ext = os.path.splitext(args.image)[1].lower()
    if ext == ".cue":
        tracks = parse_cue(args.image)
    else:
        tracks = probe_raw(args.image)
        if tracks[0].ss == 2048:
            print("%s is already a plain 2048-byte image: select it on the Game Bub as it is."
                  % args.image)
            return
    out = args.output or os.path.splitext(args.image)[0] + ".mcd"
    build(tracks, out)


if __name__ == "__main__":
    main()
