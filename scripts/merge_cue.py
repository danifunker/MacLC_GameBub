#!/usr/bin/env python3
"""merge_cue.py - turn a multi-.bin CD image into one .cue + one .bin.

The Game Bub Mac LC core reads a .cue sheet and ONE .bin with the same name
(for "Game.cue", "Game.bin" in the same folder). Many rips, e.g. Redump
sets, keep each track in its own file:

    Game.cue
    Game (Track 1).bin
    Game (Track 2).bin
    ...

Run this once on a computer to join them:

    python3 merge_cue.py "Game.cue"                 -> "Game (merged).cue/.bin"
    python3 merge_cue.py "Game.cue" -o "Game2.cue"  -> "Game2.cue/.bin"

The new .cue keeps every line of the old one (REM, TITLE, PREGAP, ...): the
FILE lines become one, and the INDEX times of each later file are moved by
the length of the files before it. It also fixes a single-file cue whose
.bin has a different name. Every track must use the same sector size (2352
for a disc with audio tracks).
"""

import argparse
import os
import re
import sys

SECTOR = {"AUDIO": 2352, "MODE1/2352": 2352, "MODE2/2352": 2352,
          "MODE1/2048": 2048, "MODE2/2336": 2336, "CDG": 2448}


def msf(text):
    m, s, f = (int(x) for x in text.split(":"))
    return (m * 60 + s) * 75 + f


def to_msf(frames):
    return "%02d:%02d:%02d" % (frames // 4500, frames // 75 % 60, frames % 75)


def main():
    ap = argparse.ArgumentParser(description="Join a multi-file .cue/.bin CD image into one .cue "
                                             "and one .bin for the Game Bub Mac LC core.")
    ap.add_argument("cue", help="the .cue sheet")
    ap.add_argument("-o", "--output", help="the new .cue (its .bin gets the same name); "
                                           "default: '<name> (merged).cue'")
    args = ap.parse_args()

    cue_dir = os.path.dirname(os.path.abspath(args.cue))
    out_cue = args.output or os.path.splitext(args.cue)[0] + " (merged).cue"
    out_bin = os.path.splitext(out_cue)[0] + ".bin"
    with open(args.cue, "r", encoding="utf-8-sig", errors="replace") as fh:
        lines = fh.read().splitlines()

    files = []          # (path, size)
    sizes = set()
    out = []
    base = 0            # frames of the files before the current one
    for raw in lines:
        line = raw.strip()
        word = line.split(" ", 1)[0].upper() if line else ""
        if word == "FILE":
            m = re.match(r'FILE\s+"([^"]+)"\s+(\S+)', line, re.I) or re.match(r'FILE\s+(\S+)\s+(\S+)', line, re.I)
            if not m or m.group(2).upper() != "BINARY":
                sys.exit("only BINARY files can be joined: " + line)
            path = os.path.join(cue_dir, m.group(1))
            if not os.path.isfile(path):
                sys.exit("the .cue names a file that is not there: " + path)
            if files:
                ss = max(sizes) if sizes else 2352
                if files[-1][1] % ss:
                    sys.exit("%s is not a whole number of %d-byte sectors" % (files[-1][0], ss))
                base += files[-1][1] // ss
            else:
                out.append('FILE "%s" BINARY' % os.path.basename(out_bin))
            files.append((path, os.path.getsize(path)))
            continue
        if word == "TRACK":
            kind = line.split()[-1].upper()
            if kind not in SECTOR:
                sys.exit("unknown track type: " + line)
            sizes.add(SECTOR[kind])
            if len(sizes) > 1:
                sys.exit("the tracks use different sector sizes; one .bin cannot hold them")
        if word == "INDEX" and base:
            parts = line.split()
            indent = raw[:len(raw) - len(raw.lstrip())]
            out.append("%sINDEX %s %s" % (indent, parts[1], to_msf(msf(parts[2]) + base)))
            continue
        out.append(raw)
    if not files:
        sys.exit("no FILE lines in " + args.cue)
    if os.path.abspath(out_bin) in (os.path.abspath(p) for p, _ in files):
        sys.exit("the output would overwrite an input file; choose another name with -o")

    with open(out_bin, "wb") as dst:
        for path, _ in files:
            with open(path, "rb") as src:
                while True:
                    chunk = src.read(1 << 20)
                    if not chunk:
                        break
                    dst.write(chunk)
    with open(out_cue, "w", newline="\r\n") as fh:
        fh.write("\n".join(out) + "\n")
    print("%s + %s: %d file(s) joined" % (out_cue, out_bin, len(files)))


if __name__ == "__main__":
    main()
