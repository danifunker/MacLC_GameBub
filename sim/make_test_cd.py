#!/usr/bin/env python3
"""make_test_cd.py <dir> - a synthetic mixed-mode CD for sim/tb_blockdev.sv.

Writes <dir>/testcd.cue + testcd.bin, and rawcd.bin (the same .bin with no
.cue next to it):
  track 1  MODE1/2352  file frames   0..299               disc LBA   0..299
  track 2  AUDIO       INDEX 00 at 300, INDEX 01 at 450   disc 450..599
  track 3  AUDIO       PREGAP 00:02:00, INDEX 01 at 600   disc 750..849
Every byte is a function of its file frame and position, mirrored by
cd_data_byte()/cd_audio_byte() in tb_blockdev.sv. The INDEX 00 frames
300..449 hold audio-pattern bytes too; the core must serve them as silence,
like MiSTer's Main. The cue is written the way real ones come: a UTF-8
byte-order mark, CRLF line ends, REM and TITLE lines, a lower-case line, and
no line end after the last line (its length is not a multiple of 4).
"""
import os
import sys


def data_byte(lba, i):
    return ((lba * 7 + i * 13 + (i >> 8)) & 0xFF) ^ 0x5A


def audio_byte(lba, i):
    return (lba * 11 + i * 3 + (i >> 7)) & 0xFF


def main():
    d = sys.argv[1]
    os.makedirs(d, exist_ok=True)
    sync = b"\x00" + b"\xff" * 10 + b"\x00"
    with open(os.path.join(d, "testcd.bin"), "wb") as f:
        for lba in range(700):
            if lba < 300:
                a = lba + 150
                hdr = bytes([a // 4500, a // 75 % 60, a % 75, 1])
                user = bytes(data_byte(lba, i) for i in range(2048))
                f.write(sync + hdr + user + bytes(288))
            else:
                f.write(bytes(audio_byte(lba, i) for i in range(2352)))
    with open(os.path.join(d, "testcd.bin"), "rb") as f, open(os.path.join(d, "rawcd.bin"), "wb") as g:
        g.write(f.read())
    lines = ['REM GENRE "Test"',
             'REM COMMENT "sim/make_test_cd.py"',
             'TITLE "Game Bub test disc"',
             'FILE "testcd.bin" BINARY',
             '  TRACK 01 MODE1/2352',
             '    INDEX 01 00:00:00',
             '  TRACK 02 AUDIO',
             '    TITLE "Track two"',
             '    INDEX 00 00:04:00',
             '    INDEX 01 00:06:00',
             '  track 03 audio',
             '    PREGAP 00:02:00',
             '    INDEX 01 00:08:00']
    text = b"\xef\xbb\xbf" + "\r\n".join(lines).encode()
    while len(text) % 4 != 3:
        lines[0] += " "
        text = b"\xef\xbb\xbf" + "\r\n".join(lines).encode()
    with open(os.path.join(d, "testcd.cue"), "wb") as f:
        f.write(text)


if __name__ == "__main__":
    main()
