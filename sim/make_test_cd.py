#!/usr/bin/env python3
"""make_test_cd.py <dir> - a synthetic mixed-mode CD for sim/tb_blockdev.sv.

Writes <dir>/testcd.cue + testcd.bin:
  track 1  MODE1/2352  disc LBA   0..299
  track 2  AUDIO       INDEX 00 at 300 (150-frame pregap), INDEX 01 at 450
  track 3  AUDIO       INDEX 01 at 600, to 699
Every byte is a function of its disc LBA and position, mirrored by
cd_data_byte()/cd_audio_byte() in tb_blockdev.sv. The pregap frames
300..449 hold audio-pattern bytes too; the converter must serve them as
silence, like MiSTer's Main.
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
    with open(os.path.join(d, "testcd.cue"), "w") as f:
        f.write('FILE "testcd.bin" BINARY\n'
                '  TRACK 01 MODE1/2352\n'
                '    INDEX 01 00:00:00\n'
                '  TRACK 02 AUDIO\n'
                '    INDEX 00 00:04:00\n'
                '    INDEX 01 00:06:00\n'
                '  TRACK 03 AUDIO\n'
                '    INDEX 01 00:08:00\n')


if __name__ == "__main__":
    main()
