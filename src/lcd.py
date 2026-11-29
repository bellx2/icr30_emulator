#!/usr/bin/env python3
"""Convert the LCD frame buffer (0x3D2F9, 5120B) in an rxemu RAM dump into a PNG.
Layout: 40 byte rows x 128 bytes, 1 byte = 4 pixels (2bpp, upper bits first); the display is 128 wide x 160 high.
Usage: lcd.py ram.bin out.png [scale=3]
"""
import struct
import sys
import zlib

FB, W, H = 0x3D2F9, 128, 160


def pixel(fb, x, y):
    c, p = divmod(y, 4)
    return (fb[c * 128 + x] >> (6 - 2 * p)) & 3


def main():
    ram = open(sys.argv[1], "rb").read()
    fb = ram[FB:FB + 5120]
    s = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    shade = [255, 170, 85, 0]
    rows = b""
    for y in range(H * s):
        row = bytearray([0])
        for x in range(W * s):
            row.append(shade[pixel(fb, x // s, y // s)])
        rows += bytes(row)

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)

    open(sys.argv[2], "wb").write(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", W * s, H * s, 8, 0, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(rows))
        + chunk(b"IEND", b""))


if __name__ == "__main__":
    main()
