#!/usr/bin/env python3
"""Make an EEPROM image (256KB) containing the markers needed to boot in normal mode.
At boot the firmware checks the following, and boots into adjustment mode (treating the EEPROM as uninitialized) if any of them differs:
  0x1FE80 = 0x02, 0x1FEB0 = "IcomCloneFormat3", 0x3ED97 = 'E', 0x3EDC0 = version block (64 bytes at ROM 0xFFE02E37)
Usage: mkee.py CPU_image(2MiB) output [source EEPROM]
"""
import sys

ROM_BASE = 0xFFE00000


def main():
    img = open(sys.argv[1], "rb").read()
    ee = bytearray(b"\xff" * 0x40000)
    if len(sys.argv) > 3:
        src = open(sys.argv[3], "rb").read()
        ee[:len(src)] = src[:0x40000]
    ee[0x1FE80] = 0x02
    ee[0x1FEB0:0x1FEC0] = b"IcomCloneFormat3"
    ee[0x3ED97] = 0x45
    o = 0xFFE02E37 - ROM_BASE
    ee[0x3EDC0:0x3EE00] = img[o:o + 64]
    open(sys.argv[2], "wb").write(ee)
    print("wrote", sys.argv[2])


if __name__ == "__main__":
    main()
