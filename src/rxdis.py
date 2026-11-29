#!/usr/bin/env python3
"""Disassemble an IC-R30 image in BE mode (the bytes are swapped in groups of 4 before being passed to objdump).
Usage: rxdis.py image.bin ADDR [bytes before/after=0x20] ...
"""
import os
import subprocess
import sys
import tempfile

OBJDUMP = os.path.expanduser("~/opt/rx-binutils/bin/rx-elf-objdump")
BASE = 0xFFE00000


def swapped(path):
    out = path + ".sw"
    if not os.path.exists(out) or os.path.getmtime(out) < os.path.getmtime(path):
        d = open(path, "rb").read()
        sw = bytearray(len(d))
        for i in range(0, len(d) - 3, 4):
            sw[i:i + 4] = d[i:i + 4][::-1]
        open(out, "wb").write(sw)
    return out


def main():
    img = swapped(sys.argv[1])
    args = sys.argv[2:]
    span = 0x20
    for a in args:
        if a.startswith("+"):
            span = int(a[1:], 0)
            continue
        addr = int(a, 16)
        print(f"== {addr:08x}")
        r = subprocess.run([OBJDUMP, "-D", "-b", "binary", "-m", "rx",
                            f"--adjust-vma={BASE:#x}",
                            f"--start-address={addr - span:#x}",
                            f"--stop-address={addr + span:#x}", img],
                           capture_output=True, text=True)
        for line in r.stdout.splitlines()[7:]:
            print(line[:90])


if __name__ == "__main__":
    main()
