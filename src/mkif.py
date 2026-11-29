#!/usr/bin/env python3
"""Make a test IF signal for the IC-R30 DSP (the two McBSP chains, 76.8kHz, 12-bit offset binary, pairs of uint16 LE).
Usage: mkif.py out.bin seconds IF_Hz [mode=fm|am|cw] [modulation_Hz=1000] [deviation/depth=3000]
"""
import sys
import numpy as np

FS = 76800


def main():
    out, secs, fif = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    mode = sys.argv[4] if len(sys.argv) > 4 else "fm"
    fm = float(sys.argv[5]) if len(sys.argv) > 5 else 1000.0
    dev = float(sys.argv[6]) if len(sys.argv) > 6 else 3000.0
    t = np.arange(int(FS * secs)) / FS
    if mode == "fm":
        phase = 2 * np.pi * fif * t + (dev / fm) * np.sin(2 * np.pi * fm * t)
        x = np.cos(phase)
    elif mode == "am":
        x = (1 + 0.8 * np.sin(2 * np.pi * fm * t)) * np.cos(2 * np.pi * fif * t) / 1.8
    else:
        x = np.cos(2 * np.pi * (fif + fm) * t)
    s = np.clip(np.round(2048 + 600 * x), 0, 4095).astype(np.uint16)
    pair = np.stack([s, s], axis=1)   # the same signal on both chains
    pair.astype("<u2").tofile(out)


if __name__ == "__main__":
    main()
