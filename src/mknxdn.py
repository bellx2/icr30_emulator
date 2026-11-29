#!/usr/bin/env python3
"""Make an NXDN-style 4FSK test signal (IQ recording, int16 WAV). It only repeats 192-symbol frames made of the frame sync word CDF59
(10 symbols) followed by random data; frame contents such as LICH and SACCH are not generated (it is for checking whether the DSP acquires sync).
The 4FSK modulation uses fsk4 of siggen.py (taken from the DJ-X100 emulator).
Usage: mknxdn.py output_dir center_MHz freq_MHz [symbols/s=2400] [outer deviation Hz=1050] [start s=17]
  At 2400 symbols/s and +/-1050Hz (equivalent to NXDN 4800bps), DCR (receive mode 14, DSP mode 6) acquires sync
  (the results are under "Limitations" in docs/internals.md).
"""
import os
import sys
import wave

import numpy as np

import siggen as G

FS = 240000
FSW = 0xCDF59      # frame sync word (20 bits = 10 symbols)
FRAME = 192        # symbols in an 80ms frame (at 2400 symbols/s)


def main():
    outdir, center, freq = sys.argv[1], float(sys.argv[2]) * 1e6, float(sys.argv[3]) * 1e6
    rate = float(sys.argv[4]) if len(sys.argv) > 4 else 2400.0
    dev = float(sys.argv[5]) if len(sys.argv) > 5 else 1050.0
    lead = float(sys.argv[6]) if len(sys.argv) > 6 else 17.0
    rng = np.random.default_rng(2)
    sync = [(FSW >> (18 - 2 * i)) & 3 for i in range(10)]
    dib = []
    for _ in range(int(8 * rate / FRAME)):          # about 8 seconds
        dib += sync + list(rng.integers(0, 4, FRAME - len(sync)))
    d = G.fsk4(dib, rate, dev, fs=G.FS)              # deviation at 72kS/s (Hz)
    d = np.concatenate([np.zeros(int(lead * G.FS)), d, np.zeros(G.FS)])
    n = int(len(d) * FS / G.FS)
    t = np.arange(n) / FS
    d = np.interp(t, np.arange(len(d)) / G.FS, d)
    ph = 2 * np.pi * (np.cumsum(d) / FS + (freq - center) * t)
    # the carrier is on only while transmitting (noise only before and after)
    env = ((t >= lead) & (t < lead + len(dib) / rate)).astype(float)
    x = 0.2 * env * np.exp(1j * ph) + (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.003
    iq = np.empty(2 * n, dtype="<i2")
    iq[0::2] = np.clip(np.round(x.real * 32767), -32768, 32767)
    iq[1::2] = np.clip(np.round(x.imag * 32767), -32768, 32767)
    os.makedirs(outdir, exist_ok=True)
    path = os.path.join(outdir, "test_%dHz.wav" % int(round(center)))
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(iq.tobytes())
    print(path, "%.1f s" % (n / FS))


if __name__ == "__main__":
    main()
