#!/usr/bin/env python3
"""Make an IQ recording (WAV, int16, 2ch) for testing the SDR input. The center frequency goes into the file name (..._<Hz>Hz.wav).
Usage: mkiq.py output_dir center_MHz seconds [signal ...]   The environment variable IQ_RATE sets the rate (default 240000)
signal: MHz[:kind[:dB[:tone_Hz]]]. kind is cw (unmodulated, default) / fm (1kHz, deviation +/-3.5kHz) / wfm (1kHz, deviation +/-22.5kHz) / am (1kHz, 50% depth).
      dB is the level relative to the default amplitude (0.2). tone_Hz is a CTCSS tone added to fm (deviation +/-0.6kHz);
      D plus 3 octal digits (e.g. D023) gives DCS (134.4bit/s, deviation +/-0.7kHz; the code word is built as in tone_test.py of the DJ-X100 emulator)
Examples:
    mkiq.py run 1304.8 10 1304.901          -> run/test_1304800000Hz.wav (an unmodulated carrier at 1304.901MHz)
    mkiq.py run 145.0 10 145.1:fm 144.8:am:-10
"""
import os
import sys
import wave

import numpy as np

FS = int(os.environ.get("IQ_RATE", "240000"))


# Parity check matrix of the Golay(23,12) code of DCS (stock/tone_test.py of the DJ-X100 emulator)
DCS_H = [0x00149F, 0x00293E, 0x0046E3, 0x008DC6, 0x010F13, 0x020AB9, 0x0401ED, 0x0803DA, 0x1007B4, 0x200F68, 0x400A4F]


def dcs_nrz(code, t):
    """Sequence of +/-1 that repeats the DCS code word (bits 8..0 = code, 11..9 = 100, 22..12 = parity) LSB first at 134.4bit/s (smoothed at 300Hz)"""
    d = 0x800 | code
    w = next(d | (p << 12) for p in range(2048) if not any(bin((d | (p << 12)) & r).count("1") & 1 for r in DCS_H))
    bits = np.array([(w >> i) & 1 for i in range(23)]) * 2 - 1.0
    x = bits[(t * 134.4).astype(int) % 23]
    k = 1 - np.exp(-2 * np.pi * 300 / FS)
    y = np.empty_like(x)
    acc = 0.0
    for i, v in enumerate(x):
        acc += (v - acc) * k
        y[i] = acc
    return y


def main():
    outdir, center, secs = sys.argv[1], float(sys.argv[2]) * 1e6, float(sys.argv[3])
    sigs = []
    for a in sys.argv[4:]:
        f = a.split(":")
        sigs.append((float(f[0]) * 1e6, f[1] if len(f) > 1 else "cw", float(f[2]) if len(f) > 2 and f[2] else 0.0,
                     f[3] if len(f) > 3 else ""))
    n = int(FS * secs)
    t = np.arange(n) / FS
    rng = np.random.default_rng(1)
    x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.003   # noise
    for f, kind, db, ctcss in sigs:
        amp = 0.2 * 10 ** (db / 20)
        ph = 2 * np.pi * (f - center) * t
        if kind == "fm":
            ph += 3500 / 1000 * np.sin(2 * np.pi * 1000 * t)   # modulation index = deviation / modulating frequency
            if ctcss.startswith("D"):
                ph += 2 * np.pi * np.cumsum(700 * dcs_nrz(int(ctcss[1:], 8), t)) / FS
            elif ctcss:
                ph += 600 / float(ctcss) * np.sin(2 * np.pi * float(ctcss) * t)
            x += amp * np.exp(1j * ph)
        elif kind == "wfm":
            ph += 22500 / 1000 * np.sin(2 * np.pi * 1000 * t)   # deviation +/-22.5kHz (30% of the maximum deviation of 75kHz)
            x += amp * np.exp(1j * ph)
        elif kind == "am":
            x += amp * (1 + 0.5 * np.sin(2 * np.pi * 1000 * t)) * np.exp(1j * ph)
        else:
            x += amp * np.exp(1j * ph)
    iq = np.empty(2 * n, dtype="<i2")
    iq[0::2] = np.clip(np.round(x.real * 32767), -32768, 32767)
    iq[1::2] = np.clip(np.round(x.imag * 32767), -32768, 32767)
    path = os.path.join(outdir, "test_%dHz.wav" % int(round(center)))
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(iq.tobytes())
    print(path)


if __name__ == "__main__":
    main()
