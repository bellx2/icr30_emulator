#!/usr/bin/env python3
"""Make a D-STAR test IQ recording (int16 WAV, 240kS/s, center frequency in the file name).
The content of the signal (header: MY JA1EMU / UR CQCQCQ, voice frames, end pattern) is made by siggen.py (taken from the
DJ-X100 emulator); this script only FM-modulates it into IQ.
Usage: uv run --with numpy --with scipy python src/mkdstar.py output_dir center_MHz signal_MHz [voiced|silence] [dB] [interleave 0|1]
  interleave 1 (default) = the coded bits are sent 24 bits apart. The IC-R30 DSP undoes this order (it advances the byte position by 3
  for each bit; this is also the one the DJ-X100 firmware accepted). 0 = the other variant of siggen (28 bits apart), with which the header CRC does not match on the IC-R30
  Environment variable PREAMBLE=bits (default 640 = about 133ms. With siggen's default of 128, the header has gone by before the squelch
  opens and the CPU enables D-STAR reception in the DSP)
"""
import os
import sys
import wave

import numpy as np

import siggen as G

FS = 240000


def main():
    outdir, center, freq = sys.argv[1], float(sys.argv[2]) * 1e6, float(sys.argv[3]) * 1e6
    kind = sys.argv[4] if len(sys.argv) > 4 else "voiced"
    db = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
    variant = int(sys.argv[6]) if len(sys.argv) > 6 else 1
    voice = list(G.DSTAR_SILENCE)
    if kind == "voiced":   # voiced frame (b0 = 60, gain 50, all bands voiced: V/UV 15; same as digital_test.py of the DJ-X100 emulator)
        for bits, pos in ((60, [0, 1, 2, 3, 4, 5, 48]), (50, [6, 7, 8, 9, 42, 43]), (15, [38, 39, 40, 41])):
            for i, p in enumerate(pos):
                voice[p] = (bits >> (len(pos) - 1 - i)) & 1
    # dstar_tx with a longer preamble (only the repeat count of 1010.. in the siggen function is changed)
    import inspect
    pre = int(os.environ.get("PREAMBLE", "640"))
    ns = dict(G.__dict__)
    exec(inspect.getsource(G.dstar_tx).replace("[1, 0] * 64", "[1, 0] * %d" % (pre // 2)), ns)
    call = ns["dstar_tx"](variant, frames=120, voice=G.dstar_voice_frame(voice))
    dev = np.concatenate([np.zeros(int(1.0 * G.FS)), call, np.zeros(int(1.0 * G.FS))])   # deviation at 72kS/s (Hz)
    n = int(len(dev) * FS / G.FS)
    t = np.arange(n) / FS
    dev = np.interp(t, np.arange(len(dev)) / G.FS, dev)
    ph = 2 * np.pi * (np.cumsum(dev) / FS + (freq - center) * t)
    rng = np.random.default_rng(1)
    # the carrier is on only during the call (noise only before and after; with an unmodulated carrier the detector output is constant and the DSP's sync correlation gives false matches)
    env = ((t >= 1.0) & (t < 1.0 + len(call) / G.FS)).astype(float)
    x = 0.2 * 10 ** (db / 20) * env * np.exp(1j * ph) + (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.003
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
