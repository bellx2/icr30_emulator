#!/usr/bin/env python3
"""Automated tests of the receive path (prints PASS / FAIL). The counterpart of rf_test.py in the DJ-X100 emulator.
Usage: uv run --with numpy python src/rf_test.py [work directory=run/rftest]
Requires: rxemu, run/r113.bin, run/dsp/R30E113_dsp.bin and its .dis.
The EEPROM is made in the work directory with mkee.py and booted once so that the all-reset is done (ee_base.bin;
run/ee_normal.bin is not used, because the firmware writes settings back to it whenever the radio is run by hand).

Tests (run in parallel):
  fm   boot on 145.000 -> no signal, the squelch closes and the audio is silent -> dial +5 to 145.100 (FM 1kHz) -> the squelch opens, 1kHz, the S-meter moves
  weak the same steps with a weak signal (SNR about 7dB) -> the squelch opens
  am   dial -10 to 144.800, mode AM -> 1kHz
  usb  dial +5 to 145.100, mode USB, an unmodulated carrier at 145.101MHz -> 1kHz
  wfm  dial +5 to 145.100, mode WFM, 1kHz with +/-22.5kHz deviation -> 1kHz (low harmonics)
  dv   dial +5 to 145.100, MODE -> dial to D-STAR -> MODE, a D-STAR signal (mkdstar.py) -> the DSP returns the voice frame replies and
       the header (MY JA1EMU / UR CQCQCQ), and the CPU receives those callsigns. Decoded voice comes out only during a call,
       at the pitch of the voiced frames (169.0 Hz)
  civ  read the frequency over CI-V (destination 0x9C), set 143.500MHz / AM (acknowledged with FB) and read it back
  tsql dial +5 to 145.100, tone squelch over CI-V (16 43 01, default 88.5Hz) -> opens with an 88.5Hz tone and stays closed with 100Hz
  dtcs likewise DTCS 023 normal over CI-V (1B 02 00 00 23, 16 4B 01) -> opens with DCS 023 and stays closed with 025
       (the CPU decides by reading the low band of the FM detector output through the A/D AN000 on every TPU3 interrupt)
"""
import os
import subprocess
import sys
import wave
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)   # repository root: rxemu and run/ live here
STEP_MS = 4 / 120000          # time of one instruction (ms) at CPI=4 and ICLK 120MHz


def iq(outdir, *sigs):
    """Make an IQ recording centered on 145.0MHz with mkiq.py"""
    os.makedirs(outdir, exist_ok=True)
    path = os.path.join(outdir, "test_145000000Hz.wav")
    if not os.path.exists(path):
        subprocess.run([sys.executable, os.path.join(HERE, "mkiq.py"), outdir, "145.0", "10", *sigs],
                       check=True, stdout=subprocess.DEVNULL)
    return path


def rxemu_cmd(ms, ee, *opts):
    return [os.path.join(ROOT, "rxemu"), "-n", str(int(ms / STEP_MS)), "-l", "/dev/null", "-E", ee, *opts,
            "-S", os.path.join(ROOT, "run/dsp/R30E113_dsp.bin"), "-L", os.path.join(ROOT, "run/dsp/R30E113_dsp_r.dis"),
            os.path.join(ROOT, "run/r113.bin")]


def base_ee(work):
    """Boot once with a fresh EEPROM (the first boot does an all-reset, with a beep at about 9.5 s) and use what is written back at exit as the starting point of the tests"""
    path = os.path.join(work, "ee_base.bin")
    if not os.path.exists(path):
        tmp = path + ".tmp"
        subprocess.run([sys.executable, os.path.join(HERE, "mkee.py"), os.path.join(ROOT, "run/r113.bin"), tmp],
                       check=True, stdout=subprocess.DEVNULL)
        subprocess.run(rxemu_cmd(12000, tmp), env=dict(os.environ, CPI="4", KEYS="0:pwr:3000"), check=True,
                       capture_output=True)
        os.replace(tmp, path)
    return path


def run(work, name, iqpath, enc, poke=None, ms=16000, keys=None, extra=None):
    """Run rxemu and return the RAM at exit, the audio and stderr"""
    ee = os.path.join(work, name + "_ee.bin")
    with open(os.path.join(work, "ee_base.bin"), "rb") as f, open(ee, "wb") as g:
        g.write(f.read())
    env = dict(os.environ, CPI="4", KEYS=keys or "0:pwr:3000", ENC=enc, DSP_WAV=os.path.join(work, name + ".wav"),
               DSP_SPILOG=os.path.join(work, name + "_spi.log"))
    if poke:
        env["POKE"] = poke
    env.update(extra or {})
    ram = os.path.join(work, name + "_ram.bin")
    p = subprocess.run(rxemu_cmd(ms, ee, "-D", ram, "-R", iqpath), env=env, capture_output=True, text=True)
    with open(os.path.join(work, name + ".log"), "w") as f:
        f.write(p.stderr)
    with open(ram, "rb") as f:
        r = f.read()
    with wave.open(os.path.join(work, name + ".wav")) as w:
        a = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(float)
    return r, a, p.stderr


def tone(a, t0, t1):
    """RMS of the audio from t0 to t1 seconds and the frequency of its strongest component"""
    seg = a[int(t0 * 48000):int(t1 * 48000)]
    if len(seg) < 4800:
        return 0.0, 0.0
    f = np.abs(np.fft.rfft(seg * np.hanning(len(seg))))
    return float(np.sqrt(np.mean(seg ** 2))), float(np.fft.rfftfreq(len(seg), 1 / 48000)[np.argmax(f)])


def level(log):
    """dBm and SNR of chain 0 from the SDR report on stderr"""
    for line in log.splitlines():
        if line.startswith("SDR: chain 0 level"):
            f = line.split()
            return float(f[4]), float(f[7])
    return None, None


def smeter(ram):
    """S-meter of chain 0 (the RSSI converted with the calibration values, RAM 0x10EE5)"""
    return ram[0x10EE5]


results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name:28s} {detail}")


def main():
    work = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "run", "rftest"))
    os.makedirs(work, exist_ok=True)
    strong = iq(os.path.join(work, "iq_strong"), "145.1:fm", "144.8:am:-10")
    weak = iq(os.path.join(work, "iq_weak"), "145.1:fm:-45")
    cw = iq(os.path.join(work, "iq_cw"), "145.101")
    wfm = iq(os.path.join(work, "iq_wfm"), "145.1:wfm")
    base_ee(work)
    tiq = {k: iq(os.path.join(work, "iq_" + k), "145.1:fm:0:" + k) for k in ("88.5", "100.0", "D023", "D025")}
    dv_dir = os.path.join(work, "iq_dstar")
    dv = os.path.join(dv_dir, "test_145000000Hz.wav")
    if not os.path.exists(dv):
        subprocess.run(["uv", "run", "--quiet", "--with", "numpy", "--with", "scipy", "python",
                        os.path.join(HERE, "mkdstar.py"), dv_dir, "145.0", "145.1"], check=True, stdout=subprocess.DEVNULL)
    jobs = {
        "fm": (strong, "11000:5", None, 16000),
        "weak": (weak, "11000:5", None, 16000),
        "am": (strong, "11000:-10", "300000000:15528:03", 17000),
        "usb": (cw, "11000:5", "300000000:15528:06", 17000),
        "wfm": (wfm, "11000:5", "300000000:15528:02", 17000),
        # 15.5 s, when it switches to D-STAR, is in the middle of a call. The header is received in the next call (from about 19.8 s)
        "dv": (dv, "11000:5,14000:-6", None, 21000, "0:pwr:3000,13000:k4c:150,15500:k4c:150"),
        "civ": (strong, "0:0", None, 15000, None, {"INJECT": ",".join(
            "%d:11711:36c:4db1a:%s" % (t, h) for t, h in ((10000, "FEFE9CE003FD"), (11000, "FEFE9CE0050000504301FD"),
                                                       (12000, "FEFE9CE0060201FD"), (13000, "FEFE9CE003FD"),
                                                       (13500, "FEFE9CE004FD")))}),
    }
    tsql = ",".join("%d:11711:36c:4db1a:%s" % (t, h) for t, h in ((12000, "FEFE9CE0164301FD"),))
    dtcs = ",".join("%d:11711:36c:4db1a:%s" % (t, h) for t, h in ((12000, "FEFE9CE01B02000023FD"),
                                                               (12300, "FEFE9CE0164B01FD")))
    for k, inj in (("88.5", tsql), ("100.0", tsql), ("D023", dtcs), ("D025", dtcs)):
        jobs["tone_" + k] = (tiq[k], "11000:5", None, 16000, None, {"INJECT": inj})
    with ThreadPoolExecutor(len(jobs)) as ex:
        fut = {k: ex.submit(run, work, k, *v) for k, v in jobs.items()}
        res = {k: f.result() for k, f in fut.items()}

    ram, a, log = res["fm"]
    freq = int.from_bytes(ram[0x5523C:0x55240], "big")
    check("fm: dial +5 -> 145.100", freq == 145100000, f"{freq / 1e6:.3f} MHz")
    r0, _ = tone(a, 8.0, 10.5)
    check("fm: silent without a signal", r0 < 20, f"RMS {r0:.0f}")
    r1, f1 = tone(a, 13.0, 15.5)
    check("fm: 1kHz with a signal", r1 > 200 and abs(f1 - 1000) < 20, f"RMS {r1:.0f}  {f1:.0f} Hz")
    dbm, snr = level(log)
    check("fm: S-meter", smeter(ram) >= 0xC0, f"{dbm} dBm  SNR {snr} dB  value 0x{smeter(ram):02X}")

    ram, a, log = res["weak"]
    r1, _ = tone(a, 13.0, 15.5)
    dbm, snr = level(log)
    check("weak: squelch opens", r1 > 50, f"RMS {r1:.0f}  {dbm} dBm  SNR {snr} dB  value 0x{smeter(ram):02X}")

    ram, a, log = res["am"]
    r1, f1 = tone(a, 14.0, 16.5)
    check("am: 1kHz on 144.800 AM", r1 > 100 and abs(f1 - 1000) < 20, f"RMS {r1:.0f}  {f1:.0f} Hz")

    ram, a, log = res["usb"]
    r1, f1 = tone(a, 14.0, 16.5)
    check("usb: 1kHz on 145.100 USB", r1 > 50 and abs(f1 - 1000) < 20, f"RMS {r1:.0f}  {f1:.0f} Hz")

    ram, a, log = res["wfm"]
    r1, f1 = tone(a, 14.0, 16.5)
    seg = a[int(14.0 * 48000):int(16.5 * 48000)]
    sp = np.abs(np.fft.rfft(seg * np.hanning(len(seg))))
    fr = np.fft.rfftfreq(len(seg), 1 / 48000)
    hd = np.sqrt(sum(sp[np.argmin(abs(fr - 1000 * h))] ** 2 for h in (2, 3))) / max(1e-9, sp.max())
    check("wfm: 1kHz on 145.100 WFM", r1 > 200 and abs(f1 - 1000) < 20 and hd < 0.05, f"RMS {r1:.0f}  {f1:.0f} Hz  harmonics {hd:.3f}")

    ram, a, log = res["dv"]
    frames = 0
    header = b""
    with open(os.path.join(work, "dv_spi.log")) as f:
        rows = [l.split() for l in f]
    i = 0
    while i < len(rows):   # count the DSP->CPU packets (first byte = length)
        b = int(rows[i][4], 16)
        if b in (0xFF, 0):   # no reply / length 0 (must move on, or this loops forever)
            i += 1
            continue
        kind = rows[i + 1][4] if i + 1 < len(rows) else ""
        if b == 9 and kind == "08":
            frames += 1
        if b == 0x2C and kind == "04":   # header: flags 3 + RPT2 8 + RPT1 8 + UR 8 + MY 8 + MY2 4 + CRC 2 + status
            header = bytes(int(r[4], 16) for r in rows[i + 2:i + b])
        i += b
    check("dv: D-STAR voice frames", frames >= 10, f"{frames} 0x0908 replies from the DSP")
    ur, my = header[19:27].decode("ascii", "replace"), header[27:35].decode("ascii", "replace")
    check("dv: D-STAR header", ur == "CQCQCQ  " and my == "JA1EMU  " and b"JA1EMU" in ram,
          f"UR '{ur}' MY '{my}'  MY {'found' if b'JA1EMU' in ram else 'not found'} in CPU RAM")
    # The playback position of the test signal shifts a little with how the threads progress, so look at 17 s to the end in 0.3 s windows and take the gap between calls (minimum) and the call (maximum)
    # Windows dominated by the beep at the end of a call (about 1.76kHz; the key beep is about 2.1kHz) are not counted as audio during the call
    t0s = np.arange(17.0, len(a) / 48000 - 0.3, 0.1)
    win = [tone(a, t0, t0 + 0.3) for t0 in t0s]
    r0 = min(r for r, _ in win)
    r1, t1 = max([(r, t0) for (r, f), t0 in zip(win, t0s) if not (1700 < f < 1820 or 2050 < f < 2140)] or [(0, 17.0)])
    # Pitch of the loudest window: the fundamental whose first 11 harmonics carry the most energy. The voiced frames of mkdstar.py
    # have b0 = 60, which the AMBE+ 2400 bps pitch law maps to 8000 * 2^(-4.258322 - 0.021770 * 60) = 169.0 Hz
    seg = a[int(t1 * 48000):int((t1 + 0.3) * 48000)]
    sp = np.abs(np.fft.rfft((seg - seg.mean()) * np.hanning(len(seg)), 1 << 18))
    fr = np.fft.rfftfreq(1 << 18, 1 / 48000)
    f0 = max(np.arange(120, 250, 0.1), key=lambda c: sum(sp[np.searchsorted(fr, k * c)] for k in range(1, 12)))
    f0_want = 8000 * 2 ** (-4.258322 - 0.021770 * 60)
    check("dv: D-STAR decoded voice", r0 < 5 and r1 > 20 and abs(f0 - f0_want) < 2,
          f"between calls RMS {r0:.0f}  during a call RMS {r1:.0f}  f0 {f0:.1f} Hz (want {f0_want:.1f})")

    ram, a, log = res["civ"]
    tx = [l.split(":", 1)[1].strip() for l in log.splitlines() if l.startswith("CI-V TX:")]
    want = ["FE FE E0 9C 03 00 00 00 45 01 FD", "FE FE E0 9C FB FD", "FE FE E0 9C FB FD",
            "FE FE E0 9C 03 00 00 50 43 01 FD", "FE FE E0 9C 04 02 01 FD"]
    check("civ: read / set freq and mode", tx == want, " / ".join(tx))

    rs = {k: tone(res["tone_" + k][1], 13.0, 15.5)[0] for k in ("88.5", "100.0", "D023", "D025")}
    check("tsql: opens on matching tone", rs["88.5"] > 200, f"RMS {rs['88.5']:.0f} at 88.5Hz")
    check("tsql: closed on other tone", rs["100.0"] < 5, f"RMS {rs['100.0']:.0f} at 100Hz")
    check("dtcs: opens on matching code", rs["D023"] > 200, f"RMS {rs['D023']:.0f} with 023")
    check("dtcs: closed on other code", rs["D025"] < 5, f"RMS {rs['D025']:.0f} with 025")

    print(f"{sum(results)}/{len(results)} PASS (logs and audio in {work})")
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
