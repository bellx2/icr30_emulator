#!/usr/bin/env python3
"""Control UI for the IC-R30 emulator (tkinter). Starts rxemu as a child process in interactive mode (-i),
shows the LCD, and handles key input, mode switching and audio playback.

Run: uv run --with pillow --with numpy --with sounddevice python src/gui.py [--sdr source] [--gain dB]
  source: IQ recording WAV (with ..._<Hz>Hz in the file name), tcp:host:port (rtl_tcp), usb (RTL-SDR)
Keys: pressed only while held (with the mouse, or the keyboard for some). 9 rows x 3 columns key matrix, k1a to k9c.
Dial: the ◀/▶ buttons, the mouse wheel over the LCD, the ←/→ keys (1 click).
At startup the power key is held for 3 seconds to power on. If there is no EEPROM, one with the markers for booting in normal mode is made (mkee.py).
"""
import argparse
import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import numpy as np
import io

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)   # repository root: rxemu and run/ live here
FB_W, FB_H = 128, 160
SCALES = (1, 2, 3, 4)   # choices for the LCD display scale
LCD_OFF = "00" * 5120   # blank frame shown while the radio is powered off
LCD_BLANK_HOLD = 0.6    # s to keep the previous screen while the firmware redraws from a blank screen


def lcd_blank(h):
    """True if the LCD frame (hex) is nearly blank: only a few icons left (measured: 11-36 bytes of 2560 in the 1bpp buffer)"""
    return sum(b != 0 for b in bytes.fromhex(h)) < 160
SPEC_W = 520            # width of the input spectrum (pixels)

# Key matrix (rows 1-9 x columns a/b/c). The names are guessed from the reaction when pressed on the normal screen (blank = unconfirmed)
KEY_LABELS = {"k1a": "MAIN\nDUAL", "k1b": "▲", "k1c": "QUICK\n(LOCK)", "k2a": "◀", "k2c": "▶",
              "k3a": "MENU\nENTER", "k3b": "▼", "k3c": "VFO/MR\nCLEAR", "k4a": "1 BAND", "k4b": "2 MHz", "k4c": "3 MODE",
              "k5a": "4 SCAN", "k5b": "5 SCOPE", "k5c": "6 SKIP", "k6a": "7 ATT", "k6b": "8 MW", "k6c": "9 TS",
              "k7a": "· DIAL SEL", "k7b": "0 ●REC", "k7c": "F-INP", "k8c": "k8c", "k9a": "k9a"}
# Keyboard bindings
KEYBOARD = {"m": "k3a", "q": "k1c", "d": "k1a", "v": "k3c", "f": "k7c", "+": "x2", "-": "x1", "l": "sql",
            "1": "k4a", "2": "k4b", "3": "k4c", "4": "k5a", "5": "k5b", "6": "k5c", "7": "k6a", "8": "k6b",
            "9": "k6c", "0": "k7b", ".": "k7a", "w": "k1b", "x": "k3b", "a": "k2a", "e": "k2c"}
# Side keys (x1/x2 of the resistor ladder on AN120, and PG2)
SIDE_KEYS = [("VOL− [-]", "x1"), ("VOL+ [+]", "x2"), ("SQL [l]", "sql"), ("PWR", "pwr")]   # PWR: short = speech, hold = power off
# Receive mode setting values and display names. RAM 0x15528 (chain 0; 15 = automatic by band)
MODES = [("Auto", 15), ("FM", 0), ("FM-N", 1), ("WFM", 2), ("AM", 3), ("AM-N", 4), ("LSB", 5), ("USB", 6),
         ("CW", 7), ("CW-R", 8), ("D-STAR", 9), ("P25", 10)]
SHADE = np.array([[198, 210, 180], [140, 150, 125], [80, 88, 70], [20, 24, 16]], dtype=np.uint8)   # 4 shades that look like the LCD


class Emu:
    """Child process of rxemu. Replies are put into a queue per kind"""

    def __init__(self, args):
        self.q = {"LCD": queue.Queue(maxsize=2), "AUDIO": queue.Queue(maxsize=50), "STAT": queue.Queue(maxsize=4),
                  "IQREC": queue.Queue(maxsize=4), "SPEC": queue.Queue(maxsize=2),
                  "CIV": queue.Queue(maxsize=200)}
        self.lock = threading.Lock()
        self.power_off = False
        self.power_reset = False
        cmd = [os.path.join(ROOT, "rxemu"), "-i", "-l", "/dev/null", "-E", args.eeprom,
               "-S", args.dsp_bin, "-L", args.dsp_dis]
        if args.sdr:
            cmd += ["-R", args.sdr]
            if args.gain is not None:
                cmd += ["-G", str(args.gain)]
        if args.sd and os.path.exists(args.sd):
            cmd += ["-C", args.sd]
        if args.flash:
            cmd += ["-F", args.flash]
        cmd.append(args.image)
        env = dict(os.environ, CPI=str(args.cpi))
        if args.civ_port:
            env["CIV_PORT"] = str(args.civ_port)   # CI-V TCP listener (127.0.0.1)
        self.log = open(os.path.join(ROOT, "run", "gui_stderr.log"), "w")
        self.p = subprocess.Popen(cmd, cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log,
                                  env=env, bufsize=0)
        self.alive = True
        threading.Thread(target=self.reader, daemon=True).start()

    def reader(self):
        f = self.p.stdout
        while True:
            line = f.readline()
            if not line:
                break
            kind, _, rest = line.decode(errors="replace").strip().partition(" ")
            if kind == "POWER":
                # "off": the firmware powered the radio off (deep software standby). "reset": software reset (after a firmware
                # update), which the GUI follows with a new boot. rxemu exits in both cases
                self.power_off = rest != "reset"
                self.power_reset = rest == "reset"
            q = self.q.get(kind)
            if q is None:
                continue
            if q.full():
                try:
                    q.get_nowait()
                except queue.Empty:
                    pass
            q.put(rest)
        self.alive = False

    def send(self, s):
        if not self.alive:
            return
        with self.lock:
            try:
                self.p.stdin.write((s + "\n").encode())
            except (BrokenPipeError, OSError):
                self.alive = False

    def close(self):
        # On quit, rxemu saves the EEPROM and exits (stopping the DSP thread and the SDR can take a few seconds).
        # Killing it would skip the EEPROM save, so wait first, then SIGTERM (rxemu saves and exits), and kill only as the last resort
        self.send("quit")
        for stop in (None, self.p.terminate, self.p.kill):
            if stop:
                stop()
            try:
                self.p.wait(timeout=10)
                return
            except subprocess.TimeoutExpired:
                pass


class Audio:
    """Plays the DSP audio (48kHz). In interactive mode rxemu runs in step with real time"""

    def __init__(self):
        self.buf = np.zeros(0, dtype=np.int16)
        self.waiting = True
        self.lock = threading.Lock()
        self.volume = 0.5
        self.stream = None
        try:
            import sounddevice as sd
            self.stream = sd.OutputStream(samplerate=48000, channels=1, dtype="int16", callback=self.cb, blocksize=960)
            self.stream.start()
        except Exception as ex:   # the UI works even without an audio device
            print("audio disabled:", ex, file=sys.stderr)

    PREBUF = 7200   # backlog needed to start / resume playback (0.15 s)

    def cb(self, out, frames, t, status):
        with self.lock:
            # when it runs short, wait until 0.15 s has built up before resuming, instead of inserting short gaps of silence over and over (which sounds choppy)
            if self.waiting and len(self.buf) >= self.PREBUF:
                self.waiting = False
            if self.waiting:
                out[:, 0] = 0
                return
            n = min(frames, len(self.buf))
            out[:n, 0] = (self.buf[:n] * self.volume).astype(np.int16)
            out[n:, 0] = 0
            self.buf = self.buf[n:]
            if n < frames:
                self.waiting = True

    def push(self, x):
        with self.lock:
            self.buf = np.concatenate([self.buf, x])[-48000 * 2:]


class App:
    def __init__(self, root, args):
        self.root, self.args = root, args
        with open(os.path.join(ROOT, "VERSION")) as f:
            root.title("IC-R30 emulator " + f.read().strip())
        self.audio = Audio()
        self.emu = None
        self.wav = None
        self.rec_path = ""
        self.last_img = None
        self.lcd_prev = None
        self.lcd_shown = None
        self.lcd_skip = 0
        self.lcd_blank_t = None   # when a nearly blank screen first came (None = not waiting)
        self.pwr_restarting = False   # the power key press started the emulator again (its release is not sent)
        self.scale = tk.IntVar(value=args.scale)
        self.spec_on = tk.BooleanVar(value=not args.no_spec)
        self.spec_n = 0
        self.build()
        self.start()
        root.bind("<KeyPress>", self.on_key)
        root.bind("<Left>", lambda ev: self.dial(-1))
        root.bind("<Right>", lambda ev: self.dial(1))
        self.lcd.bind("<MouseWheel>", lambda ev: self.dial(1 if ev.delta > 0 else -1))
        self.lcd.bind("<Button-4>", lambda ev: self.dial(1))
        self.lcd.bind("<Button-5>", lambda ev: self.dial(-1))
        root.bind("<KeyRelease>", self.on_key_release)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.createcommand("tk::mac::Quit", self.on_close)   # Cmd+Q / the Quit menu item on macOS go through the same shutdown
        self.held = set()
        self.tick()
        if args.selftest:
            # self test: save the LCD after the given number of seconds and quit. Operations like those of KEYS can be done on the way (--selftest-keys)
            for spec in (args.selftest_keys or "").split(","):
                if spec:
                    t, name, dur = spec.split(":")
                    if name == "enc":   # 'seconds:enc:clicks'
                        root.after(int(float(t) * 1000), lambda d=int(dur): self.dial(d))
                        continue
                    root.after(int(float(t) * 1000), lambda n=name: self.key(n, 1))
                    root.after(int((float(t) + float(dur)) * 1000), lambda n=name: self.key(n, 0))
            root.after(int(args.selftest * 1000), self.selftest_done)

    def selftest_done(self):
        if self.last_img is not None:
            self.last_img.save(os.path.join(ROOT, "run", "gui_selftest.png"))
        self.on_close()

    # ---- Screen ----
    def build(self):
        main = ttk.Frame(self.root, padding=8)
        main.pack(fill="both", expand=True)
        left = ttk.Frame(main)
        left.pack(side="left", anchor="n")
        self.lcd = tk.Label(left, bg="#c6d2b4", bd=6, relief="sunken")
        self.lcd.pack()
        dp = ttk.Frame(left)
        dp.pack(pady=(4, 0))
        ttk.Label(dp, text="LCD scale").pack(side="left")
        sc = ttk.Combobox(dp, textvariable=self.scale, values=SCALES, state="readonly", width=4)
        sc.pack(side="left", padx=4)
        sc.bind("<<ComboboxSelected>>", lambda ev: self.redraw_lcd())
        ttk.Checkbutton(dp, text="Input spectrum", variable=self.spec_on, command=self.show_spec).pack(side="left", padx=(12, 0))
        kp = ttk.Frame(left, padding=4)
        kp.pack(fill="x", pady=6)
        kbrev = {v: k for k, v in KEYBOARD.items()}

        def keybtn(parent, name, width=11, height=2):
            text = KEY_LABELS.get(name, name) + (f" [{kbrev[name]}]" if name in kbrev else "")
            b = tk.Button(parent, text=text, width=width, height=height)
            b.bind("<ButtonPress-1>", lambda ev, n=name: self.key(n, 1))
            b.bind("<ButtonRelease-1>", lambda ev, n=name: self.key(n, 0))
            return b

        # top: MAIN/DUAL and MENU/ENTER on the left, the cross keys in the middle, QUICK and VFO/MR on the right (as in photos of the real radio)
        top = ttk.Frame(kp)
        top.grid(row=0, column=0, columnspan=3, pady=(0, 4))
        keybtn(top, "k1a").grid(row=0, column=0, rowspan=2, padx=1, pady=1, sticky="ns")
        keybtn(top, "k3a").grid(row=2, column=0, rowspan=2, padx=1, pady=1, sticky="ns")
        pad = ttk.Frame(top, padding=2)
        pad.grid(row=0, column=1, rowspan=4, padx=6)
        keybtn(pad, "k1b", width=5, height=1).grid(row=0, column=1)
        keybtn(pad, "k2a", width=5, height=1).grid(row=1, column=0)
        keybtn(pad, "k2c", width=5, height=1).grid(row=1, column=2)
        keybtn(pad, "k3b", width=5, height=1).grid(row=2, column=1)
        keybtn(top, "k1c").grid(row=0, column=2, rowspan=2, padx=1, pady=1, sticky="ns")
        keybtn(top, "k3c").grid(row=2, column=2, rowspan=2, padx=1, pady=1, sticky="ns")
        # numeric keypad
        for r, row in enumerate((("k4a", "k4b", "k4c"), ("k5a", "k5b", "k5c"), ("k6a", "k6b", "k6c"),
                                 ("k7a", "k7b", "k7c"))):
            for c, name in enumerate(row):
                keybtn(kp, name).grid(row=1 + r, column=c, padx=1, pady=1)
        sk = ttk.Frame(kp)
        sk.grid(row=8, column=0, columnspan=3, pady=3)
        for txt, name in SIDE_KEYS:
            b = tk.Button(sk, text=txt, width=max(9, len(txt)))
            b.pack(side="left", padx=1)
            if name == "pwr":
                b.bind("<ButtonPress-1>", lambda ev: self.pwr_press())
                b.bind("<ButtonRelease-1>", lambda ev: self.pwr_release())
                continue
            b.bind("<ButtonPress-1>", lambda ev, n=name: self.key(n, 1))
            b.bind("<ButtonRelease-1>", lambda ev, n=name: self.key(n, 0))
        dl = ttk.Frame(kp)
        dl.grid(row=7, column=0, columnspan=3, pady=3)
        ttk.Label(dl, text="Dial").pack(side="left")
        for txt, n in (("◀◀", -10), ("◀", -1), ("▶", 1), ("▶▶", 10)):
            ttk.Button(dl, text=txt, width=4, command=lambda n=n: self.dial(n)).pack(side="left", padx=1)
        ttk.Label(dl, text="(mouse wheel on LCD, ←/→ keys)", foreground="#555").pack(side="left")

        right = ttk.Frame(main, padding=(10, 0))
        right.pack(side="left", fill="both", expand=True, anchor="n")
        mf = ttk.Frame(right)   # mode and frequency side by side
        mf.pack(fill="x")
        md = ttk.LabelFrame(mf, text="Mode (MAIN, writes RAM)", padding=4)
        md.pack(side="left", fill="y")
        self.mode_var = tk.StringVar(value=MODES[0][0])
        cb = ttk.Combobox(md, textvariable=self.mode_var, values=[m[0] for m in MODES], state="readonly", width=8)
        cb.pack(side="left")
        ttk.Button(md, text="Set", command=self.set_mode).pack(side="left", padx=4)

        fq = ttk.LabelFrame(mf, text="Frequency (MAIN, MHz; via CI-V)", padding=4)
        fq.pack(side="left", fill="y", padx=(6, 0))
        self.freq_var = tk.StringVar(value="145.000")
        ent = ttk.Entry(fq, textvariable=self.freq_var, width=11)
        ent.pack(side="left")
        ent.bind("<Return>", lambda ev: self.set_freq())
        ttk.Button(fq, text="Set", command=self.set_freq).pack(side="left", padx=4)

        cv = ttk.LabelFrame(right, text="CI-V (address 0x9C)" + (f"  tcp 127.0.0.1:{self.args.civ_port}" if self.args.civ_port else ""),
                            padding=4)
        cv.pack(fill="x", pady=(6, 0))
        row = ttk.Frame(cv)
        row.pack(fill="x")
        self.civ_var = tk.StringVar(value="FEFE9CE003FD")
        ce = ttk.Entry(row, textvariable=self.civ_var, width=28)
        ce.pack(side="left")
        ce.bind("<Return>", lambda ev: self.send_civ())
        ttk.Button(row, text="Send", command=self.send_civ).pack(side="left", padx=4)
        self.civ_log = tk.Text(cv, height=6, width=46, font=("Menlo", 10))
        self.civ_log.pack(fill="x", pady=(4, 0))

        src = ttk.LabelFrame(right, text="Signal source (restarts the emulator)", padding=4)
        src.pack(fill="x", pady=6)
        self.src_var = tk.StringVar(value=self.args.sdr or "")
        ttk.Entry(src, textvariable=self.src_var, width=34).pack(side="left")
        ttk.Button(src, text="Restart", command=self.restart).pack(side="left", padx=4)
        ttk.Label(right, text="e.g. run/test_1304800000Hz.wav / tcp:127.0.0.1:1234 / usb (empty = no signal)",
                  foreground="#555").pack(anchor="w")

        au = ttk.LabelFrame(right, text="Audio", padding=4)
        au.pack(fill="x", pady=6)
        self.vol = tk.DoubleVar(value=50)
        ttk.Scale(au, from_=0, to=100, variable=self.vol, length=180,
                  command=lambda v: setattr(self.audio, "volume", float(v) / 100)).pack(side="left")
        self.rec_btn = ttk.Button(au, text="Record", command=self.toggle_rec)
        self.rec_btn.pack(side="left", padx=6)
        # Save the raw SDR data (IQ) to run/ as a WAV. It can be played back as is with -R / --sdr (for reproducing problems)
        self.iqrec_btn = ttk.Button(au, text="IQ record", command=self.toggle_iqrec)
        self.iqrec_btn.pack(side="left", padx=2)
        self.iqrec_on = False

        self.status = ttk.Label(right, text="Starting…", justify="left", font=("Menlo", 11))
        self.status.pack(anchor="w", pady=8)
        ttk.Label(right, text="The LCD takes 10-30 s to appear after start (the power key is held for 3 s automatically).\n"
                              "Key names are inferred from how the radio reacts in the normal screen.",
                  foreground="#555", justify="left").pack(anchor="w")
        # Input spectrum (same arrangement as the GUI of the DJ-X100 emulator): the channel of chain 0, its waterfall, the whole band of the source
        self.specf = ttk.LabelFrame(right, text="Input spectrum (click to tune)", padding=4)
        self.spec = tk.Canvas(self.specf, width=SPEC_W, height=150, bg="#0d1117", highlightthickness=0)
        self.spec.pack()
        self.wf = tk.Canvas(self.specf, width=SPEC_W, height=80, bg="#000", highlightthickness=0)
        self.wf.pack()
        self.band = tk.Canvas(self.specf, width=SPEC_W, height=100, bg="#0d1117", highlightthickness=0)
        self.band.pack(pady=(6, 0))
        self.spec.bind("<Button-1>", self.on_spec_click)
        self.band.bind("<Button-1>", self.on_band_click)
        self.wf_rows = []
        self.spec_info = None
        self.show_spec()

    def start(self):
        a = self.args
        a.sdr = self.src_var.get().strip() or None
        ee = os.path.join(ROOT, a.eeprom)
        if not os.path.exists(ee):
            subprocess.run([sys.executable, os.path.join(HERE, "mkee.py"), os.path.join(ROOT, a.image), ee], check=True)
        self.emu = Emu(a)
        self.t0 = time.time()
        # hold the power key for 3 seconds to boot (the firmware checks whether it is still held after waking from deep standby)
        self.key("pwr", 1)
        self.root.after(3000, lambda: self.key("pwr", 0))

    def restart(self):
        if self.emu:
            self.emu.close()
        self.start()

    # ---- Operations ----
    # Power key: passed to the radio while held (short = voice announcement, held = the firmware powers off). The power off is
    # deep software standby, which ends rxemu with the EEPROM saved; powering on wakes the MCU through a reset, which is a new run,
    # so a press while the radio is off starts the emulator again (start() holds the key for the boot)
    def pwr_press(self):
        if self.emu and not self.emu.alive and self.emu.power_off:
            self.pwr_restarting = True
            self.restart()
        else:
            self.key("pwr", 1)

    def pwr_release(self):
        if self.pwr_restarting:
            self.pwr_restarting = False   # the boot keeps the key held by itself
        else:
            self.key("pwr", 0)

    def key(self, name, down):
        if self.emu:
            self.emu.send(f"key {name} {down}")

    def dial(self, n):
        if self.emu:
            self.emu.send(f"enc {n}")

    def on_key(self, ev):
        if isinstance(ev.widget, (tk.Entry, ttk.Entry)):   # typing into the frequency field is not passed on as radio keys
            return
        name = KEYBOARD.get(ev.char)
        if name and ev.char not in self.held:
            self.held.add(ev.char)
            self.key(name, 1)

    def on_key_release(self, ev):
        name = KEYBOARD.get(ev.char)
        if name and ev.char in self.held:
            self.held.discard(ev.char)
            self.key(name, 0)

    def send_civ(self):
        h = "".join(self.civ_var.get().split())
        if self.emu and h:
            self.emu.send(f"civ {h}")
            self.add_civ_log("→ " + h.upper())

    def add_civ_log(self, line):
        self.civ_log.insert("end", line + "\n")
        self.civ_log.delete("1.0", "end-200l")
        self.civ_log.see("end")

    def set_freq(self):
        try:
            hz = int(round(float(self.freq_var.get()) * 1e6))
        except ValueError:
            return
        if self.emu:
            self.emu.send(f"freq {hz}")

    def set_mode(self):
        v = dict(MODES)[self.mode_var.get()]
        self.emu.send(f"poke 15528 {v:x}")

    def toggle_iqrec(self):
        if not self.emu:
            return
        self.iqrec_on = not self.iqrec_on
        self.emu.send("iqrec " + (os.path.join(ROOT, "run") if self.iqrec_on else "stop"))
        self.iqrec_btn.config(text="Stop IQ record" if self.iqrec_on else "IQ record")

    def toggle_rec(self):
        if self.wav:
            self.wav.close()
            self.wav = None
            self.rec_btn.config(text="Record")
        else:
            import wave
            path = os.path.join(ROOT, "run", time.strftime("rec_%Y%m%d_%H%M%S.wav"))
            self.wav = wave.open(path, "wb")
            self.wav.setnchannels(1)
            self.wav.setsampwidth(2)
            self.wav.setframerate(48000)
            self.rec_btn.config(text="Stop recording")
            self.rec_path = path

    # ---- Periodic work ----
    def tick(self):
        e = self.emu
        if e and e.alive:
            e.send("lcd")
            e.send("audio")
            e.send("stat")
            # The input spectrum is requested on every second tick (about 0.2 s): on every tick the IQ transfer and the FFT
            # took enough time to make the audio drop out.
            self.spec_n = (self.spec_n + 1) % 2
            if self.spec_on.get() and self.spec_n == 0:
                e.send("spec")
                try:
                    self.draw_spec(e.q["SPEC"].get_nowait())
                except queue.Empty:
                    pass
            try:
                # Picking up a half-drawn screen causes flicker, so the display is updated when the same content comes twice in a row.
                # When the screen keeps changing, as with the band scope, the same content never repeats, so the latest is shown after 3 polls without an update
                # The firmware clears the whole screen and redraws it when a call starts or ends. The redraw is slower than on the radio
                # (0.2-0.5 s), so a nearly blank screen that replaces a drawn one is held back for up to LCD_BLANK_HOLD s
                h = e.q["LCD"].get_nowait()
                self.lcd_skip += 1
                if h == self.lcd_prev or self.lcd_skip >= 3:
                    if h != self.lcd_shown:
                        hold = self.lcd_shown is not None and lcd_blank(h) and not lcd_blank(self.lcd_shown)
                        if not hold:
                            self.lcd_blank_t = None
                        elif self.lcd_blank_t is None:
                            self.lcd_blank_t = time.monotonic()
                        if not hold or time.monotonic() - self.lcd_blank_t >= LCD_BLANK_HOLD:
                            self.draw_lcd(h)
                            self.lcd_shown = h
                            self.lcd_blank_t = None
                    self.lcd_skip = 0
                self.lcd_prev = h
            except queue.Empty:
                pass
            while True:
                try:
                    h = e.q["AUDIO"].get_nowait()
                except queue.Empty:
                    break
                if h:
                    x = np.frombuffer(bytes.fromhex(h), dtype="<i2")
                    self.audio.push(x)
                    if self.wav:
                        self.wav.writeframes(x.tobytes())
            try:
                r = e.q["IQREC"].get_nowait()
                self.add_civ_log("IQ record: " + (os.path.basename(r) if r != "stop" else "stopped"))
                if r == "stop" or not r:
                    self.iqrec_on = False
                    self.iqrec_btn.config(text="IQ record")
            except queue.Empty:
                pass
            while True:
                try:
                    self.add_civ_log("← " + e.q["CIV"].get_nowait())
                except queue.Empty:
                    break
            try:
                s = e.q["STAT"].get_nowait().split()
                sim_ms, freq, mode = float(s[1]), int(s[2]), int(s[3])
                wall = time.time() - self.t0
                speed = sim_ms / 1000 / wall if wall > 0 else 0
                self.status.config(text=f"Simulated time {sim_ms / 1000:8.1f} s (x{speed:.2f} real time)\n"
                                        f"Frequency  {freq / 1e6:12.6f} MHz\n"
                                        f"Mode       {dict((v, n) for n, v in MODES).get(mode, mode)}"
                                        + (f"\nRecording {os.path.basename(self.rec_path)}" if self.wav else ""))
            except (queue.Empty, ValueError, IndexError):
                pass
        elif e and not e.alive and e.power_reset:
            e.power_reset = False
            self.restart()   # software reset: the MCU boots again
        elif e and not e.alive:
            if e.power_off and self.lcd_shown != LCD_OFF:
                self.draw_lcd(LCD_OFF)   # the LCD goes blank
                self.lcd_shown = LCD_OFF
            self.status.config(text="Power off (press PWR to power on)" if e.power_off else "rxemu exited (see run/gui_stderr.log)")
        self.root.after(100, self.tick)

    # ---- Input spectrum ----
    def show_spec(self):
        if self.spec_on.get():
            self.specf.pack(anchor="w", pady=(8, 0))
        else:
            self.specf.pack_forget()

    @staticmethod
    def psd(x, avg=1):
        """Power spectrum of a complex sequence (dB, in frequency order). Averaged avg points at a time to suppress fine fluctuations"""
        sp = np.fft.fftshift(np.abs(np.fft.fft(x * np.hanning(len(x)))) ** 2)
        if avg > 1:
            sp = sp.reshape(-1, avg).mean(axis=1)
        return 10 * np.log10(sp + 1e-20)

    def draw_spec(self, line):
        f = line.split()
        if len(f) < 6:
            return
        rate, center, rx = float(f[0]), float(f[1]), float(f[2])
        band, pre, post = (np.frombuffer(bytes.fromhex(h), dtype="<f4").view(np.complex64) for h in f[3:6])
        self.spec_info = (rate, center, rx)
        # channel (76.8kHz): blue = before the channel filter, yellow = after
        c = self.spec
        c.delete("all")
        w, h = SPEC_W, int(c["height"])
        sp_pre, sp_post = self.psd(pre), self.psd(post)
        sp_pre = np.convolve(sp_pre, np.ones(5) / 5, mode="same")
        sp_post = np.convolve(sp_post, np.ones(5) / 5, mode="same")
        # The bottom of the scale follows the noise floor (20th percentile of the unfiltered channel, minus a margin), so the
        # noise stays near the bottom and signals stand out above it. Scaling to the maximum put the noise near the top when
        # there was no signal
        bot = np.percentile(sp_pre, 20) - 6
        self.spec_bot = bot if not hasattr(self, "spec_bot") else 0.8 * self.spec_bot + 0.2 * bot
        rng = 60.0
        self.spec_top = self.spec_bot + rng
        for sp, col in ((sp_post, "#ffd166"), (sp_pre, "#6fa8ff")):
            x = np.linspace(0, w, len(sp))
            y = np.clip((self.spec_top - sp) / rng * h, 0, h)
            c.create_line(*np.column_stack([x[::2], y[::2]]).ravel().tolist(), fill=col, width=1)
        for khz in (-12.5, -6.25, 6.25, 12.5):
            xx = w / 2 + khz * 1000 / 76800 * w
            c.create_line(xx, 0, xx, h, fill="#444", dash=(2, 3))
        c.create_line(w / 2, 0, w / 2, h, fill="#aa3333")
        c.create_text(6, 4, anchor="nw", fill="#aaa", font=("Menlo", 9),
                      text=f"MAIN {rx / 1e6:.5f} MHz ±38.4 kHz  blue: before channel filter  yellow: after  {rng:.0f} dB")
        # waterfall (before the filter)
        row = np.clip((sp_pre[::4] - (self.spec_top - rng)) / rng, 0, 1)
        self.wf_rows.insert(0, row)
        del self.wf_rows[int(self.wf["height"]):]
        a = np.array(self.wf_rows)
        rgb = np.stack([np.clip(a * 3 - 1.2, 0, 1), np.clip(a * 2.2 - 0.5, 0, 1), np.clip(a * 1.5, 0, 1) * 0.9], -1)
        img = Image.fromarray((rgb * 255).astype(np.uint8)).resize((SPEC_W, len(self.wf_rows)), Image.NEAREST)
        b = io.BytesIO()
        img.save(b, format="PPM")
        self.wf_photo = tk.PhotoImage(data=b.getvalue())
        self.wf.delete("all")
        self.wf.create_image(0, 0, anchor="nw", image=self.wf_photo)
        # the whole band of the source
        c = self.band
        c.delete("all")
        h = int(c["height"])
        sp = self.psd(band, avg=4)
        x = np.linspace(0, w, len(sp))
        y = np.clip(h - (sp - np.percentile(sp, 10) + 6) / 60 * (h - 14), 0, h)
        c.create_line(*np.column_stack([x, y]).ravel().tolist(), fill="#58a6ff")
        mx = w / 2 + (rx - center) / rate * w
        c.create_line(mx, 0, mx, h, fill="#ff5555")
        c.create_text(6, 4, anchor="nw", fill="#aaa", font=("Menlo", 9),
                      text=f"Source {center / 1e6:.4f} MHz ±{rate / 2e6:.3f} MHz")

    def tune(self, hz):
        hz = int(round(hz / 6250) * 6250)
        self.freq_var.set(f"{hz / 1e6:.5f}")
        if self.emu:
            self.emu.send(f"freq {hz}")

    def on_spec_click(self, ev):
        if self.spec_info:
            self.tune(self.spec_info[2] + (ev.x / SPEC_W - 0.5) * 76800)

    def on_band_click(self, ev):
        if self.spec_info:
            rate, center, _ = self.spec_info
            self.tune(center + (ev.x / SPEC_W - 0.5) * rate)

    def redraw_lcd(self):
        """Redraw the screen currently shown when the scale changes"""
        if self.lcd_shown:
            self.draw_lcd(self.lcd_shown)

    def draw_lcd(self, h):
        fb = np.frombuffer(bytes.fromhex(h), dtype=np.uint8)
        if fb.size != 5120:
            return
        # 40 columns x 128 bytes. 1 byte = 4 pixels vertically (2 bits each, from the upper bits); the display is 128 wide x 160 high
        cols = fb.reshape(40, 128)
        px = np.stack([(cols >> (6 - 2 * p)) & 3 for p in range(4)], axis=1).reshape(160, 128)
        k = self.scale.get()
        img = Image.fromarray(SHADE[px], "RGB").resize((FB_W * k, FB_H * k), Image.NEAREST)
        self.last_img = img
        b = io.BytesIO()
        img.save(b, format="PPM")   # ImageTk does not work in some environments, so pass the image as PPM
        self.photo = tk.PhotoImage(data=b.getvalue())
        self.lcd.config(image=self.photo)

    def on_close(self):
        if self.wav:
            self.wav.close()
        if self.emu:
            self.emu.close()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description="IC-R30 emulator UI")
    ap.add_argument("--image", default="run/r113.bin", help="CPU image (2 MiB)")
    ap.add_argument("--eeprom", default="run/ee_gui.bin", help="EEPROM file (created with mkee.py if missing)")
    ap.add_argument("--dsp-bin", default="run/dsp/R30E113_dsp.bin")
    ap.add_argument("--dsp-dis", default="run/dsp/R30E113_dsp_r.dis")
    ap.add_argument("--sdr", help="signal source: IQ WAV / tcp:host:port / usb")
    ap.add_argument("--gain", type=float, help="RTL-SDR / rtl_tcp gain in dB (AGC if omitted)")
    ap.add_argument("--flash", help="keep the code flash (4 MB) in this file across runs, so a firmware update persists")
    ap.add_argument("--sd", default=os.path.join(ROOT, "run", "sd.img"),
                    help="SD card image (default run/sd.img; no card if the file does not exist)")
    # 6 keeps up with real time while decoding DCR (4 can fall behind and drop SDR samples), but the start-up takes longer
    ap.add_argument("--cpi", type=int, default=4, help="ICLK cycles per CPU instruction (default 4; 6 for DCR)")
    ap.add_argument("--no-spec", action="store_true", help="hide the input spectrum (also switchable under the LCD)")
    ap.add_argument("--scale", type=int, default=3, choices=SCALES, help="LCD scale (default 3; also selectable under the LCD)")
    ap.add_argument("--civ-port", type=int, help="CI-V TCP port (127.0.0.1)")
    ap.add_argument("--selftest", type=float, help="self test: save the LCD to run/gui_selftest.png after N s and quit")
    ap.add_argument("--selftest-keys", help="key presses during the self test 's:key:length_s,..'")
    args = ap.parse_args()
    root = tk.Tk()
    App(root, args)
    root.mainloop()


if __name__ == "__main__":
    main()
