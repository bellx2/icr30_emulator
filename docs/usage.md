# Usage

English | [日本語](usage_ja.md)

Run the commands from the repository root. Building and the input images are covered in the [README](../README.md).

## GUI

```sh
uv run --with pillow --with numpy --with sounddevice python src/gui.py [--sdr SOURCE] [--gain dB] [--sd IMAGE]
```

`SOURCE` is an IQ recording (`run/test_1304800000Hz.wav`), `tcp:host:port` (rtl_tcp) or `usb` (RTL-SDR). Without it there is no signal.

- **Keys**: laid out as on the radio, pressed while the mouse button is held. The power key is pressed automatically at startup.
- **Power**: PWR is the power key: a short press gives the voice announcement, holding it powers the radio off (rxemu saves the
  EEPROM and exits, and the LCD goes blank). Pressing PWR while the radio is off powers it on (the emulator starts again).
  Keyboard: 0-9 and . = keypad, f = F-INP, m = MENU/ENTER, q = QUICK, d = MAIN/DUAL, v = VFO/MR, w / x = ▲ / ▼, a / e = ◀ / ▶, + / - = VOL, l = SQL.
- **Dial**: the ◀◀ ◀ ▶ ▶▶ buttons, the mouse wheel over the LCD, or the ←/→ keys.
- **Mode**: MODE key, select with the dial, MODE again. The "Mode" field writes the setting of chain 0 directly; D-STAR has to be selected with the MODE key.
- **Frequency**: enter MHz in the "Frequency" field and press "Set", or click in the spectrum.
- **Input spectrum**: the channel of chain 0 (before / after the channel filter), its waterfall, and the whole band of the source, updated about five times a second. `--no-spec` hides it.
- **CI-V**: enter a hex frame (e.g. `FEFE9CE003FD`) and press "Send". `--civ-port 7374` also serves CI-V on tcp 127.0.0.1:7374.
- **Recording**: "Record" saves the audio to `run/rec_*.wav`. "IQ record" saves the raw IQ to `run/iq_<datetime>_<centerHz>Hz.wav`, which can be played back with `--sdr`.
- **SD card**: `run/sd.img` (or `--sd IMAGE`) is inserted as a microSD card if it exists. Settings, CSV files, receive logs and voice
  recordings go there as on the radio. The image is a whole disk (MBR + one FAT32 partition, at least 1 GB). One way to make it on macOS:
  `mkfile -n 2g run/sd.img`, `diskutil image attach --noMount run/sd.img`, `diskutil partitionDisk diskN MBR FAT32 R30 100%`,
  `diskutil eject diskN`. To look at the files, close the GUI first and attach the image (`hdiutil attach -imagekey diskimage-class=CRawDiskImage run/sd.img`);
  writing to it from the Mac while the emulator runs corrupts it.
- **Firmware update**: with `--flash FILE` the code flash is kept in FILE, so the radio's own update (MENU > SD Card > Firmware
  Update with a `.dat` file on the card) is written there, and the GUI restarts the emulator after the update's software reset.
  Delete FILE (or start without `--flash`) to go back to the image.
- **State**: the EEPROM is `run/ee_gui.bin` (created if missing; `--eeprom FILE` uses another one), so the settings persist between runs. rxemu's stderr goes to `run/gui_stderr.log`.
- `--scale N` sets the LCD scale. `--selftest seconds` saves the LCD to `run/gui_selftest.png` and exits.
- If Tk fails with `Can't find a usable init.tcl`, set `TCL_LIBRARY` / `TK_LIBRARY` to `lib/tcl8.6` / `lib/tk8.6` of uv's Python.

## rxemu

```sh
CPI=4 KEYS=0:pwr:3000 ./rxemu -n 2000000000 -l /dev/null -E run/ee_normal.bin \
  -S run/dsp/R30E113_dsp.bin -L run/dsp/R30E113_dsp_r.dis -R run/test_145000000Hz.wav run/r113.bin
```

| Option | Description |
|---|---|
| `-n N` | Maximum number of instructions (default 50 million) |
| `-E FILE` | EEPROM: loaded at start, saved at exit |
| `-S dsp.bin -L dsp.dis` | Run the DSP on c55sim |
| `-R source` | SDR source: `xxx_<Hz>Hz.wav` (IQ recording, looped), `tcp:host:port` (rtl_tcp), `usb` / `usb:N` (RTL-SDR) |
| `-G dB` | Tuner gain (tuner AGC if omitted) |
| `-C FILE` | SD card image (whole disk, MBR + FAT32), read and written in place. Without it there is no card |
| `-F FILE` | Keep the code flash (4 MB, 0xFFC00000-0xFFFFFFFF) in FILE: loaded at start if it exists (it replaces the image), saved at exit, so a firmware update persists. Delete FILE to go back to the image |
| `-D FILE` | Dump the internal RAM on stop. `python3 src/lcd.py ram.bin lcd.png` turns it into a picture of the LCD |
| `-l FILE` | Log of the first access to each I/O register (default `io.log`) |
| `-P FILE`, `-T N` | Record the PCs executed for the first time / trace register changes from the Nth instruction |
| `-i` | Interactive mode, used by the GUI (`POWER off` is printed when the firmware powers the radio off, `POWER reset` on a software reset; the run ends in both cases): `key`, `enc`, `freq`, `civ`, `poke`, `lcd`, `audio`, `stat`, `spec`, `iqrec`, `quit` on stdin, one-line replies on stdout |

Environment variables:

| Variable | Description |
|---|---|
| `KEYS=t:key:length,..` | Press a key at t ms for length ms (k1a to k9c, pwr, x1 to x3, g3, g6). `0:pwr:3000` is needed to boot |
| `ENC=t:clicks,..` | Turn the dial at t ms (negative = reverse) |
| `CPI=n` | ICLK cycles per CPU instruction (default 1; the GUI uses 4. With `--cpi 6` DCR decoding keeps up with real time, but the start-up takes longer) |
| `POKE=step:addr:val,..` | Write a byte to CPU RAM at an instruction count (e.g. `POKE=540000000:15528:06` sets chain 0 to USB) |
| `DSP_WAV=FILE` | Write the audio (48kHz) to a WAV |
| `CIV_PORT=port` | Serve CI-V on tcp 127.0.0.1 |
| `SQL_SNR=dB` | SNR at which the AUTO squelch opens (default 5) |
| `GPS=0`, `GPS_POS=lat,lon` | Turn the GPS off / set its position |
| `DCR_EC=key` | Key for DCR scrambling (default: the one set on the radio) |
| `REALTIME=0/1` | Keep in step with real time (on by default in interactive mode) |

For debugging (details are in the comments of the sources):

| Variable | Description |
|---|---|
| `BREAK=addr[,count[,rN=value]]` | Print the CPU state when that PC is reached |
| `WATCH=lo-hi`, `RWATCH=lo-hi` | Watch CPU RAM writes / reads |
| `IOTRACE=lo-hi`, `SAMPLE=FILE` | Log every I/O access in the range / record the PC every 9973 instructions |
| `PIDR=port:val,..`, `ADC=unit:ch:val,..` | Port inputs / A/D values |
| `INJECT=t_ms:buf:size:widx:hex,..`, `USBCONN=1` | Write bytes into a receive ring of the firmware / keep the USB state "connected" |
| `COLDRESET=1`, `ENC_MS=ms` | Boot as an ordinary reset / time per dial step (default 40) |
| `SCILOG=DIR`, `SCIRX=hh`, `TPUDBG=1` | Log the SCI bytes / value received by a clock-synchronous SCI / print TPU1 accesses |
| `AFMUTE=0`, `AFBUSLOG=FILE` | Ignore the electronic volume / log the bytes sent to it |
| `DET_SCALE=x`, `DSP_GAIN=x` | Scale of the FM detector output fed to the DSP (default 14) / gain of the DSP audio (default 4) |
| `AF_GAIN=x`, `SSI_GAIN=x` | Gain of the received audio (default 4) / of the recorder playback and voice announcements (default 8) |
| `RX_NOFAST=1` | Turn the native fast paths off |
| `SDLOG=1` | Print the SD commands and the DMA transfers of the SD card |
| `FACILOG=1` | Print the code flash erase / program commands |
| `DSP_THREAD=0`, `DSP_NOPOLL=1` | Run the DSP sequentially / turn idle-loop skipping off |
| `DSP_VOCODER=1` | Use the DSP's own voice synthesis instead of mbelib / ambe2-c |
| `DSP_RXFILE=FILE`, `DSP_IFFILE=FILE` | Feed the I2S3 receive / the IF input from a file |
| `DSP_SPILOG=FILE`, `DSP_IOLOGFILE=FILE` | Log the bytes between the CPU and the DSP / the first access to each DSP I/O |
| `DSP_BREAK=addr,..`, `DSP_PROF=1`, `DSP_MEMDUMP=FILE`, `TSIM_WWATCH=lo,hi` | DSP breakpoints (refined with `DSP_BRKT0`, `DSP_BRKALL`, `DSP_BRKMEM`, `DSP_BRKAR`, `DSP_BRKBASE`), execution profile, memory dump, memory write watch |

## CI-V

The CI-V address is 0x9C. `CIV_PORT=7374` (`--civ-port` in the GUI) serves it on tcp 127.0.0.1:7374; software that needs a virtual COM port
can be bridged with socat or com0com + com2tcp. Reading and setting the frequency (03 / 05) and the mode (04 / 06) are confirmed.
Transceive output needs the CI-V transceive setting of the radio turned on.

## Test signals and tests

```sh
uv run --with numpy python src/mkiq.py run 145.0 10 145.1:fm 144.8:am:-10   # run/test_145000000Hz.wav
uv run --with numpy python src/mkee.py run/r113.bin run/ee_normal.bin       # EEPROM that boots in normal mode
uv run --with numpy python src/rf_test.py                                   # tests of the receive path, PASS / FAIL
```

`mkdstar.py` (D-STAR) and `mknxdn.py` (NXDN-style 4FSK) build on `siggen.py` and also need scipy (`--with scipy`).
`mkif.py` makes an IF signal for testing the DSP without an SDR (`DSP_IFFILE`). The usage of each tool is in its docstring.
