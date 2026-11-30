# Changelog

## 0.3.1 - 2026-11-30

- D-STAR: the voice is decoded with ambe2-c instead of mbelib, as in the DJ-X100 emulator. The pitch is now right (a 169.0 Hz test frame comes out at 169.1 Hz; it was 164.6 Hz), and the voice is about 7.5 dB quieter. `third_party/mbelib` is removed.
- Tests: `rf_test.py` also checks the pitch of the decoded D-STAR voice, and no longer counts windows past the end of the audio as silence between calls.

## 0.3.0 - 2026-11-29

- Firmware update: the code flash erase / program (FACI) and the software reset are emulated, so the radio's own update from the SD card works. `-F FILE` (GUI: `--flash`) keeps the code flash in a file so the update persists; the GUI restarts the emulator after the update's reset.

## 0.2.1 - 2026-11-29

- Voice recorder: the SSI runs at 24 kHz as on the radio. Recordings no longer lose two thirds of the audio, and playback and the voice announcements play at the right speed.
- Power: the power key gives the voice announcement (GUI: PWR), holding it powers the radio off (rxemu saves the EEPROM and exits), and PWR powers it on again. The run used to stop with an error at power off.
- Audio: the received audio is 4 times and the SSI audio (playback, announcements) 8 times louder (`AF_GAIN`, `SSI_GAIN`).

## 0.2.0 - 2026-11-29

- SD card: `-C IMAGE` (GUI: `--sd`, default `run/sd.img`) inserts a microSD card image (MBR + FAT32). Settings, CSV files, logs and voice recordings are saved to it.
- Voice recorder: recording and playback work (SSI0 and its DMAC channels, 8 kHz).
- About 12% faster CPU emulation: build sim/rx without CYCLE_ACCURATE (its cycle counts were not used), inline the I/O address check, and skip the debugging aids with one branch when none is enabled. The firmware runs exactly as before.

## 0.1.1 - 2026-11-29

- DCR: fix the scrambler sequence so that the EC set on the radio works for every code (EC 23121 did not decode before).
- DCR: play calls without scrambling as is even when an EC is set.
- SDR: measure dPMR, NXDN-VN and DCR over +/-3 kHz, so weak signals move the S-meter and open the squelch.
- Audio: pass the analog audio only while the squelch is open or SQL is held, and interpolate the beep (no noise on beeps).
- GUI: update the input spectrum on every second tick and scale it to the noise floor.
- GUI: keep the previous screen for up to 0.6 s while the firmware redraws from a blank screen (the LCD blinked when a call started or ended).
- The version is in `VERSION`; rxemu prints it at start-up and the GUI shows it in the title.

## 0.1.0 - 2026-11-29

- First public release of the emulator.
