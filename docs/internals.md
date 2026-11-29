# Internals

English | [日本語](internals_ja.md)

## Source files

| File | Contents |
|---|---|
| `src/rxemu.c` | Startup, memory map, run loop, interactive mode |
| `src/periph.c` | I/O dispatch, first-access log, A/D, RSSI and noise squelch inputs |
| `src/timers.c` | TPU, CMT, TMR and the ICU (interrupts) |
| `src/sci.c` | SCI (asynchronous and clock-synchronous) |
| `src/eeprom.c` | I2C EEPROM (256KB) on PORT1 |
| `src/keys.c` | Key matrix, side keys, power key, dial |
| `src/afbus.c` | Serial bus to the electronic volume, audio mixing, beep |
| `src/civ.c` | CI-V (PC link) |
| `src/gps.c` | Built-in GPS module (NMEA from the PC clock) |
| `src/fast.c` | Native fast paths for two heavy firmware routines |
| `src/sdhi.c` | SD card: SDHI and an SDHC card backed by an image file, with the DMAC channel 2 that moves the blocks |
| `src/faci.c` | Code flash erase / program (FACI) for the firmware update, kept in a file with `-F` |
| `src/ssi.c` | SSI0 with DMAC4 / DMAC5 (24 kHz): audio of the voice recorder, its playback and the voice announcements |
| `src/sdr.cpp` | SDR IQ to the DSP's IF input, level / SNR measurement, analog FM / AM demodulation |
| `src/c55/c55sim.*` | C55x instruction set simulator (from the DJ-X100 emulator, modified) |
| `src/c55/r30dsp.*` | DSP board model (McSPI, McBSP, I2S, replacement of the voice synthesis) |
| `src/c55/dsp_test.cpp` | Runs the DSP image standalone (`make dsp_test`) |
| `src/patches/` | Patches to sim/rx of GDB (I/O hooks, RXv2 support, bug fixes) |
| `src/gui.py` | GUI |
| `src/rf_test.py` | Automated tests of the receive path |
| `src/mkee.py`, `src/mkiq.py`, `src/mkif.py`, `src/mkdstar.py`, `src/mknxdn.py` | EEPROM image and test signal generators |
| `src/siggen.py` | Signal generators for the digital modes (from the DJ-X100 emulator) |
| `src/mkcoff.py`, `src/bootimg.py` | DSP disassembly listing with TI's `dis55`, DSP boot image parser (from the DJ-X100 emulator) |
| `src/lcd.py`, `src/rxdis.py` | LCD frame buffer to PNG, CPU disassembly with `rx-elf-objdump` |
| `third_party/` | Voice decoders: mbelib (D-STAR) and ambe2-c (AMBE+2) |

"Chain 0" and "chain 1" in the code and the documents are the two receive chains of the radio.

## Memory map

| Range | Contents |
|---|---|
| 0x00000000-0x0007FFFF | Internal RAM |
| 0x00080000-0x000FFFFF | I/O (`src/periph.c`) |
| 0x00100000-0x0010FFFF | Data flash (erased) |
| 0x007F0000-0x007FFFFF | FACI etc. (`src/periph.c`) |
| 0x00800000-0x0085FFFF | Extended RAM |
| 0xFFC00000-0xFFDFFFFF | Lower code flash (erased) |
| 0xFFE00000-0xFFFFFFFF | Firmware image |

## How the radio is modeled

- **Time**: one instruction is `CPI` ICLK cycles (120MHz), and PCLKB is 60MHz. A/D conversions complete immediately.
- **Receiver**: the analog front end is a level model. `sdr.cpp` measures the level and SNR of the tuned channel (within +/-3 kHz for
  the 6.25 kHz modes dPMR, NXDN-VN and DCR, +/-6 kHz otherwise; the noise reference is 9-30 kHz away). The level becomes the
  A/D value of the RSSI (S-meter) through the firmware's default calibration points, and the SNR drives the noise squelch inputs
  according to the SQL setting of the radio (OPEN / AUTO / LEVEL 1-9).
- **Audio**: FM, AM and WFM are demodulated by the emulator. SSB, CW and the digital modes use the audio of the DSP firmware. Both go
  through the electronic volume value set by the firmware. Key beeps are rebuilt from the DMAC0 transfer to the D/A.
  The analog audio of a chain only passes while its noise squelch is open or the SQL key (monitor) is held: the firmware opens the
  volume for every beep regardless of the squelch, so the demodulated noise would otherwise leak out with each beep.
  The levels on the real radio are unconfirmed (the electronic volume is taken as 1 dB per step). The received audio is
  multiplied by `AF_GAIN` (default 4) and the SSI audio by `SSI_GAIN` (default 8), set by ear against the beeps.
- **SD card**: the firmware's driver polls the SDHI status (no SDHI interrupts) and moves each 512-byte block with DMAC channel 2,
  whose end is reported by the DMAC2I interrupt (vector 122). `sdhi.c` answers the commands of an SDHC card (initialization, CSD / CID,
  single / multiple block read and write) from the image file and performs the DMA transfers itself. The radio creates its folders
  (`IC-R30/Setting`, `Voice`, `RxLog`, `Csv` ...) at startup.
- **Voice recorder**: the firmware runs SSI0 as a slave at 24 kHz with free-running DMAC5 (SSIFRDR to the ring 0x7F000) and DMAC4
  (the ring 0x7E000 to SSIFTDR). The recorder keeps every third received sample and writes 8 kHz 16-bit mono WAV files; playback and
  the voice announcements (power key) are sent with each 8 kHz sample written three times. The peer of the SSI is not modeled:
  `ssi.c` feeds the received audio (before the volume, without beeps, low-passed below 4 kHz) into the receive ring at 24 kHz and
  plays the transmitted samples through the volume.
- **Tone squelch / DTCS**: the CPU detects them through the A/D (AN000), which is fed the low-passed FM detector output of chain 0.
- **DSP**: the DSP image runs on c55sim in its own thread, following the CPU time and synchronizing at SPI exchanges. The idle super
  loop is skipped up to the next event. `DSP_THREAD=0` / `DSP_NOPOLL=1` turn these off.
- **Voice decoding**: the synthesis stage of the DSP's vocoder does not produce speech in c55sim, so its output is replaced by
  mbelib (D-STAR) and ambe2-c (AMBE+2: DCR etc.). Bit capture, error correction and the audio path after the synthesis still run as
  firmware. DCR scrambling (EC) is handled; a call the DSP reports as not scrambled (status flag without 0x20 / 0x80) plays as is even when an EC is set.
- **Power**: the firmware powers the radio off (power key held) by entering deep software standby (SBYCR.SSBY and DPSBYCR.DPSBY,
  then WAIT). Waking up resets the MCU and boots again, so rxemu ends the run there with the EEPROM saved, and powering on is a new
  run, which starts as a wake-up from deep standby by the power key. The firmware executes WAIT nowhere else.
- **Firmware update**: the firmware writes the new image into the lower 2 MB of the code flash (0xFFC00000-) through the FACI
  (commands to 0x7E0000: erase 20h D0h, program E8h n data D0h, blank check 71h D0h), then copies it over the upper 2 MB with a
  routine run from RAM and resets with SWRR = A501h; the boot code at 0xFFFFE281 does the same copy at start-up if the copy was cut
  short. `faci.c` performs the commands at once (FSTATR always reads ready). The software reset ends the run like a power off, and
  `-F` carries the code flash over to the next run.
- **Clock**: the firmware keeps time with a 100ms timer interrupt and sets it from the GPS; the emulated GPS returns the PC clock.
- **CI-V**: frames are pushed into a receive ring of the firmware and the replies are taken from its transmit buffer. No USB /
  Bluetooth device is modeled.

## Changes to c55sim

Compared with the copy in the DJ-X100 emulator:

- The memory is extended up to the external memory (EMIF), and IDLE follows CPUI of the ICR.
- 32-bit (`dbl`) accesses at odd addresses: the given address holds the high word and the low word is at the previous address. The
  original always took the even address as the high word, which swapped the two words. The voice decoder of the IC-R30 relies on
  this (`MOV dbl(mmap(@AC0H)),AC1`).
- Memory operands shifted by a T register (`MOV *AR0+ << T1,AC1`) were read without the shift.
- `take_irq` resets the idle-loop detection, so that work raised by an interrupt is processed before the loop is skipped.

The voice decoder uses many instruction forms that the DJ-X100 firmware does not, and not all of them have been verified.

## Performance

About 30 to 50 million CPU instructions per second on Apple Silicon. With the CPU, the DSP and the SDR all running at `CPI=4`,
15 simulated seconds take about 11 to 13 seconds. Most of the time goes to interpreting the DSP.

## Limitations

- A blank EEPROM boots into adjustment mode. Use one made by `mkee.py` and hold the power key (`KEYS=0:pwr:3000`). Some key names are guesses.
- A live SDR can drop samples under load. Chain 1 cannot receive when it is tuned outside the SDR band.
- D-STAR reception starts only when the mode is selected with the keys. If reception starts in the middle of a call, the callsigns
  appear from the next call.
- Of the AMBE+2 modes, only DCR has been checked with real signals (NXDN-N / NXDN-VN / dPMR are unconfirmed). The test signal of
  `mknxdn.py` only gets DCR as far as frame sync.
- Levels are estimates: the squelch uses the SNR in place of the noise pulse counting of the real radio, and the scale of the tone
  detector and the volume ratio between the DSP audio and the analog audio are unconfirmed on real hardware.
- Not implemented: DMAC/DTC (except the channels used by the beep, the SD card and the SSI), RSPI, the peer of SCI6, the GPIO lines between the CPU and the DSP, GPS satellite information. The SD card cannot be inserted or removed while running.
- The mapping between the interrupt B source numbers and the IPR numbers of vectors 16-31 has not been checked against the manual.
