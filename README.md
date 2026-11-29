#  IC-R30 emulator

English | [日本語](README_ja.md)

An emulator that runs the firmware of the IC-R30's main CPU (Renesas RX64M, big endian).
It is built on the RX instruction set simulator of GDB 17.2 (sim/rx), with a minimal model of the RX64M peripherals added.
The DSP (TI TMS320C5517) runs on a C55x instruction set simulator (c55sim), and an SDR (such as an RTL-SDR) can be used as the signal source.
It is the IC-R30 counterpart of the [DJ-X100 emulator](https://github.com/nikachu2012/djx100_emulator) by nikachu2012, from which it takes the C55x simulator and its overall design.

<img src="docs/screenshot.png" alt="The GUI of the emulator: LCD, keys, CI-V, signal source and input spectrum" width="720">

The version is in `VERSION`, and the changes are in [CHANGELOG.md](CHANGELOG.md).

This repository contains the emulator only. It does not include the IC-R30 firmware (the CPU and DSP images in runnable form)
and does not cover how to obtain it (see "Input images" below).

## Layout


| Path                                                        | Contents                                                                                                                                     |
| ----------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| `src/*.c`                                                   | CPU side: startup and run loop (`rxemu.c`) and the peripheral models (I/O dispatch, timers and ICU, SCI, EEPROM, keys, audio bus, CI-V, GPS) |
| `src/c55/`                                                  | C55x simulator (`c55sim`) and the DSP board model (`r30dsp`)                                                                                 |
| `src/sdr.cpp`                                               | Converts SDR IQ (IQ recording WAV / rtl\_tcp / RTL-SDR) into the DSP's IF input. Also measures levels and demodulates analog FM/AM           |
| `src/gui.py`                                                | GUI (tkinter): LCD, keys, receive mode, signal source, audio playback and recording                                                          |
| `src/rf_test.py`                                            | Automated tests of the receive path                                                                                                          |
| `src/mk*.py`, `src/siggen.py`, `src/lcd.py`, `src/rxdis.py` | Tools: test signals and EEPROM images, DSP disassembly listing (`mkcoff.py`), LCD to PNG, CPU disassembly                                    |
| `src/patches/`                                              | Patches to `mem.c`, `rx.c` and `reg.c` of sim/rx                                                                                             |
| `third_party/`                                              | Vendored voice decoders (mbelib, ambe2-c)                                                                                                    |


The role of each file is listed in [docs/internals.md](docs/internals.md#source-files).

## Requirements

- macOS on Apple silicon (the only platform it has been built and tested on)
- a C / C++17 compiler, `make` and `patch` (tested with Apple clang 21)
- the GDB 17.2 sources (downloaded in the build steps below; only its RX simulator is built)
- Python 3 (tested with 3.12) and [uv](https://docs.astral.sh/uv/). The commands in this README let uv fetch the packages they need (numpy, scipy, pillow, sounddevice)
- TI's **C5500 code generation tools** (free from TI; `C5500_CGT`, default `~/tools/ti-cgt-c5500`): used once to disassemble the DSP firmware, because the DSP simulator decodes instructions from TI's own disassembler listing
- the firmware images (see "Input images" below)
- optional: an RTL-SDR dongle with librtlsdr (`brew install librtlsdr`), or an rtl_tcp server

## Build

Get the GDB sources, build only the sim for rx-elf, then run make in this directory.

```sh
curl -LO https://ftp.gnu.org/gnu/gdb/gdb-17.2.tar.xz && tar xf gdb-17.2.tar.xz
mkdir build && cd build
../gdb-17.2/configure --target=rx-elf --disable-gdb --disable-gdbserver --disable-gprofng \
  --disable-nls --disable-werror --disable-readline --without-zstd
make -j8 all-sim
cd /path/to/icr30_emulator
make GDB_SRC=/path/to/gdb-17.2 GDB_BUILD=/path/to/build
```

## Input images

Put the following files in `run/`. The firmware images (the first two) are not included in this repository.


| File                        | Contents                                                                                                                                                                                                            |
| --------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `run/r113.bin`              | CPU image (2 MiB; laid out as it sits in the upper code flash 0xFFE00000-0xFFFFFFFF, big endian). The default is firmware 1.13, extracted from the CPU region of Icom's official firmware update file `R30E113.dat` |
| `run/dsp/R30E113_dsp.bin`   | Boot image of the DSP (C5517). Extracted from the DSP region of the same `R30E113.dat` (the DSP of firmware 1.13 is version 1.03)                                                                                   |
| `run/dsp/R30E113_dsp_r.dis` | Disassembly listing of the DSP image, which c55sim uses to decode the instructions. Made with `python3 src/mkcoff.py run/dsp/R30E113_dsp.bin run/dsp` (uses the TI tools listed under Requirements)                 |
| `run/sd.img` (optional)     | microSD card image (MBR + FAT32), inserted if it exists. See [Usage](docs/usage.md) for how to make one                                                                                                                |
| `run/ee_normal.bin` etc.    | EEPROM (256KB). `python3 src/mkee.py run/r113.bin run/ee_normal.bin` makes one with the markers needed to boot in normal mode                                                                                       |

`R30E113.dat` is the firmware update file for the IC-R30 (Ver.1.13) that Icom distributes on its official website. Its CPU region and DSP region are not stored in runnable form, so they have to be extracted and restored into runnable images before use. How to do that is not covered by this repository. Follow the terms of use on the official website for the update file.


## Quick start

GUI:

```sh
uv run --with pillow --with numpy --with sounddevice python src/gui.py                 # no signal
uv run --with pillow --with numpy --with sounddevice python src/gui.py --sdr usb       # RTL-SDR
```

Command line:

```sh
./rxemu -n 2000000000 -l run/io.log -E run/ee.bin run/r113.bin
```

Automated tests of the receive path (about 25 s):

```sh
uv run --with numpy python src/rf_test.py
```

## Documentation

- [docs/usage.md](docs/usage.md): GUI, rxemu options and environment variables, CI-V, test signals
- [docs/internals.md](docs/internals.md): source files, memory map, how the radio is modeled, changes to c55sim, limitations

## Acknowledgments

This project grew out of the [DJ-X100 emulator](https://github.com/nikachu2012/djx100_emulator) by nikachu2012 and owes most of its foundations to it. Many thanks to its author.

- The C55x simulator (`src/c55/c55sim.*`), the signal generator (`src/siggen.py`), the DSP listing tools (`src/mkcoff.py`, `src/bootimg.py`) and the vendored ambe2-c decoder (`third_party/ambe2-c`) are taken from it. The mbelib-based D-STAR decoder (`third_party/mbelib`) comes from a fork of it.
- The overall design follows it: the level model of the receiver, the PC link handled at the level of the firmware, the fast paths, and the DSP thread with idle-loop skipping.

It also stands on GNU binutils-gdb (the RX simulator `sim/rx`), [mbelib](https://github.com/szechyjs/mbelib), [DSD](https://github.com/szechyjs/dsd) and ambe2-c. Thanks to their authors.

## License


| Part                                                                          | Origin                                                                         | License                      |
| ----------------------------------------------------------------------------- | ------------------------------------------------------------------------------ | ---------------------------- |
| Everything (except the vendored parts below)                                  | This project                                                                   | GPL-3.0-or-later (`LICENSE`) |
| `src/patches/` (changes to sim/rx) and the GDB sim/rx pulled in at build time | GNU binutils-gdb, Free Software Foundation                                     | GPL-3.0-or-later             |
| `src/c55/c55sim.*`, `src/siggen.py`, `src/mkcoff.py`, `src/bootimg.py`        | Copied from the DJ-X100 emulator (djx100\_emulator); `c55sim` is modified      | GPL-3.0-or-later             |
| `third_party/mbelib`                                                          | mbelib (only the 3600x2400 part, for D-STAR; `third_party/mbelib/VENDORED.md`) | ISC                          |
| `third_party/ambe2-c`                                                         | ambe2-c (`third_party/ambe2-c/VENDORED.md`)                                    | MIT                          |

## Disclaimer

Icom, IC-R30 and D-STAR are trademarks or registered trademarks of their respective owners. This project is not affiliated with or endorsed by Icom.
No firmware or other copyrighted material of Icom is distributed here; firmware addresses and behavior noted in the sources were found by analyzing the firmware for interoperability.
Japan's Radio Act (電波法) forbids disclosing or misusing the contents of communications not addressed to you - use the emulator accordingly.
