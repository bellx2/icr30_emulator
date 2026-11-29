# mbelib (vendored, D-STAR only)

Decoder for D-STAR voice frames (AMBE 2400 + FEC 1200, 72 bits). The IC-R30 DSP decodes the voice inside the DSP, but its
synthesis stage does not run correctly in c55sim (the pitch and the harmonic frequencies are off), so `src/c55/r30dsp.cpp`
replaces the output of the synthesis stage with this.

* Copied from `third_party/mbelib` of a fork of the DJ-X100 emulator (https://github.com/bellx2/djx100_emulator, commit af32d54
  on its `emu-fixes` branch). The DJ-X100 emulator itself (https://github.com/nikachu2012/djx100_emulator) does not include mbelib.
* Origin: commit 9a04ed5 of https://github.com/szechyjs/mbelib. `mbelib.c`, `mbelib.h`, `mbelib_const.h`, `ecc.c`, `ecc_const.h`,
  `ambe3600x2400.c`, `ambe3600x2400_const.h` and `COPYRIGHT` are unmodified.
* `dstar.c` / `dstar.h` (added in that fork; here only their comments are translated into English): gather the above into a
  single translation unit, reorder the 72 bits with the tables of DSD (https://github.com/szechyjs/dsd, `dstar_const.h`, ISC)
  and decode with `mbe_processAmbe3600x2400Frame`.
* License: ISC (`COPYRIGHT`).
