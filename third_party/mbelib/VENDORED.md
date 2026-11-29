# mbelib (vendored, D-STAR only)

Decoder for D-STAR voice frames (AMBE 2400 + FEC 1200, 72 bits). The IC-R30 DSP decodes the voice inside the DSP, but its
synthesis stage does not run correctly in c55sim (the pitch and the harmonic frequencies are off), so `src/c55/r30dsp.cpp`
replaces the output of the synthesis stage with this.

* Copied as is from `third_party/mbelib` of the DJ-X100 emulator (djx100_emulator in the same parent directory).
* Origin: commit 9a04ed5 of https://github.com/szechyjs/mbelib. `mbelib.c`, `mbelib.h`, `mbelib_const.h`, `ecc.c`, `ecc_const.h`,
  `ambe3600x2400.c`, `ambe3600x2400_const.h` and `COPYRIGHT` are unmodified.
* `dstar.c` / `dstar.h` (added in the DJ-X100 emulator): gather the above into a single translation unit, reorder the 72 bits
  with the tables of DSD (https://github.com/szechyjs/dsd, `dstar_const.h`, ISC) and decode with `mbe_processAmbe3600x2400Frame`.
* License: ISC (`COPYRIGHT`).
