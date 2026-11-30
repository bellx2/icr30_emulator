# ambe2-c (vendored, AMBE+ / AMBE+2 decoder)

Decoder for the voice frames of D-STAR (AMBE+ 2400 bps behind the 3600x2450 FEC and D-STAR's own interleave) and of DCR / NXDN
etc. (AMBE+2 3600x2450), 72 bits with FEC each. The IC-R30 DSP decodes the voice inside the DSP, but its synthesis stage does
not run correctly in c55sim, so `src/c55/r30dsp.cpp` replaces the output of the synthesis stage with this.

* Copied as is from `third_party/ambe2-c` of the DJ-X100 emulator (https://github.com/nikachu2012/djx100_emulator, commit 7e1487d).
* Origin: commit 70e32cb of `https://github.com/tallcat4/ambe2-c` (no longer reachable as of November 2026). Only `decoder/include`, `decoder/src` and the licenses are kept.
* Change made in the DJ-X100 emulator (carried over as is): `layer2()` / `layer2x()` in `decoder/src/ambeplus.c` read
  cos(pi k (l + 0.5) / L) from a table that is built once (the synthesis result is bit-identical).
* `decoder/src/mbelib_compat.c` (the mbelib-compatible API) is left out of the build here: it is not used.
* License: MIT (`LICENSE`, `decoder/LICENSE`).
