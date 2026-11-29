/* Decoder for D-STAR voice frames (AMBE 2400 + FEC 1200, 72 bits). Uses the 3600x2400 of mbelib (dstar.c) */
#ifndef DSTAR_H
#define DSTAR_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct dstar_decoder dstar_decoder;

dstar_decoder *dstar_new(void);
void dstar_free(dstar_decoder *d);
void dstar_reset(dstar_decoder *d);
/* air: the 9 on-air bytes (each byte is sent LSB first). Returns the number of bits corrected by the FEC */
int dstar_decode(dstar_decoder *d, const uint8_t air[9], int16_t pcm[160]);

#ifdef __cplusplus
}
#endif
#endif
