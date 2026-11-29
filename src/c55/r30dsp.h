// r30dsp - C interface of the IC-R30 DSP board model
#pragma once
#include <stdio.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    unsigned dsp_pc;
    unsigned long long cycles, insns;
    int halted, idle;
    unsigned long long mcbsp_frames, audio_samples;
    char error[256];
} r30dsp_stat;

// Returns 0 or an error string
const char *r30dsp_init(const char *bin, const char *dis, const char *iolog);
void r30dsp_run(unsigned long long cycles);
void r30dsp_status(r30dsp_stat *s);
void r30dsp_report(FILE *f);
// Send one byte from the CPU's SCI1 (clock-synchronous master) and get the byte the DSP's McSPI returns
int r30dsp_spi_xfer(int b);
// IF input: called for every McBSP frame; fills pair[0] = receive chain 0 and pair[1] = chain 1 with 12-bit samples (0..4095)
typedef void (*r30dsp_if_fn)(void *user, uint16_t pair[2]);
void r30dsp_set_if_source(r30dsp_if_fn fn, void *user);
// Function called for every I2S3 audio sample (returns the processed output; used to mix in external analog audio)
void r30dsp_set_audio_mix(short (*fn)(short));
// Run the DSP in a separate thread. From then on r30dsp_set_target() reports the CPU time (in DSP cycles)
void r30dsp_start_thread(void);
// Advance to an absolute time in DSP cycles (for sequential execution)
void r30dsp_run_to(unsigned long long t);
void r30dsp_set_target(unsigned long long cycles);
// Source function for the values fed to the I2S3 receive (48kHz left / right; the DSP reads 0x2B29 / 0x2B2D)
typedef void (*r30dsp_rx_fn)(void *user, int16_t pair[2]);
void r30dsp_set_rx_source(r30dsp_rx_fn fn, void *user);
// Take out the audio (48kHz) the DSP sent on I2S3. Returns the number of samples
int r30dsp_audio(int16_t *out, int max);
// Close the WAV (DSP_WAV)
void r30dsp_close(void);

#ifdef __cplusplus
}
#endif
