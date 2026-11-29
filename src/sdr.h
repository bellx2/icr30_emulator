// sdr - converts SDR IQ into the IF input of the IC-R30 DSP
#pragma once
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

// spec: "wav:path" (or the path of a WAV), "tcp:host:port" (rtl_tcp), "usb" / "usb:N" (RTL-SDR)
// gain_db: tuner AGC if NAN. Returns 0 on success
int sdr_open(const char *spec, double gain_db);
// Report the receive frequency (Hz) the firmware tuned to
void sdr_set_freq(int ch, double hz);
// Report the channel's mode (the firmware's mode number). This changes the carrier position in the IF
void sdr_set_mode(int ch, int mode);
// IF sample source function to pass to r30dsp_set_if_source()
void sdr_if_pair(void *user, uint16_t pair[2]);
void sdr_report(FILE *f);
// Latest samples for the spectrum display (which 0 = whole band, 1 / 2 = channel of chain 0 before / after the filter). Returns the number of pairs
int sdr_spec(int which, float *out, int n, double *rate, double *center);
// Start an IQ recording (iq_<datetime>_<centerHz>Hz.wav in dir). Stops if dir is NULL. Returns the path created
const char *sdr_iqrec(const char *dir);
// While McBSP is stopped, process IQ in step with the simulation time (seconds)
void sdr_pump(double t_sec);
// Receive level of the channel (dBm, about -127 with noise only) and SNR (dB). 0 if not measured yet
int sdr_level(int ch, double *dbm, double *snr_db);
// Take one sample of the demodulated analog FM/AM audio (48kHz, +/-1). 0 if there is none
float sdr_audio(int ch);
// A/D value for tone (CTCSS) detection (AN000; 12 bits, centered on 0x800, FM deviation of 1Hz = -1 LSB, low-pass filtered)
unsigned int sdr_tone_adc(int ch);
// FM detector output (48kHz, left = chain 0, right = chain 1). Passed to r30dsp_set_rx_source()
void sdr_det_pair(void *user, int16_t pair[2]);

#ifdef __cplusplus
}
#endif
