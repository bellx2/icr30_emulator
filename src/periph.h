#ifndef PERIPH_H
#define PERIPH_H
#include <stdio.h>

extern unsigned int cur_pc;
extern unsigned long long cur_step;
extern FILE *io_log;
extern int periph_enabled;
extern unsigned int watch_lo, watch_hi, rwatch_lo, rwatch_hi;

/* Whether an address is handled by the peripheral model (I/O areas, RWATCH range). Inline: it runs on every memory access */
static inline int
periph_is_io (unsigned int a)
{
  return periph_enabled
    && ((a >= 0x80000 && a < 0x100000) || (a >= 0x7f0000 && a < 0x800000) || a == 0x7e0000 || a == 0x7e0001
	|| (a >= rwatch_lo && a <= rwatch_hi));
}
void periph_write8 (unsigned int a, unsigned char v);
unsigned char periph_read8 (unsigned int a, unsigned char stored);

void eeprom_init (const char *path);
void eeprom_save (const char *path);
void eeprom_port_write (unsigned int a, unsigned char v);
unsigned char eeprom_port_read (unsigned char stored);

void timers_tick (unsigned long long now);
int icu_accept (void);
int timers_access (unsigned int a, int write, unsigned char v, unsigned char *out);

void icu_report (void);

void icu_raise (int vec);
void sci_tick (unsigned long long now);
int sci_access (unsigned int a, int write, unsigned char v, unsigned char *out);
unsigned int sci_group_bl0 (void);
void sci_rx_push (int ch, const char *d, int n);
/* gps.c: built-in GPS module (the peer of SCI2) */
void gps_tx (unsigned char v);
void gps_tick (unsigned long long now);

int key_index (const char *name);
void key_set (int idx, int down);
/* keys.c: 1 while the key is held */
int key_down (int idx);
unsigned char keys_port_read (int port, unsigned char v);
void keys_init (void);
void enc_turn (int steps);
unsigned int keys_adc (int unit, int ch, unsigned int v);
void keys_tick (double now_ms);

#endif

/* afbus.c */
void afbus_port_write (unsigned int a, unsigned char v);
/* Bytes received when a latch occurs (interpreted on the audio side) */
void afbus_latch (int which, const unsigned char *b, int n);
/* periph.c: level detection of the receiver. raw = A/D value of AN004/AN005 (10 bits), busy = the noise squelch is open */
void rf_set (int ch, unsigned int raw, int busy);
/* periph.c: 1 while the noise squelch of the chain is open (the SDR measured a signal, or SQL is OPEN) */
int rf_open (int ch);
/* afbus.c: mix the analog audio, passed through the electronic volume, into the DSP audio (I2S3, 48kHz) */
short audio_mix (short dsp);
/* keys.c: schedule a dial turn */
void enc_at (double t_ms, int steps);
/* faci.c: code flash erase / program for the firmware update; -F keeps the code flash in a file */
int faci_access (unsigned int a, int write, unsigned char v, unsigned char *out);
void faci_load (const char *path);
void faci_save (void);
/* periph.c: 1 once the firmware has written SWRR = A501h (software reset) */
extern int sw_reset;
/* sdhi.c: SD card (SDHI + DMAC channel 2) backed by an image file */
void sdhi_init (const char *path);
int sdhi_access (unsigned int a, int write, unsigned char v, unsigned char *out);
/* ssi.c: SSI0 + DMAC4 / DMAC5 for the voice recorder (8 kHz) */
void ssi_tick (unsigned long long now);
void ssi_rec_push (double v);
double ssi_play_sample (void);
/* fast.c: fast paths for heavy routines. At an entry, runs it and returns the equivalent instruction count */
unsigned int fastpath (unsigned int addr);
/* afbus.c: start of a DMAC0 transfer (beep) */
void beep_start (void);
/* civ.c: CI-V (PC link) */
extern int civ_interactive;
void civ_inject (const unsigned char *d, int n);
void civ_poll (void);
void civ_hook (unsigned int addr);
