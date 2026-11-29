/* Bit-banged serial bus on P6/P7 (P60 = clock, P63 = data, MSB first, P72 / P73 = latches).
   The firmware sends settings such as the electronic volume here (send functions 0xFFED87E7 / 0xFFED890F).
   A device code is sent with P72 and the data for that device with P73. Known devices:
     0x9D electronic volume: [channel, attenuation]. Channel 2 = chain 0, 1 = chain 1. The attenuation is 0x09 at
          volume 39, 0x1D at 19 and 0x50 (mute) at 0. It is 0x50 while the squelch is closed and 0x1B during a key beep.
   The environment variable AFBUSLOG=FILE logs, at each latch, the bytes sent just before it. */
#include <stdio.h>
#include <stdlib.h>
#include "mem.h"
#include <math.h>
#include "periph.h"
#include "sdr.h"

static unsigned char p6 = 0xff, p7;
static unsigned int shift, nbits;
static unsigned char bytes[16];
static int nbytes;
static FILE *bus_log;
static int init;

static void
latch (int which)
{
  int i;
  if (bus_log)
    {
      fprintf (bus_log, "%llu P7%d", cur_step, which);
      for (i = 0; i < nbytes; i++)
	fprintf (bus_log, " %02X", bytes[i]);
      fprintf (bus_log, "\n");
      fflush (bus_log);
    }
  afbus_latch (which, bytes, nbytes);
  nbytes = 0;
  nbits = 0;
}

void
afbus_port_write (unsigned int a, unsigned char v)
{
  if (!init)
    {
      init = 1;
      if (getenv ("AFBUSLOG"))
	bus_log = fopen (getenv ("AFBUSLOG"), "w");
    }
  if (a == 0x8c026)
    {
      /* sample P63 on the rising edge of P60 */
      if (!(p6 & 1) && (v & 1))
	{
	  shift = (shift << 1) | ((v >> 3) & 1);
	  if (++nbits == 8)
	    {
	      if (nbytes < 16)
		bytes[nbytes++] = shift & 0xff;
	      nbits = 0;
	    }
	}
      p6 = v;
    }
  else
    {
      /* latch on the falling edge of P72 / P73 */
      if ((p7 & 4) && !(v & 4))
	latch (2);
      if ((p7 & 8) && !(v & 8))
	latch (3);
      p7 = v;
    }
}

static int dev;                                   /* device selected with P72 */
static int evol[4] = { 0x50, 0x50, 0x50, 0x50 };  /* electronic volume attenuation (per channel) */

void
afbus_latch (int which, const unsigned char *b, int n)
{
  if (which == 2 && n >= 1)
    dev = b[n - 1];
  else if (which == 3 && dev == 0x9d && n >= 2)
    evol[b[0] & 3] = b[1];
}

/* Attenuation -> gain. The maximum volume (0x09) is unity and 1 step is taken as 1 dB (what the values mean on the real radio is unconfirmed) */
static double
evol_gain (int v)
{
  return v >= 0x50 ? 0 : pow (10.0, -(v - 0x09) / 20.0);
}

/* Beep: the firmware uses DMAC0 to transfer a waveform table in RAM (the DMAC0 source DMSAR, DMCRA 16-bit words) to the D/A
   (DADR0 = 0x88040) repeatedly, once per CMT1 compare match (from 0xFFE91565 on a key press). The DMAC is not modeled; its output is rebuilt at 48 kHz */
static double beep_ph = -1;   /* number of transfers since the start (negative while stopped) */

/* 1 was written to DMCNT (start of a DMAC0 transfer) */
void
beep_start (void)
{
  beep_ph = 0;
}

static double
beep_sample (void)
{
  double ph = beep_ph;
  unsigned int src, n, cor, cks, rep;
  double fs, v;
  if (ph < 0)
    return 0;
  /* DMAC0 enabled, CMT1 running, activation source = CMT1 (29), CMT1 interrupt enabled (IER03 bit5; cleared here to stop: 0xFFE91108) */
  if (!(mem_get_qi (0x8201c) & 1) || !(mem_get_qi (0x88001) & 2) || mem_get_qi (0x87400) != 29
      || !(mem_get_qi (0x87203) & 0x20))
    return 0;
  src = mem_get_si (0x82000);
  n = mem_get_hi (0x8200a) & 0x3ff;   /* low part of DMCRA: block length */
  if (n == 0)
    n = 1024;
  cor = mem_get_hi (0x8800c);
  cks = mem_get_hi (0x88008) & 3;     /* CKS of CMCR1: PCLK / 8, 32, 128, 512 */
  fs = 60e6 / (8 << (2 * cks)) / (cor + 1);
  /* Repeat mode stops after DMCRB repeats (1024 if 0). This determines the length of the beep */
  rep = mem_get_hi (0x8200c) & 0x3ff;
  if (rep == 0)
    rep = 1024;
  if (ph >= (double) n * rep)
    {
      beep_ph = -1;
      return 0;
    }
  /* Linear interpolation between the table samples. The table (one sine period, typically 32 samples) is played at about 67 kHz;
     taking the nearest sample at 48 kHz made the index jump unevenly, which added aliasing products and made the beep sound harsh.
     On the radio the D/A output is smoothed by the analog path */
  {
    unsigned int i = (unsigned int) ph;
    double fr = ph - i;
    int s0 = (int) (mem_get_hi (src + 2 * (i % n)) & 0xfff) - 2048;
    int s1 = (int) (mem_get_hi (src + 2 * ((i + 1) % n)) & 0xfff) - 2048;
    v = (s0 + (s1 - s0) * fr) / 2048.0;
  }
  beep_ph = ph + fs / 48000.0;
  return v;
}

/* Mix the DSP audio (treated as chain 0) and the analog demodulated audio, each scaled by the electronic volume gain of its channel.
   The environment variable AFMUTE=0 ignores the electronic volume and outputs the DSP audio as is (for tests with IF files).
   The DSP audio (decoded D-STAR voice) has an RMS of about 500 / 32768 for speech, some 15 dB below analog FM speech, so it is
   multiplied by DSP_GAIN (default 4, +12 dB; peaks reach about 26000 and do not clip) before mixing. The DV / FM volume ratio on the real radio is unconfirmed */
short
audio_mix (short dsp)
{
  static int bypass = -1;
  static double dsp_gain = -1, ssi_gain = -1, af_gain = -1;
  double a, b, o;
  if (bypass < 0)
    bypass = getenv ("AFMUTE") && !atoi (getenv ("AFMUTE"));
  if (dsp_gain < 0)
    dsp_gain = getenv ("DSP_GAIN") ? atof (getenv ("DSP_GAIN")) : 4.0;
  if (af_gain < 0)
    af_gain = getenv ("AF_GAIN") ? atof (getenv ("AF_GAIN")) : 4.0;
  if (ssi_gain < 0)
    ssi_gain = getenv ("SSI_GAIN") ? atof (getenv ("SSI_GAIN")) : 8.0;
  /* The analog FM / AM audio only passes while the noise squelch of the chain is open or the SQL key (monitor) is held. The firmware
     opens the volume of chains 2 and 1 for every beep (start-up tune, key beeps) whatever the squelch says, so without this the
     demodulated noise leaked out with each beep. sdr_audio() is still called so that its queue keeps pace */
  int mon = key_down (33);
  double an0 = sdr_audio (0), an1 = sdr_audio (1);
  a = dsp / 32768.0 * dsp_gain + (rf_open (0) || mon ? an0 : 0);
  ssi_rec_push (a);   /* the voice recorder takes the received audio before the volume, without beeps */
  /* the received audio sounded quieter than the beeps and the playback of recordings: AF_GAIN (default 4, +12 dB; unconfirmed on
     the real radio) is applied to it here, after the recorder tap, so that recordings keep their level */
  a *= af_gain;
  /* playback of recordings and the voice announcements come through the same volume. The firmware sends the announcements at
     about -38 dBFS and sets the volume to 0x27 for them, which is barely audible with the 1 dB / step assumed here, so the SSI
     audio is amplified by SSI_GAIN (default 8, +18 dB; the gain on the real radio is unconfirmed) */
  a += ssi_play_sample () * ssi_gain + beep_sample () * 0.5;
  b = (rf_open (1) || mon ? an1 : 0) * af_gain;
  o = bypass ? a + b : a * evol_gain (evol[2]) + b * evol_gain (evol[1]);
  o *= 32767.0;
  return (short) (o > 32767 ? 32767 : o < -32768 ? -32768 : o);
}
