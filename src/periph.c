/* Dispatch of the RX64M peripheral registers, with minimal stubs.
   Unknown registers read back the value written, and the first access is logged. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "periph.h"
#include "sdr.h"
unsigned int get_reg (int id);

unsigned int cur_pc;
unsigned long long cur_step;
FILE *io_log;
int periph_enabled;
/* Environment variable WATCH=lo-hi (hex): range of RAM writes to watch */
unsigned int watch_lo = 1, watch_hi = 0;
/* Environment variable RWATCH=lo-hi (hex): range of RAM reads to watch */
unsigned int rwatch_lo = 1, rwatch_hi = 0;

void
watch_hit (unsigned int a, unsigned char v)
{
  if (periph_enabled)
    fprintf (stderr, "WATCH %08x <= %02x pc=%08x step=%llu\n", a, v, cur_pc, cur_step);
}

/* For logging first accesses (I/O space 0x80000-0xFFFFF and 0x7F0000-0x7FFFFF) */
static unsigned char seen_r[0x90000], seen_w[0x90000];
/* Every access within the range of the environment variable IOTRACE=lo-hi (hex) is logged */
static unsigned int trace_lo = 1, trace_hi = 0;

static int
traced (unsigned int a)
{
  static int init;
  if (!init)
    {
      const char *s = getenv ("IOTRACE");
      init = 1;
      if (s)
	sscanf (s, "%x-%x", &trace_lo, &trace_hi);
    }
  return a >= trace_lo && a <= trace_hi;
}

static unsigned int io_index (unsigned int a)
{
  if (a >= 0x80000 && a < 0x100000)
    return a - 0x80000;
  return 0x80000 + (a - 0x7f0000) % 0x10000;
}

/* PIDR=port:val[,..] (port is decimal 0-18, val is hex) sets the port inputs. Default 0xFF */
static unsigned char
pidr_value (int port)
{
  static unsigned char tab[19];
  static int init;
  if (!init)
    {
      const char *s = getenv ("PIDR");
      int p;
      unsigned int val;
      init = 1;
      memset (tab, 0xff, sizeof tab);
      while (s && sscanf (s, "%d:%x", &p, &val) == 2)
	{
	  if (p >= 0 && p < 19)
	    tab[p] = val;
	  s = strchr (s, ',');
	  if (s)
	    s++;
	}
    }
  return tab[port];
}

/* ADC=unit:ch:val[,..] (hex values) sets the A/D values.
   Defaults: AN002/AN003 (S12AD0) and AN117/AN120 (S12AD1) are 0xF00 (values that boot without a warning; the meaning of each channel is unidentified), others 0x800 */
static unsigned int
adc_value (int unit, int ch)
{
  static unsigned short tab[2][32];
  static int init;
  if (!init)
    {
      const char *s = getenv ("ADC");
      int u, c, i, j;
      unsigned int val;
      init = 1;
      for (i = 0; i < 2; i++)
	for (j = 0; j < 32; j++)
	  tab[i][j] = 0x800;
      tab[0][2] = tab[0][3] = tab[1][17] = tab[1][20] = 0xf00;
      while (s && sscanf (s, "%d:%d:%x", &u, &c, &val) == 3)
	{
	  if (u >= 0 && u < 2 && c >= 0 && c < 32)
	    tab[u][c] = val;
	  s = strchr (s, ',');
	  if (s)
	    s++;
	}
    }
  return (ch >= 0 && ch < 32) ? tab[unit][ch] : 0x800;
}

/* Level detection of the receiver (given by the SDR through rf_set).
   AN004 / AN005 = RSSI of chain 0 / chain 1 (`0xFFE99349`; 1/4 of the 10-bit value is compared with the factory calibration values),
   PC0 / PC1 = noise squelch output of chain 0 / chain 1 (Low = signal present; the firmware uses it to output audio and drive the S-meter) */
static int rf_on[2], rf_raw[2], rf_busy[2];

void
rf_set (int ch, unsigned int raw, int busy)
{
  rf_on[ch] = 1;
  rf_raw[ch] = raw;
  rf_busy[ch] = busy;
}

int
rf_open (int ch)
{
  return rf_on[ch] && rf_busy[ch];
}

static unsigned int
rf_adc (int unit, int ch, unsigned int v)
{
  if (unit == 0 && (ch == 4 || ch == 5) && rf_on[ch - 4])
    return rf_raw[ch - 4];
  /* AN000: read on every TPU3 interrupt (about 1.1kHz) during tone squelch. Returns the low band (CTCSS) of the FM detector output */
  if (unit == 0 && ch == 0 && rf_on[0])
    return sdr_tone_adc (0);
  return v;
}

static unsigned char
rf_port_read (int port, unsigned char v)
{
  int i;
  if (port == 12)   /* PC */
    for (i = 0; i < 2; i++)
      if (rf_on[i])
	v = rf_busy[i] ? (v & ~(1 << i)) : (v | (1 << i));
  return v;
}

int sw_reset;
static unsigned char last_swrr_hi;

/* Oscillator stop bits (1 = stopped). All are stopped after reset */
static unsigned char mosccr = 1, pllcr2 = 1, hococr = 1;

void
periph_write8 (unsigned int a, unsigned char v)
{
  if (a < 0x80000)
    return;   /* RWATCH range (RAM) */
  if (a == 0x80032)
    mosccr = v;
  else if (a == 0x8002a)
    pllcr2 = v;
  else if (a == 0x80036)
    hococr = v;
  if (io_log && (!seen_w[io_index (a)] || traced (a)))
    {
      seen_w[io_index (a)] = 1;
      fprintf (io_log, "W %08x <= %02x  pc=%08x step=%llu\n", a, v, cur_pc, cur_step);
    }
  timers_access (a, 1, v, NULL);
  sci_access (a, 1, v, NULL);
  sdhi_access (a, 1, v, NULL);
  faci_access (a, 1, v, NULL);
  /* SWRR (0x800C2, 16 bits) = A501h: software reset, which the update uses after copying the new image */
  if (a == 0x800c3 && v == 0x01 && last_swrr_hi == 0xa5)
    sw_reset = 1;
  if (a == 0x800c2)
    last_swrr_hi = v;
  if (a == 0x8c001 || a == 0x8c021)
    eeprom_port_write (a, v); /* PORT1 PDR/PODR: I2C EEPROM */
  if (a == 0x8201c && (v & 1))
    beep_start (); /* DMAC0 DMCNT: start of the beep transfer */
  if (a == 0x8c026 || a == 0x8c027)
    afbus_port_write (a, v); /* P6/P7: serial bus for the electronic volume etc. */
}

unsigned char
periph_read8 (unsigned int a, unsigned char stored)
{
  unsigned char v = stored;

  if (a < 0x80000)
    {
      fprintf (stderr, "RWATCH %08x => %02x pc=%08x step=%llu\n", a, v, cur_pc, cur_step);
      return v;
    }

  timers_access (a, 0, 0, &v);
  sci_access (a, 0, 0, &v);
  sdhi_access (a, 0, 0, &v);
  faci_access (a, 0, 0, &v);
  switch (a)
    {
    case 0x8003c: /* OSCOVFSR: set the stabilization flag only for oscillators that are running (the sub-clock and the LOCO for the IWDT are always stable) */
      v = 0x12 | ((mosccr & 1) ? 0 : 0x01) | ((pllcr2 & 1) ? 0 : 0x04) | ((hococr & 1) ? 0 : 0x08);
      break;
    case 0x8c290: /* RSTSR0: wake from deep software standby (DPSRSTF). Simulates a normal boot by the power key */
      if (!getenv ("COLDRESET"))
	v = 0x80;
      break;
    case 0x8c286: /* DPSIFR0: wake source bit1 (apparently the power key) */
      if (!getenv ("COLDRESET"))
	v = 0x02;
      break;
    case 0x89000: /* S12AD0 ADCSR: conversions complete immediately (ADST=0) */
    case 0x89100: /* S12AD1 ADCSR */
      v &= 0x7f;
      break;
    case 0x8c041: /* PORT1 PIDR: SDA/SCL of the I2C EEPROM */
      v = eeprom_port_read (0xff);
      break;
    default:
      break;
    }
  /* Port inputs (PIDR0-PIDRJ): 1 by pull-up when nothing is connected. Overridden with the environment variable PIDR=port:val,.. */
  if (a >= 0x8c040 && a <= 0x8c052 && a != 0x8c041)
    v = rf_port_read (a - 0x8c040, keys_port_read (a - 0x8c040, pidr_value (a - 0x8c040)));
  /* A/D data registers (ADDRn = 0x89020/0x89120 + 2n): the value comes from adc_value() */
  if ((a >= 0x89020 && a < 0x89060) || (a >= 0x89120 && a < 0x89160))
    {
      int unit = a >= 0x89100, ch = ((a & 0xff) - 0x20) / 2;
      unsigned int val = keys_adc (unit, ch, rf_adc (unit, ch, adc_value (unit, ch)));
      v = (a & 1) ? (val & 0xff) : (val >> 8);
    }

  if (io_log && (!seen_r[io_index (a)] || traced (a)))
    {
      seen_r[io_index (a)] = 1;
      fprintf (io_log, "R %08x => %02x  pc=%08x step=%llu r1=%08x\n", a, v, cur_pc, cur_step, (unsigned) get_reg (1));
    }
  return v;
}
