/* Key input model.
   Key matrix in normal operation: the firmware selects rows 1-9 (a single Low bit in RAM 0x25089; 0x00 selects all rows,
   0xFF with 0x25088 bit0=0 selects row 9; driven through a port expander) and reads columns a=PJ3, b=PG0, c=PG1 (Low = pressed).
   Key names are k<row><column> (k1a to k9c).
   Resistor-ladder keys: the firmware tells three keys apart by the value of AN120 (S12AD1 ch20) (x1 to x3).
   The resistor-ladder keys are x1 = VOL-, x2 = VOL+ (x3 is unknown). SQL key: PG2 (sql, Low = pressed; the squelch stays open while it is held).
   Inputs used only at boot: PG3 / PG6 (g3 / g6).
   Power key: P31 (pwr, Low = pressed). After waking from deep standby, the radio boots if the key is still held.
   Dial: P64 = phase A, P65 = phase B (read at `0xFFE96BFD`). 1 click = 2 steps of A/B (11->01->00->10 is forward).
   The firmware accelerates when the dial is turned fast, so each step takes 40ms by default (environment variable ENC_MS). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mem.h"
#include "periph.h"

#define NKEYS (27 + 3 + 4)
/* 0-26: k1a..k9c (row*3+column), 27-29: x1..x3, 30: g3, 31: g6, 32: pwr, 33: sql */
static unsigned char pressed[NKEYS];

int
key_index (const char *name)
{
  if (name[0] == 'k' && name[1] >= '1' && name[1] <= '9' && name[2] >= 'a' && name[2] <= 'c' && !name[3])
    return (name[1] - '1') * 3 + (name[2] - 'a');
  if (name[0] == 'x' && name[1] >= '1' && name[1] <= '3' && !name[2])
    return 27 + name[1] - '1';
  if (!strcmp (name, "g3"))
    return 30;
  if (!strcmp (name, "g6"))
    return 31;
  if (!strcmp (name, "pwr"))
    return 32;
  if (!strcmp (name, "sql"))
    return 33;
  return -1;
}

static const char *
key_name (int idx)
{
  static char b[8];
  if (idx < 27)
    snprintf (b, sizeof b, "k%d%c", idx / 3 + 1, 'a' + idx % 3);
  else if (idx < 30)
    snprintf (b, sizeof b, "x%d", idx - 26);
  else
    snprintf (b, sizeof b, "%s", idx == 30 ? "g3" : idx == 31 ? "g6" : idx == 32 ? "pwr" : "sql");
  return b;
}

void
key_set (int idx, int down)
{
  if (idx >= 0 && idx < NKEYS)
    pressed[idx] = down != 0;
}

int
key_down (int idx)
{
  return idx >= 0 && idx < NKEYS && pressed[idx];
}

/* Bits of the selected rows (bit0-8 = rows 1-9) */
static unsigned int
active_rows (void)
{
  unsigned int mask = mem_get_qi (0x25089), en = mem_get_qi (0x25088) & 1;
  if (mask == 0x00)
    return 0x1ff;
  if (mask == 0xff)
    return en ? 0 : 0x100;
  return ~mask & 0xff;
}

/* Whether a key is pressed in column col (0=a,1=b,2=c) on a selected row */
static int
col_low (int col)
{
  unsigned int rows = active_rows ();
  int r;
  for (r = 0; r < 9; r++)
    if ((rows >> r & 1) && pressed[r * 3 + col])
      return 1;
  return 0;
}

/* Dial: number of pending steps and the current phase (0..3) */
static int enc_pending, enc_phase;
static double enc_last_ms, enc_ms = 40;
static const unsigned char enc_ab[4] = { 3, 2, 0, 1 };   /* bit0 = A, bit1 = B */

/* Turn by steps clicks (negative = reverse) */
void
enc_turn (int steps)
{
  enc_pending += 2 * steps;
}

/* Apply the key state to a port input (a value that is already pulled up) */
unsigned char
keys_port_read (int port, unsigned char v)
{
  if (port == 16)   /* PG */
    {
      if (col_low (1))
	v &= ~0x01;
      if (col_low (2))
	v &= ~0x02;
      if (pressed[30] && (active_rows () & 0x1ff))
	v &= ~0x08;
      if (pressed[31])
	v &= ~0x40;
      if (pressed[33])
	v &= ~0x04;
    }
  else if (port == 18)   /* PJ */
    {
      if (col_low (0))
	v &= ~0x08;
    }
  else if (port == 6)   /* P6: dial */
    {
      unsigned char ab = enc_ab[enc_phase];
      v = (v & ~0x30) | ((ab & 1) ? 0x10 : 0) | ((ab & 2) ? 0x20 : 0);
    }
  else if (port == 3)   /* P3 */
    {
      if (pressed[32])
	v &= ~0x02;
    }
  return v;
}

/* Resistor-ladder keys: replace the AN120 value while one is pressed (the values can be changed with the environment variable XKEY_ADC=v1,v2,v3) */
unsigned int
keys_adc (int unit, int ch, unsigned int v)
{
  static unsigned int lv[3] = { 613, 746, 503 };
  static int init;
  int i;
  if (!init)
    {
      init = 1;
      if (getenv ("XKEY_ADC"))
	sscanf (getenv ("XKEY_ADC"), "%u,%u,%u", &lv[0], &lv[1], &lv[2]);
    }
  if (unit == 1 && ch == 20)
    for (i = 0; i < 3; i++)
      if (pressed[27 + i])
	return lv[i];
  return v;
}

/* Schedule: KEYS=t_ms:name:duration_ms[,..]. Press and release at simulation times (ms) */
struct key_ev { double t; int idx, down; };
static struct key_ev evs[256];
static int nev, next_ev;

static int
cmp_ev (const void *a, const void *b)
{
  double d = ((const struct key_ev *) a)->t - ((const struct key_ev *) b)->t;
  return d < 0 ? -1 : d > 0;
}

/* Schedule: ENC=t_ms:steps[,..] */
struct enc_ev { double t; int steps; };
static struct enc_ev encs[64];
static int nenc, next_enc;

/* Add a scheduled dial turn of steps at t_ms (must be called in time order) */
void
enc_at (double t_ms, int steps)
{
  if (nenc < 64)
    encs[nenc++] = (struct enc_ev) { t_ms, steps };
}

void
keys_init (void)
{
  const char *e = getenv ("ENC");
  if (getenv ("ENC_MS"))
    enc_ms = atof (getenv ("ENC_MS"));
  while (e && nenc < 64 && sscanf (e, "%lf:%d", &encs[nenc].t, &encs[nenc].steps) == 2)
    {
      nenc++;
      e = strchr (e, ',');
      if (e)
	e++;
    }
  const char *s = getenv ("KEYS");
  char name[16];
  double t, dur;
  while (s && nev < 254 && sscanf (s, "%lf:%15[^:]:%lf", &t, name, &dur) == 3)
    {
      int idx = key_index (name);
      if (idx < 0)
	fprintf (stderr, "KEYS: unknown key %s\n", name);
      else
	{
	  evs[nev++] = (struct key_ev) { t, idx, 1 };
	  evs[nev++] = (struct key_ev) { t + dur, idx, 0 };
	}
      s = strchr (s, ',');
      if (s)
	s++;
    }
  qsort (evs, nev, sizeof evs[0], cmp_ev);
}

void
keys_tick (double now_ms)
{
  /* the dial advances one step every enc_ms */
  if (enc_pending && now_ms - enc_last_ms >= enc_ms)
    {
      enc_last_ms = now_ms;
      if (enc_pending > 0)
	{
	  enc_phase = (enc_phase + 1) & 3;
	  enc_pending--;
	}
      else
	{
	  enc_phase = (enc_phase + 3) & 3;
	  enc_pending++;
	}
    }
  while (next_enc < nenc && encs[next_enc].t <= now_ms)
    {
      enc_turn (encs[next_enc].steps);
      fprintf (stderr, "ENC %+d at %.0f ms\n", encs[next_enc].steps, now_ms);
      next_enc++;
    }
  while (next_ev < nev && evs[next_ev].t <= now_ms)
    {
      key_set (evs[next_ev].idx, evs[next_ev].down);
      fprintf (stderr, "KEY %s %s at %.0f ms\n", key_name (evs[next_ev].idx), evs[next_ev].down ? "down" : "up", now_ms);
      next_ev++;
    }
}
