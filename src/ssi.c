/* SSI0 (0x8A500) with its two free-running DMAC channels: the voice recorder and its playback.
   The firmware sets SSI0 as a slave (the clock comes from outside), 16-bit data, and lets DMAC5 copy every received longword
   from SSIFRDR into the 4 KiB ring 0x7F000 while DMAC4 sends the ring 0x7E000 to SSIFTDR. The recorder reads the ring up to
   DMAC5's DMDAR (0xFFEEA9C3), keeps every third longword (counter 0x2643B) and writes 8 kHz 16-bit mono WAV files (the player
   divides the data length by 16000 bytes / s), so the SSI runs at 24 kHz. Playback and the voice announcements (power key) are
   sent the same way, each 8 kHz sample written three times.
   The SSI peer is not modeled: the received audio (before the volume, without beeps) is fed in at 24 kHz, low-passed below 4 kHz
   so that the firmware's plain 1-in-3 decimation does not alias, and the samples the firmware sends are mixed into the output. */
#include <math.h>
#include <stdatomic.h>
#include "mem.h"
#include "periph.h"

#define SSICR 0x8a500
#define DMAC4 0x82100            /* transmit: ring 0x7E000 -> SSIFTDR */
#define DMAC5 0x82140            /* receive: SSIFRDR -> ring 0x7F000 */
#define RATE 24000
#define ICLK 120000000ULL

/* single producer / single consumer rings between the audio thread (48 kHz) and the CPU thread (24 kHz) */
#define RN 4096
static short rec_q[RN], play_q[RN];
static atomic_uint rec_w, rec_r, play_w, play_r;

static void
put (short *q, atomic_uint *w, atomic_uint *r, short v)
{
  unsigned int i = atomic_load (w);
  if (i - atomic_load (r) < RN)
    {
      q[i % RN] = v;
      atomic_store (w, i + 1);
    }
}

static int
get (short *q, atomic_uint *w, atomic_uint *r, short *v)
{
  unsigned int i = atomic_load (r);
  if (i == atomic_load (w))
    return 0;
  *v = q[i % RN];
  atomic_store (r, i + 1);
  return 1;
}

/* Low-pass FIR for the 48 kHz <-> 24 kHz conversions: windowed sinc, cut-off 3.6 kHz (the recorder keeps 8 kHz), unity gain at DC */
#define NT 64
static double fir[NT];

static void
fir_init (void)
{
  double sum = 0;
  int i;
  for (i = 0; i < NT; i++)
    {
      double x = i - (NT - 1) / 2.0, w = 0.54 - 0.46 * cos (2 * M_PI * i / (NT - 1));
      fir[i] = (x == 0 ? 2 * 3600.0 / 48000 : sin (2 * M_PI * 3600.0 / 48000 * x) / (M_PI * x)) * w;
      sum += fir[i];
    }
  for (i = 0; i < NT; i++)
    fir[i] /= sum;
}

/* Audio thread, every 48 kHz sample: the received audio (-1..1) is low-passed and decimated to 24 kHz for the recorder */
void
ssi_rec_push (double v)
{
  static double h[NT];
  static int pos, n;
  double acc = 0;
  int i;
  if (fir[0] == 0)
    fir_init ();
  h[pos] = v;
  pos = (pos + 1) % NT;
  if (++n < 2)
    return;
  n = 0;
  for (i = 0; i < NT; i++)
    acc += fir[i] * h[(pos + i) % NT];
  acc *= 32767;
  put (rec_q, &rec_w, &rec_r, (short) (acc > 32767 ? 32767 : acc < -32768 ? -32768 : acc));
}

/* Audio thread, every 48 kHz sample: the 24 kHz samples the firmware plays, interpolated to 48 kHz (zero stuffing + the same FIR) */
double
ssi_play_sample (void)
{
  static double h[NT];
  static int pos, n;
  double acc = 0;
  int i;
  if (fir[0] == 0)
    fir_init ();
  if (n++ % 2 == 0)
    {
      static short last;
      short s;
      if (get (play_q, &play_w, &play_r, &s))
	last = s;
      h[pos] = last / 32768.0 * 2;
    }
  else
    h[pos] = 0;
  pos = (pos + 1) % NT;
  for (i = 0; i < NT; i++)
    acc += fir[i] * h[(pos + i) % NT];
  return acc;
}

/* Next address of a channel whose address mode is "increment within a 2^ARA-byte ring" (DMAMD.SARA / DARA) */
static unsigned int
ring_next (unsigned int a, int ara)
{
  unsigned int m = ara ? (1u << ara) - 1 : 0xffffffff;
  return (a & ~m) | ((a + 4) & m);
}

/* CPU thread (from timers_tick): one SSI frame every 1/24000 s */
void
ssi_tick (unsigned long long now)
{
  static unsigned long long next;
  unsigned int cr;
  if (now < next)
    return;
  next = now + ICLK / RATE;
  cr = mem_get_si (SSICR);
  if ((cr & 1) && (mem_get_qi (DMAC5 + 0x1c) & 1))   /* REN, DMAC5 DTE */
    {
      static short s;
      static int primed;
      unsigned int dar = mem_get_si (DMAC5 + 0x04);
      /* the audio thread runs a little behind or ahead of the CPU: start reading once some samples are queued and repeat the
         last sample when the queue runs dry, so that no gaps are written */
      if (atomic_load (&rec_w) - atomic_load (&rec_r) >= 64)
	primed = 1;
      if (!primed || !get (rec_q, &rec_w, &rec_r, &s))
	primed = 0;
      mem_put_si (dar, (unsigned short) s << 16 | (unsigned short) s);   /* the recorder takes the upper (or lower) half */
      mem_put_si (DMAC5 + 0x04, ring_next (dar, mem_get_hi (DMAC5 + 0x14) & 0x1f));
    }
  if ((cr & 2) && (mem_get_qi (DMAC4 + 0x1c) & 1))   /* TEN, DMAC4 DTE */
    {
      unsigned int sar = mem_get_si (DMAC4 + 0x00);
      put (play_q, &play_w, &play_r, (short) (mem_get_si (sar) >> 16));
      mem_put_si (DMAC4 + 0x00, ring_next (sar, (mem_get_hi (DMAC4 + 0x14) >> 8) & 0x1f));
    }
}
