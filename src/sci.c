/* Simplified model of the RX64M SCI (non-FIFO, asynchronous / clock-synchronous).
   TXI on the TDR->TSR transfer, TEND when one byte has been sent (TEI of group BL0 if TEIE), and
   in clock-synchronous mode with RE enabled, one byte is received along with the transmission and RXI is raised. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "periph.h"
#include "c55/r30dsp.h"

extern int dsp_enabled;

struct sci
{
  unsigned int base;
  int rxi, txi;              /* interrupt vectors (0=unused) */
  unsigned char smr, brr, scr, semr;
  unsigned char tdr, rdr;
  int tdr_full, shifting, tend, rdrf;
  unsigned long long start_at;   /* asynchronous: time at which TDR moves into the free transmitter */
  unsigned char tsr;
  unsigned long long done_at;
  FILE *log;
  /* asynchronous receive queue (bytes arriving from the peer) */
  unsigned char rxq[1024];
  int rxh, rxt;
  unsigned long long rx_at;
};

/* Vectors confirmed from the handler layout of the RX64M (SCI0-2: 58-63, SCI6: 86/87) */
static struct sci sci[13] = {
  { 0x8a000, 58, 59 }, { 0x8a020, 60, 61 }, { 0x8a040, 62, 63 }, { 0x8a060, 0, 0 },
  { 0x8a080, 0, 0 }, { 0x8a0a0, 0, 0 }, { 0x8a0c0, 86, 87 }, { 0x8a0e0, 0, 0 },
  { 0x8a100, 0, 0 }, { 0x8a120, 0, 0 }, { 0x8a140, 0, 0 }, { 0x8a160, 0, 0 },
  { 0x8b300, 0, 0 },
};
static unsigned long long now_cycle;
static unsigned int grp_tei;     /* TEI bits of GRPBL0 */
static unsigned char sync_rx_value = 0xff;  /* the peer has nothing to send */

static struct sci *
find (unsigned int a, unsigned int *off)
{
  int i;
  for (i = 0; i < 13; i++)
    if (a >= sci[i].base && a < sci[i].base + 0x20)
      {
	*off = a - sci[i].base;
	return &sci[i];
      }
  return NULL;
}

static int
chan (struct sci *s)
{
  return s - sci;
}

/* Transfer time of one byte (ICLK cycles). Computed with PCLKB=ICLK/2 */
static unsigned long long
byte_cycles (struct sci *s)
{
  int sync = (s->smr & 0x80) != 0;
  unsigned long long bit = (unsigned long long) (s->brr + 1) << (2 * (s->smr & 3));
  bit *= sync ? 4 : 32;          /* in PCLK units */
  if (!sync && (s->semr & 0x10))
    bit /= 2;                    /* ABCS */
  if (s->semr & 0x40)
    bit /= 2;                    /* BGDM */
  return bit * 2 * (sync ? 8 : 10);
}

static void
update_tei (struct sci *s)
{
  int n = chan (s);
  if (n < 8)
    {
      unsigned int bit = 1u << (2 * n);
      if (s->tend && (s->scr & 0x04))
	grp_tei |= bit;
      else
	grp_tei &= ~bit;
    }
}

/* Log the transmitted and received bytes to DIR/sciN.log only when the environment variable SCILOG=DIR is given
   (SCI1 is the SPI link to the DSP and very busy, so nothing is written by default; the fflush per byte was taking 20% of the run time) */
static void
log_byte (struct sci *s, const char *dir, unsigned char v)
{
  static int on = -1;
  if (on < 0)
    on = getenv ("SCILOG") != NULL;
  if (!on)
    return;
  if (!s->log)
    {
      char name[256];
      snprintf (name, sizeof name, "%s/sci%d.log", getenv ("SCILOG"), chan (s));
      s->log = fopen (name, "w");
    }
  if (s->log)
    fprintf (s->log, "%llu %s %02x\n", cur_step, dir, v);
}

static void
start_shift (struct sci *s)
{
  s->tsr = s->tdr;
  s->tdr_full = 0;
  s->shifting = 1;
  s->tend = 0;
  s->done_at = now_cycle + byte_cycles (s);
  log_byte (s, "TX", s->tsr);
  if (chan (s) == 2)
    gps_tx (s->tsr);
  update_tei (s);
  if ((s->scr & 0x80) && s->txi)
    icu_raise (s->txi);          /* TDR became empty */
}

void
sci_tick (unsigned long long now)
{
  int i;
  now_cycle = now;
  gps_tick (now);
  for (i = 0; i < 13; i++)
    {
      struct sci *s = &sci[i];
      /* asynchronous receive: one byte into RDR per byte time. Waits until the previous byte has been read (overrun is not simulated) */
      if (s->rxh != s->rxt && !(s->smr & 0x80) && (s->scr & 0x10) && !s->rdrf && now >= s->rx_at)
	{
	  s->rdr = s->rxq[s->rxh];
	  s->rxh = (s->rxh + 1) % sizeof s->rxq;
	  s->rdrf = 1;
	  log_byte (s, "RX", s->rdr);
	  s->rx_at = now + byte_cycles (s);
	  if ((s->scr & 0x40) && s->rxi)
	    icu_raise (s->rxi);
	}
      if (!s->shifting && s->tdr_full && !(s->smr & 0x80) && (s->scr & 0x20) && now >= s->start_at)
	start_shift (s);
      if (!s->shifting || now < s->done_at)
	continue;
      s->shifting = 0;
      if ((s->smr & 0x80) && (s->scr & 0x10))
	{
	  /* clock-synchronous: receive along with the transmission. SCI1 is connected to the DSP's McSPI */
	  s->rdr = (i == 1 && dsp_enabled) ? r30dsp_spi_xfer (s->tsr) : sync_rx_value;
	  s->rdrf = 1;
	  if ((s->scr & 0x40) && s->rxi)
	    icu_raise (s->rxi);
	}
      if (s->tdr_full)
	start_shift (s);
      else
	{
	  s->tend = 1;
	  update_tei (s);
	}
    }
}

/* Queue a byte received from the peer (anything that overflows is discarded) */
void
sci_rx_push (int ch, const char *d, int n)
{
  struct sci *s = &sci[ch];
  int i;
  for (i = 0; i < n; i++)
    {
      int t = (s->rxt + 1) % sizeof s->rxq;
      if (t == s->rxh)
	return;
      s->rxq[s->rxt] = (unsigned char) d[i];
      s->rxt = t;
    }
}

unsigned int
sci_group_bl0 (void)
{
  return grp_tei;
}

/* Returns 1 if it is an SCI register */
int
sci_access (unsigned int a, int write, unsigned char v, unsigned char *out)
{
  unsigned int off;
  struct sci *s = find (a, &off);
  if (!s)
    return 0;
  {
    static int init;
    if (!init)
      {
	init = 1;
	if (getenv ("SCIRX"))
	  sync_rx_value = strtoul (getenv ("SCIRX"), 0, 16);
      }
  }
  switch (off)
    {
    case 0: if (write) s->smr = v; else *out = s->smr; return 1;
    case 1: if (write) s->brr = v; else *out = s->brr; return 1;
    case 2:
      if (write)
	{
	  if (!(v & 0x20))
	    {
	      /* TE=0 initializes the transmitter */
	      s->shifting = 0;
	      s->tdr_full = 0;
	      s->tend = 1;
	    }
	  s->scr = v;
	  update_tei (s);
	}
      else
	*out = s->scr;
      return 1;
    case 3:
      if (write)
	{
	  s->tdr = v;
	  s->tdr_full = 1;
	  /* In asynchronous mode the TDR->TSR transfer waits until it lines up with the baud rate clock (up to 1 bit).
	     The firmware clears the IR of TXI after writing TDR and only then enables the interrupt (SCI2), so
	     raising TXI at the moment of the write would get it cleared and the rest would never be sent */
	  if (!(s->smr & 0x80))
	    s->start_at = now_cycle + byte_cycles (s) / 10;
	  else if ((s->scr & 0x20) && !s->shifting)
	    start_shift (s);
	}
      else
	*out = s->tdr;
      return 1;
    case 4:
      if (!write)
	*out = (s->tdr_full ? 0 : 0x80) | (s->rdrf ? 0x40 : 0) | (s->tend ? 0x04 : 0);
      return 1;
    case 5:
      if (!write)
	{
	  *out = s->rdr;
	  s->rdrf = 0;
	}
      return 1;
    case 7: if (write) s->semr = v; else *out = s->semr; return 1;
    default:
      return 0;   /* everything else keeps the stored value */
    }
}
