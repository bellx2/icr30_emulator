/* Simplified model of the RX64M TPU0-5 / CMT0-1 and the ICU (IR/IER/IPR, software configurable interrupt B source selection).
   Assumes 1 instruction = 1 ICLK (120MHz) and PCLKB=60MHz (ICLK/2). */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "cpu.h"
#include "mem.h"
#include "periph.h"

#define ICU_IR   0x87000
#define ICU_IER  0x87200
#define ICU_IPR  0x87300
#define ICU_SLIB 0x87700   /* SLIBXRn / SLIBRn: 0x87700 + vector number */

static unsigned char ir[256], ier[32], ipr[256], slib[256];
static int ir_any;   /* some IR may be set (if 0, icu_accept does not scan) */
/* Bitmap of the IRs that are set (icu_accept only examines vectors that are both set and enabled) */
static unsigned long long irb[4];
#define IR_SET(v) (ir[v] = 1, irb[(v) >> 6] |= 1ull << ((v) & 63), ir_any = 1)
#define IR_CLR(v) (ir[v] = 0, irb[(v) >> 6] &= ~(1ull << ((v) & 63)))
static int ipr_index (int v);

/* ---- TPU ---- */
struct tpu
{
  unsigned char tcr, tmdr, tier, tsr;
  unsigned short tcnt, tgr[4];
  unsigned long long frac;   /* fractional part of the prescaler (in PCLK units) */
};
static struct tpu tpu[6];
static unsigned char tstr;
static const unsigned int tpu_base[6] = { 0x88110, 0x88120, 0x88130, 0x88140, 0x88150, 0x88160 };
/* Interrupt B source numbers: [ch][A,B,C,D,V] (0=none) */
static const unsigned char tpu_src[6][5] = {
  { 15, 16, 17, 18, 19 }, { 20, 21, 0, 0, 22 }, { 24, 25, 0, 0, 26 },
  { 28, 29, 30, 31, 32 }, { 33, 34, 0, 0, 35 }, { 37, 38, 0, 0, 39 },
};

/* ---- CMT ---- */
struct cmt
{
  unsigned short cmcr, cmcnt, cmcor;
  unsigned long long frac;
};
static struct cmt cmt[2];

/* ---- TMR0/TMR1 (0x88200): the firmware uses them cascaded as 16 bits for a 100ms periodic interrupt (the clock) ----
   Only this usage is simulated: CSS=3 (16 bits) in TCCR0, counting on the clock of TMR1's TCCR, and
   on a match with TCORA0:TCORA1, CMIA0 (interrupt B source 3) is raised and the counter cleared (it runs only when CCLR=1 in TCR0) */
static unsigned char tmr_tcr[2], tmr_tccr[2];
static unsigned short tmr_tcora, tmr_tcnt;
static unsigned long long tmr_frac;
static unsigned char cmstr;
static const unsigned char cmt_vec[2] = { 28, 29 };

static unsigned long long last_cycle;
static unsigned long long now_iclk;   /* latest ICLK time (updated in timers_tick) */

/* CMTW0/1 (0x94200 / 0x94280): only the 32-bit free-running counter is simulated */
struct cmtw
{
  unsigned short str, cr;
  unsigned long long t0;   /* start time (ICLK) */
};
static struct cmtw cmtw[2];

static unsigned int
cmtw_count (struct cmtw *w)
{
  static const unsigned int div[4] = { 8, 32, 128, 512 };
  if (!(w->str & 1))
    return 0;
  return (unsigned int) ((now_iclk - w->t0) / 2 / div[w->cr & 3]);
}
static unsigned int genbl0;   /* GENBL0: enable bits of group BL0 */

void
icu_raise (int vec)
{
  IR_SET (vec);
}
unsigned long long irq_count[256];

void
icu_report (void)
{
  int v;
  fprintf (stderr, "accepted irqs:");
  for (v = 0; v < 256; v++)
    if (irq_count[v])
      fprintf (stderr, " v%d=%llu", v, irq_count[v]);
  fprintf (stderr, "\npending/enabled:");
  for (v = 16; v < 256; v++)
    if (ir[v] || (ier[v >> 3] & (1 << (v & 7))))
      fprintf (stderr, " v%d(ir=%d ier=%d ipr=%d slib=%d)", v, ir[v],
	       (ier[v >> 3] >> (v & 7)) & 1, ipr[ipr_index (v)], slib[v]);
  fprintf (stderr, "\nTSTR=%02x", tstr);
  for (v = 0; v < 6; v++)
    fprintf (stderr, " TPU%d[tcr=%02x tier=%02x tcnt=%04x tgra=%04x]", v, tpu[v].tcr,
	     tpu[v].tier, tpu[v].tcnt, tpu[v].tgr[0]);
  fprintf (stderr, "\n");
}

static void
raise_src (int src)
{
  int v;
  /* raise a request on the vector (128-207) that selects interrupt B source src */
  for (v = 128; v < 256; v++)
    if (slib[v] == src)
      IR_SET (v);
}

static unsigned int
tpu_div (unsigned char tcr)
{
  static const unsigned int d[8] = { 1, 4, 16, 64, 64, 64, 256, 1024 };
  return d[tcr & 7];
}

static void
tpu_advance (int ch, unsigned long long pclk)
{
  struct tpu *t = &tpu[ch];
  unsigned int div = tpu_div (t->tcr), cclr = (t->tcr >> 5) & 7;
  unsigned long long n;
  t->frac += pclk;
  n = t->frac / div;
  t->frac %= div;
  while (n > 0)
    {
      /* advance in one go up to the next compare match or overflow */
      unsigned int step = 0x10000 - t->tcnt, k;
      for (k = 0; k < 2; k++)
	{
	  unsigned int d = (unsigned short) (t->tgr[k] - t->tcnt);
	  if (d == 0)
	    d = 0x10000;
	  if (d < step)
	    step = d;
	}
      if (step > n)
	{
	  t->tcnt += n;
	  break;
	}
      n -= step;
      t->tcnt += step;
      for (k = 0; k < 2; k++)
	if (t->tcnt == t->tgr[k])
	  {
	    t->tsr |= 1 << k;
	    if ((t->tier & (1 << k)) && tpu_src[ch][k])
	      raise_src (tpu_src[ch][k]);
	    if (cclr == k + 1)
	      t->tcnt = 0;
	  }
      if (t->tcnt == 0 && cclr == 0)
	{
	  t->tsr |= 0x10;
	  if ((t->tier & 0x10) && tpu_src[ch][4])
	    raise_src (tpu_src[ch][4]);
	}
    }
}

static void
cmt_advance (int ch, unsigned long long pclk)
{
  static const unsigned int d[4] = { 8, 32, 128, 512 };
  struct cmt *c = &cmt[ch];
  unsigned int div = d[c->cmcr & 3];
  unsigned long long n;
  c->frac += pclk;
  n = c->frac / div;
  c->frac %= div;
  while (n > 0)
    {
      unsigned int to = (unsigned int) c->cmcor + 1 - c->cmcnt;
      if (n < to)
	{
	  c->cmcnt += n;
	  break;
	}
      n -= to;
      c->cmcnt = 0;
      /* if this interrupt is the activation source of DMAC0, the DMAC takes the request and it does not reach the CPU (D/A transfer of the beep; afbus.c) */
      if ((c->cmcr & 0x40) && !(mem_get_qi (0x8201c) & 1 && mem_get_qi (0x87400) == cmt_vec[ch]))
	IR_SET (cmt_vec[ch]);
    }
}

static void
tmr_advance (unsigned long long pclk)
{
  static const unsigned int d[8] = { 1, 2, 8, 32, 64, 1024, 8192, 0 };
  unsigned int div = d[tmr_tccr[1] & 7];
  unsigned long long n;
  if ((tmr_tccr[0] & 0x18) != 0x18 || (tmr_tccr[1] & 0x18) != 0x08 || div == 0 || (tmr_tcr[0] & 0x18) != 0x08)
    return;
  tmr_frac += pclk;
  n = tmr_frac / div;
  tmr_frac %= div;
  while (n > 0)
    {
      unsigned int to = tmr_tcnt <= tmr_tcora ? (unsigned int) tmr_tcora + 1 - tmr_tcnt : 0x10000 - tmr_tcnt;
      if (n < to)
	{
	  tmr_tcnt += n;
	  break;
	}
      n -= to;
      if (tmr_tcnt <= tmr_tcora && (tmr_tcr[0] & 0x40))
	raise_src (3);
      tmr_tcnt = 0;
    }
}

/* cycles: number of elapsed ICLK cycles */
void
timers_tick (unsigned long long now)
{
  unsigned long long pclk = (now - last_cycle) / 2;
  now_iclk = now;
  int ch;
  if (pclk == 0)
    return;
  last_cycle += pclk * 2;
  sci_tick (now);
  ssi_tick (now);
  for (ch = 0; ch < 6; ch++)
    if (tstr & (1 << ch))
      tpu_advance (ch, pclk);
  for (ch = 0; ch < 2; ch++)
    if (cmstr & (1 << ch))
      cmt_advance (ch, pclk);
  tmr_advance (pclk);
}

/* Vector number -> IPR number. On the RX64M only vectors 16-31 are numbered differently */
static int
ipr_index (int v)
{
  switch (v)
    {
    case 16: return 0;
    case 21: return 1;
    case 23: return 2;
    case 26: case 27: return 3;
    case 28: return 4;
    case 29: return 5;
    case 30: return 6;
    case 31: return 7;
    default: return v;
    }
}

/* Accept the highest-priority interrupt that can be accepted, if any. Returns 1 if one was accepted */
int
icu_accept (void)
{
  int v, best = -1, bestp = 0;
  unsigned int ipl = (regs.r_psw & FLAGBITS_IPL) >> 24;
  /* group BL0 (vector 110) is a level request */
  if (sci_group_bl0 () & genbl0)
    IR_SET (110);
  if (!(regs.r_psw & FLAGBIT_I) || !ir_any)
    return 0;
  {
    int w;
    if (!(irb[0] | irb[1] | irb[2] | irb[3]))
      ir_any = 0;
    for (w = 0; w < 4; w++)
      {
	unsigned long long en, m;
	memcpy (&en, &ier[w * 8], 8);   /* IER bit = vector number (matches on a little-endian host) */
	m = irb[w] & en;
	if (w == 0)
	  m &= ~0xffffull;              /* vectors 0-15 are excluded */
	while (m)
	  {
	    int p;
	    v = w * 64 + __builtin_ctzll (m);
	    m &= m - 1;
	    p = ipr[ipr_index (v)] & 15;
	    if (p > ipl && p > bestp)
	      {
		best = v;
		bestp = p;
	      }
	  }
      }
  }
  if (best < 0)
    return 0;
  {
    unsigned int old_psw = regs.r_psw, stk;
    IR_CLR (best);   /* cleared on acceptance, as an edge request */
    irq_count[best]++;
    regs.r_psw &= ~(FLAGBIT_I | FLAGBIT_U | FLAGBIT_PM | FLAGBITS_IPL);
    regs.r_psw |= bestp << 24;
    stk = regs.r_isp;
    stk -= 4;
    mem_put_si (stk, old_psw);
    stk -= 4;
    mem_put_si (stk, regs.r_pc);
    regs.r_isp = stk;
    regs.r_pc = mem_get_si (regs.r_intb + best * 4);
  }
  return 1;
}

/* ---- Register access (BE: for 16 bits the lower address holds the upper byte) ---- */
static int
reg16 (unsigned int a, unsigned int base, unsigned short *r, int write, unsigned char v,
       unsigned char *out)
{
  if (a == base)
    {
      if (write)
	*r = (*r & 0x00ff) | (v << 8);
      else
	*out = *r >> 8;
      return 1;
    }
  if (a == base + 1)
    {
      if (write)
	*r = (*r & 0xff00) | v;
      else
	*out = *r & 0xff;
      return 1;
    }
  return 0;
}

static int
reg8 (unsigned int a, unsigned int addr, unsigned char *r, int write, unsigned char v,
      unsigned char *out)
{
  if (a != addr)
    return 0;
  if (write)
    *r = v;
  else
    *out = *r;
  return 1;
}

/* Returns 1 if it is one of these registers. On a read, the value is stored in *out */
int
timers_access (unsigned int a, int write, unsigned char v, unsigned char *out)
{
  int ch;
  if (a >= ICU_IR && a < ICU_IR + 256)
    {
      if (write)
	{
	  if (v & 1)
	    IR_SET (a - ICU_IR);
	  else
	    IR_CLR (a - ICU_IR);
	}
      else
	*out = ir[a - ICU_IR];
      return 1;
    }
  if (a >= ICU_IER && a < ICU_IER + 32)
    return reg8 (a, a, &ier[a - ICU_IER], write, v, out);
  if (a >= ICU_IPR && a < ICU_IPR + 256)
    return reg8 (a, a, &ipr[a - ICU_IPR], write, v, out);
  if (a >= ICU_SLIB && a < ICU_SLIB + 256)
    return reg8 (a, a, &slib[a - ICU_SLIB], write, v, out);
  if (a >= 0x87630 && a < 0x87634)
    {
      /* GRPBL0 (read-only status) */
      if (!write)
	*out = sci_group_bl0 () >> (8 * (3 - (a - 0x87630)));
      return 1;
    }
  if (a >= 0x87670 && a < 0x87674)
    {
      int sh = 8 * (3 - (a - 0x87670));
      if (write)
	genbl0 = (genbl0 & ~(0xffu << sh)) | ((unsigned int) v << sh);
      else
	*out = genbl0 >> sh;
      return 1;
    }
  for (ch = 0; ch < 2; ch++)
    {
      unsigned int b = 0x94200 + ch * 0x80;
      struct cmtw *w = &cmtw[ch];
      if (a < b || a >= b + 0x20)
	continue;
      if (a == b || a == b + 1)
	{
	  unsigned short old = w->str;
	  reg16 (a, b, &w->str, write, v, out);
	  if (write && (w->str & 1) && !(old & 1))
	    w->t0 = now_iclk;
	  return 1;
	}
      if (reg16 (a, b + 4, &w->cr, write, v, out))
	return 1;
      if (a >= b + 0x10 && a < b + 0x14 && !write)
	{
	  *out = cmtw_count (w) >> (8 * (3 - (a - (b + 0x10))));
	  return 1;
	}
      return 0;
    }
  if (reg8 (a, 0x88200, &tmr_tcr[0], write, v, out) || reg8 (a, 0x88201, &tmr_tcr[1], write, v, out)
      || reg16 (a, 0x88204, &tmr_tcora, write, v, out) || reg16 (a, 0x88208, &tmr_tcnt, write, v, out)
      || reg8 (a, 0x8820a, &tmr_tccr[0], write, v, out) || reg8 (a, 0x8820b, &tmr_tccr[1], write, v, out))
    return 1;
  if (reg8 (a, 0x88100, &tstr, write, v, out))
    return 1;
  for (ch = 0; ch < 6; ch++)
    {
      unsigned int b = tpu_base[ch];
      struct tpu *t = &tpu[ch];
      if (a < b || a >= b + 0x10)
	continue;
      if (getenv ("TPUDBG") && write && ch == 1 && (a == b + 9 || a == b + 8))
	fprintf (stderr, "TPU1 TGRA[%x]<=%02x tcnt=%04x tgra=%04x step=%llu pc=%08x\n", a, v,
		 t->tcnt, t->tgr[0], cur_step, cur_pc);
      if (getenv ("TPUDBG") && !write && ch == 1 && (a == b + 6 || a == b + 7))
	fprintf (stderr, "TPU1 TCNT read[%x] tcnt=%04x step=%llu pc=%08x\n", a, t->tcnt, cur_step, cur_pc);
      if (a == b + 5 && write)
	{
	  t->tsr &= v;   /* flags are cleared by writing 0 */
	  return 1;
	}
      return reg8 (a, b, &t->tcr, write, v, out) || reg8 (a, b + 1, &t->tmdr, write, v, out)
	|| reg8 (a, b + 4, &t->tier, write, v, out) || reg8 (a, b + 5, &t->tsr, write, v, out)
	|| reg16 (a, b + 6, &t->tcnt, write, v, out) || reg16 (a, b + 8, &t->tgr[0], write, v, out)
	|| reg16 (a, b + 10, &t->tgr[1], write, v, out)
	|| reg16 (a, b + 12, &t->tgr[2], write, v, out)
	|| reg16 (a, b + 14, &t->tgr[3], write, v, out);
    }
  {
    /* A read does not write the value back. The beep synthesis (afbus.c) reads this from the DSP thread, so
       writing it back would wipe out, with a stale value, a CMT0 start that the CPU thread set at the same moment */
    unsigned short s = cmstr;
    if (reg16 (a, 0x88000, &s, write, v, out))
      {
	if (write)
	  cmstr = s & 3;
	return 1;
      }
  }
  for (ch = 0; ch < 2; ch++)
    {
      unsigned int b = 0x88002 + ch * 6;
      struct cmt *c = &cmt[ch];
      if (reg16 (a, b, &c->cmcr, write, v, out) || reg16 (a, b + 2, &c->cmcnt, write, v, out)
	  || reg16 (a, b + 4, &c->cmcor, write, v, out))
	return 1;
    }
  return 0;
}
