/* Flash (FACI) of the code flash: block erase, program and blank check, used by the firmware update.
   The update writes the new image into the lower 2 MB of the code flash (0xFFC00000-) and copies it over the upper 2 MB with a
   routine run from RAM (0x7D300), then resets with SWRR. The commands are bytes written to 0x7E0000 (erase 20h D0h, program E8h
   n data... D0h, blank check 71h D0h, status clear 50h, forced stop B3h) with the target in FSADDR / FEADDR; the operations
   complete at once (FSTATR always reads ready, no errors).
   With -F FILE the 4 MB of code flash (0xFFC00000-0xFFFFFFFF) is loaded from FILE at start (if it exists) and saved at the end,
   so an update survives to the next run. */
#include <stdio.h>
#include <stdlib.h>
#include "mem.h"
#include "periph.h"

#define CMD_AREA 0x7e0000
#define FASTAT 0x7fe010
#define FSADDR 0x7fe030
#define FEADDR 0x7fe034
#define FSTATR 0x7fe080
#define FENTRYR 0x7fe084
#define FPESTAT 0x7fe0c0
#define FBCSTAT 0x7fe0d4
#define CF_BASE 0xffc00000u
#define CF_SIZE 0x400000u

static int mode;                  /* FENTRYR: 0x01 = code flash P/E mode */
static int state;                 /* 0 idle, 1 count follows (program), 2 data, 3 D0 follows */
static int pending;               /* command waiting for D0h */
static unsigned int n, got;       /* program: number of bytes and bytes received */
static unsigned char buf[256];
static unsigned char hi;          /* upper byte of a halfword written to the command area */
static int blank;                 /* FBCSTAT.BCST of the last blank check (1 = not blank) */
static const char *flash_path;

static int
code_flash (unsigned int a)
{
  return a >= CF_BASE;
}

/* erase unit: 8 KB in the top 64 KB, 32 KB below */
static unsigned int
block_size (unsigned int a)
{
  return a >= 0xffff0000u ? 0x2000 : 0x8000;
}

static void
run (int cmd)
{
  unsigned int a = mem_get_si (FSADDR), k;
  static int log = -1;
  if (log < 0)
    log = getenv ("FACILOG") != NULL;
  if (mode != 0x01 || !code_flash (a))
    {
      if (log)
	fprintf (stderr, "FACI: command %02x at %08x ignored (FENTRYR %02x)\n", cmd, a, mode);
      return;
    }
  switch (cmd)
    {
    case 0x20:
      a &= ~(block_size (a) - 1);
      for (k = 0; k < block_size (a); k++)
	mem_put_qi (a + k, 0xff);
      if (log)
	fprintf (stderr, "FACI: erase %08x-%08x\n", a, a + block_size (a) - 1);
      break;
    case 0xe8:
      for (k = 0; k < n; k++)
	mem_put_qi (a + k, buf[k]);
      if (log > 0 && (a & 0x7fff) == 0)
	fprintf (stderr, "FACI: program %08x...\n", a);
      break;
    case 0x71:
      {
	unsigned int e = mem_get_si (FEADDR);
	blank = 0;
	for (k = a; k <= e && code_flash (k); k++)
	  if (mem_get_qi (k) != 0xff)
	    {
	      blank = 1;
	      break;
	    }
      }
      break;
    default:
      break;
    }
}

static void
command_byte (unsigned char v)
{
  switch (state)
    {
    case 1:                       /* number of halfwords to program */
      n = (v ? v : 0x80) * 2u;
      if (n > sizeof buf)
	n = sizeof buf;
      got = 0;
      state = 2;
      return;
    case 3:
      if (v == 0xd0)
	run (pending);
      state = 0;
      return;
    default:
      break;
    }
  switch (v)
    {
    case 0xe8:
      pending = 0xe8;
      state = 1;
      break;
    case 0x20:
    case 0x71:
    case 0x77:                    /* lock bit program: accepted and ignored */
      pending = v;
      state = 3;
      break;
    default:                      /* 50h status clear, B3h forced stop, others */
      state = 0;
      break;
    }
}

int
faci_access (unsigned int a, int write, unsigned char v, unsigned char *out)
{
  if (a == CMD_AREA || a == CMD_AREA + 1)
    {
      if (!write)
	return 0;
      if (state == 2)             /* program data: halfwords, upper byte first */
	{
	  if (a == CMD_AREA)
	    hi = v;
	  else
	    {
	      buf[got++] = hi;
	      buf[got++] = v;
	      if (got >= n)
		state = 3;
	    }
	}
      else if (a == CMD_AREA)
	command_byte (v);
      return 1;
    }
  if (a < 0x7fe000 || a > 0x7fe0ff)
    return 0;
  if (write)
    {
      if (a == FENTRYR + 1)       /* key AAh in the upper byte */
	mode = v;
      return 0;
    }
  if (a == FASTAT)
    *out &= ~0x98;               /* no command lock, no access errors */
  else if (a >= FSTATR && a < FSTATR + 4)
    *out = a == FSTATR + 2 ? 0x80 : 0;   /* FRDY, no errors, data buffer empty */
  else if (a == FENTRYR)
    *out = 0;
  else if (a == FENTRYR + 1)
    *out = mode;
  else if (a == FPESTAT || a == FPESTAT + 1)
    *out = 0;
  else if (a == FBCSTAT)
    *out = blank;
  return 1;
}

/* -F FILE: load the code flash from FILE if it exists (after the image is placed), remember the path to save it later */
void
faci_load (const char *path)
{
  FILE *f;
  unsigned char *d;
  flash_path = path;
  if (!path || !(f = fopen (path, "rb")))
    return;
  d = malloc (CF_SIZE);
  if (fread (d, 1, CF_SIZE, f) == CF_SIZE)
    {
      mem_put_blk (CF_BASE, d, CF_SIZE);
      fprintf (stderr, "FACI: code flash loaded from %s\n", path);
    }
  else
    fprintf (stderr, "FACI: %s is not 4 MB, ignored\n", path);
  free (d);
  fclose (f);
}

void
faci_save (void)
{
  FILE *f;
  unsigned char *d;
  if (!flash_path || !(f = fopen (flash_path, "wb")))
    return;
  d = malloc (CF_SIZE);
  mem_get_blk (CF_BASE, d, CF_SIZE);
  fwrite (d, 1, CF_SIZE, f);
  fclose (f);
  free (d);
  fprintf (stderr, "FACI: code flash saved to %s\n", flash_path);
}
