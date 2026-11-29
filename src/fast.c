/* Fast paths that run heavy firmware routines natively (modeled on the fast paths of the DJ-X100 emulator).
   The results are the same as when the firmware's own instructions run, and the instruction count advances by the same amount (the passage of time does not change).
   Disabled with the environment variable RX_NOFAST=1. */
#include <stdlib.h>
#include "cpu.h"
#include "mem.h"
#include "periph.h"

/* Return from the subroutine (rts) */
static void
do_rts (void)
{
  unsigned int stk = get_reg (0);
  regs.r_pc = mem_get_si (stk);
  put_reg (0, stk + 4);
}

/* 0xFFF021EE: expands the 1bpp screen buffer 0x3C8F9 (20 rows x 128 bytes) into the LCD 2bpp frame buffer 0x3D2F9
   (per row: upper 128 bytes + lower 128 bytes). Each bit is widened to 2 bits, with bit0 on the upper side */
static unsigned int
lcd_expand (void)
{
  unsigned int row, i, k;
  for (row = 0; row < 20; row++)
    for (i = 0; i < 128; i++)
      {
	unsigned int b = mem_get_qi (0x3c8f9 + row * 128 + i), w = 0;
	for (k = 0; k < 8; k++)
	  w = (w << 2) | (((b >> k) & 1) ? 3 : 0);
	mem_put_qi (0x3d2f9 + row * 256 + i, w >> 8);
	mem_put_qi (0x3d2f9 + row * 256 + 128 + i, w & 0xff);
      }
  put_reg (14, 20);
  do_rts ();
  /* about 58 instructions per byte (8 inner iterations x 6 instructions + overhead) x 2560 + per-row work */
  return 20 * (128 * 58 + 7) + 6;
}

/* 0xFFF2DE92: memcmp(r1, r2, r3). r1 = difference of the first bytes that differ (0 if equal) */
static unsigned int
mem_compare (void)
{
  unsigned int a = get_reg (1), b = get_reg (2), n = get_reg (3), i = 0;
  int d = 0;
  if (n == 0)
    {
      put_reg (1, 0);
      do_rts ();
      return 5;
    }
  for (i = 0; i < n; i++)
    {
      d = (int) mem_get_qi (a + i) - (int) mem_get_qi (b + i);
      if (d)
	{
	  i++;
	  break;
	}
    }
  put_reg (1, (unsigned int) d);
  put_reg (2, b + i - 1);
  put_reg (14, (unsigned int) -1);
  do_rts ();
  return 3 + 7 * i + 5;
}

/* If cur_pc is the entry of a fast path, run it and return the equivalent instruction count (0 otherwise) */
unsigned int
fastpath (unsigned int addr)
{
  static int off = -1;
  if (off < 0)
    off = getenv ("RX_NOFAST") && atoi (getenv ("RX_NOFAST"));
  if (off)
    return 0;
  if (addr == 0xfff021ee)
    return lcd_expand ();
  if (addr == 0xfff2de92)
    return mem_compare ();
  return 0;
}
