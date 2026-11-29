/* SD card: the SD host interface (SDHI, 0x8AC00-0x8ADFF) with an SDHC card backed by an image file, and the DMAC channel 2
   that the firmware uses to move the 512-byte blocks between SDBUFR and RAM.
   The firmware's driver (0xFFF284xx-0xFFF28Fxx) polls SDSTS1 / SDSTS2 instead of using the SDHI interrupts: it issues a command
   and waits for RSPEND, then lets DMAC2 move each block (one transfer of 128 longwords, completion by the DMAC2I interrupt) and
   waits for ACEND. Card detection is SDSTS1 bit5 (read every few ms at 0xFFF2091A). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mem.h"
#include "periph.h"

#define SDHI_BASE 0x8ac00
#define SDHI_END 0x8ae00
#define DMAC2_BASE 0x82080
#define DMAST 0x82200
#define VEC_DMAC2I 122   /* DMAC2I (RX64M: DMAC0I-DMAC74I are vectors 120-124) */

/* SDHI registers (32-bit, offsets from SDHI_BASE) */
enum
{
  SDCMD = 0x00, SDARG = 0x08, SDSTOP = 0x10, SDBLKCNT = 0x14, SDRSP10 = 0x18, SDRSP32 = 0x20, SDRSP54 = 0x28, SDRSP76 = 0x30,
  SDSTS1 = 0x38, SDSTS2 = 0x3c, SDSIZE = 0x4c, SDBUFR = 0x60, SDDMAEN = 0x1b0, SDRST = 0x1c0, SDSWAP = 0x1e0
};
/* SDSTS1 */
#define RSPEND 0x01
#define ACEND 0x04
#define SDCDMON 0x20
/* SDSTS2 */
#define RSPTO 0x40
#define BRE 0x100
#define BWE 0x200
#define SCLKDIVEN 0x2000

static FILE *img;
static unsigned long long blocks;          /* capacity in 512-byte blocks */
static unsigned int reg[(SDHI_END - SDHI_BASE) / 4];
static unsigned char wbuf[4];              /* bytes of the register being written (committed on the last byte) */
static unsigned int sts1, sts2;

/* card */
static int state;                          /* 0 idle, 3 stby, 4 tran (as in the card status) */
static int app;                            /* the next command is an application command (after CMD55) */
static unsigned int rca = 0x1234;
static unsigned char cid[16] = { 0x00, 'E', 'M', 'U', 'S', 'D', 'C', 'A', 0x10, 0, 0, 0, 1, 0x01, 0x9b, 0 };

/* data transfer: dir 1 = card to host (read), 2 = host to card (write) */
static int dir;
static unsigned char buf[512];
static unsigned int bsize, bpos, nleft;    /* block size, position in the block, blocks left */
static unsigned long long lba;             /* next block of a read / write of the card (0 for register data) */
static int to_card;                        /* the data is read from / written to the image (not register data) */
static unsigned int latch;                 /* SDBUFR word being read byte by byte */

static unsigned int
card_status (void)
{
  return (state << 9) | 0x100 | (app ? 0x20 : 0);   /* CURRENT_STATE, READY_FOR_DATA, APP_CMD */
}

/* The 120 bits of an R2 response (CID / CSD without the CRC byte): RSP76 = bytes 0-2, RSP54 = 3-6, RSP32 = 7-10, RSP10 = 11-14 */
static void
set_r2 (const unsigned char *b)
{
  reg[SDRSP76 / 4] = b[0] << 16 | b[1] << 8 | b[2];
  reg[SDRSP54 / 4] = (unsigned) b[3] << 24 | b[4] << 16 | b[5] << 8 | b[6];
  reg[SDRSP32 / 4] = (unsigned) b[7] << 24 | b[8] << 16 | b[9] << 8 | b[10];
  reg[SDRSP10 / 4] = (unsigned) b[11] << 24 | b[12] << 16 | b[13] << 8 | b[14];
}

static void
csd (unsigned char *b)
{
  /* CSD version 2.0 (SDHC): 512-byte blocks, C_SIZE = capacity / 512 KiB - 1 */
  unsigned int c = (unsigned int) (blocks / 1024) - 1;
  static const unsigned char t[16] = { 0x40, 0x0e, 0x00, 0x32, 0x5b, 0x59, 0x00, 0, 0, 0, 0x7f, 0x80, 0x0a, 0x40, 0x00, 0x01 };
  memcpy (b, t, 16);
  b[7] = (c >> 16) & 0x3f;
  b[8] = c >> 8;
  b[9] = c;
}

static void
load_block (void)
{
  if (to_card)
    {
      memset (buf, 0, sizeof buf);
      if (lba < blocks)
	{
	  fseek (img, (long) (lba * 512), SEEK_SET);
	  if (fread (buf, 1, 512, img) != 512)
	    memset (buf, 0, sizeof buf);
	}
      lba++;
    }
  bpos = 0;
  sts2 |= BRE;
}

static void
store_block (void)
{
  if (to_card && lba < blocks)
    {
      fseek (img, (long) (lba * 512), SEEK_SET);
      fwrite (buf, 1, 512, img);
      fflush (img);
    }
  lba++;
}

static void dma2_try (void);

/* Start a data phase of n blocks of size bytes (register data such as the SCR is put into buf by the caller) */
static void
start_data (int d, unsigned int size, unsigned int n, int card)
{
  dir = d;
  bsize = size;
  nleft = n;
  to_card = card;
  bpos = 0;
  if (d == 1)
    {
      if (card)
	load_block ();
      else
	sts2 |= BRE;
    }
  else
    sts2 |= BWE;
}

static void
end_block (void)
{
  if (dir == 1)
    {
      sts2 &= ~BRE;
      if (--nleft)
	load_block ();
      else
	{
	  dir = 0;
	  sts1 |= ACEND;
	}
    }
  else
    {
      sts2 &= ~BWE;
      store_block ();
      bpos = 0;
      if (--nleft)
	sts2 |= BWE;
      else
	{
	  dir = 0;
	  sts1 |= ACEND;
	}
    }
}

/* One longword of SDBUFR. The firmware sets the byte swap (SDSWAP bits 6/7), so the first byte of the card is the MSB */
static unsigned int
buf_read (void)
{
  unsigned int w = 0;
  int i;
  if (dir != 1 || !(sts2 & BRE))
    return 0;
  for (i = 0; i < 4; i++)
    w = (w << 8) | buf[bpos++];
  if (bpos >= bsize)
    end_block ();
  return w;
}

static void
buf_write (unsigned int w)
{
  int i;
  if (dir != 2 || !(sts2 & BWE))
    return;
  for (i = 0; i < 4; i++)
    buf[bpos++] = w >> (24 - 8 * i);
  if (bpos >= bsize)
    end_block ();
}

static void
command (unsigned int c)
{
  unsigned int idx = c & 0x3f, arg = reg[SDARG / 4];
  int acmd = (c & 0x40) || app, ok = 1;
  unsigned int r1;
  app = 0;
  if (getenv ("SDLOG"))
    fprintf (stderr, "SD: %sCMD%u arg %08x step=%llu\n", acmd ? "A" : "", idx, arg, cur_step);
  if (!img)
    {
      sts2 |= RSPTO;
      return;
    }
  r1 = card_status ();
  if (acmd)
    switch (idx)
      {
      case 6:                  /* bus width */
	break;
      case 13:                 /* SD status (64 bytes) */
	memset (buf, 0, 64);
	buf[0] = 0x80;         /* 4-bit bus */
	start_data (1, 64, 1, 0);
	break;
      case 22:                 /* number of written blocks */
	memset (buf, 0, 4);
	start_data (1, 4, 1, 0);
	break;
      case 23:                 /* pre-erase count */
	break;
      case 41:                 /* OCR: power-up done, high capacity, 2.7-3.6V */
	r1 = 0xc0ff8000;
	if (state == 0)
	  state = 1;
	break;
      case 42:
	break;
      case 51:                 /* SCR: SD 2.0, 1/4-bit bus */
	memset (buf, 0, 8);
	buf[0] = 0x02;
	buf[1] = 0x35;
	buf[2] = 0x80;
	start_data (1, 8, 1, 0);
	break;
      default:
	ok = 0;
	break;
      }
  else
    switch (idx)
      {
      case 0:
	state = 0;
	dir = 0;
	sts2 &= ~(BRE | BWE);
	break;
      case 2:                  /* CID */
	set_r2 (cid);
	state = 2;
	break;
      case 3:                  /* RCA */
	r1 = rca << 16 | (state << 9) | 0x100;
	state = 3;
	break;
      case 6:                  /* switch function (64 bytes): group 1 supports default / high speed */
	memset (buf, 0, 64);
	buf[1] = 0x64;
	buf[12] = 0x80;
	buf[13] = 0x03;
	buf[16] = (arg & 0xf) <= 1 ? (arg & 0xf) : 0xf;
	start_data (1, 64, 1, 0);
	break;
      case 7:                  /* select / deselect */
	state = (arg >> 16) == rca ? 4 : 3;
	sts1 |= ACEND;
	break;
      case 8:                  /* interface condition: echo the voltage and check pattern */
	r1 = arg & 0xfff;
	break;
      case 9:                  /* CSD */
	{
	  unsigned char b[16];
	  csd (b);
	  set_r2 (b);
	}
	break;
      case 10:
	set_r2 (cid);
	break;
      case 12:                 /* stop transmission */
	dir = 0;
	sts2 &= ~(BRE | BWE);
	sts1 |= ACEND;
	break;
      case 13:
      case 16:
	break;
      case 17:                 /* read single / multiple blocks (SDHC: the argument is the block number) */
      case 18:
	lba = arg;
	start_data (1, 512, idx == 17 ? 1 : (reg[SDSTOP / 4] & 0x100 ? reg[SDBLKCNT / 4] : 0xffffffff), 1);
	break;
      case 24:                 /* write single / multiple blocks */
      case 25:
	lba = arg;
	start_data (2, 512, idx == 24 ? 1 : (reg[SDSTOP / 4] & 0x100 ? reg[SDBLKCNT / 4] : 0xffffffff), 1);
	break;
      case 55:
	app = 1;
	r1 = card_status ();
	break;
      default:
	ok = 0;
	break;
      }
  if (!ok)
    {
      if (getenv ("SDLOG"))
	fprintf (stderr, "SD: no response to %sCMD%u\n", acmd ? "A" : "", idx);
      sts2 |= RSPTO;
      return;
    }
  if (acmd || !(idx == 2 || idx == 9 || idx == 10))   /* R2 (CID / CSD) was set above; the others return 32 bits in RSP10 */
    reg[SDRSP10 / 4] = r1;
  if (!acmd && (idx == 18 || idx == 25))
    reg[SDRSP54 / 4] = card_status ();   /* response of the automatic CMD12 */
  sts1 |= RSPEND;
  dma2_try ();
}

/* ---- DMAC channel 2 (normal transfer of DMCRA longwords between SDBUFR and RAM) ---- */
static int dma_busy;   /* inside dma2_try: the register updates below must not re-enter it */

static void
dma2_try (void)
{
  unsigned int sar, dar, n, k;
  if (dma_busy || !(mem_get_qi (DMAC2_BASE + 0x1c) & 1) || !(mem_get_qi (DMAST) & 1) || !(reg[SDDMAEN / 4] & 2))
    return;
  if (!((dir == 1 && (sts2 & BRE)) || (dir == 2 && (sts2 & BWE))))
    return;
  /* After a transfer the driver writes DTE = 0 then 1 again while DMCRA is still 0, before it sets up the next block. Starting
     then would send the next block to the old address, so a channel with no count left waits for the next setup */
  if ((mem_get_si (DMAC2_BASE + 0x08) & 0xffff) == 0)
    return;
  dma_busy = 1;
  if (getenv ("SDLOG"))
    fprintf (stderr, "SD: DMA %s sar %08lx dar %08lx n %lu\n", dir == 1 ? "read" : "write", mem_get_si (DMAC2_BASE),
	     mem_get_si (DMAC2_BASE + 4), mem_get_si (DMAC2_BASE + 8) & 0xffff);
  sar = mem_get_si (DMAC2_BASE + 0x00);
  dar = mem_get_si (DMAC2_BASE + 0x04);
  n = mem_get_si (DMAC2_BASE + 0x08) & 0xffff;
  for (k = 0; k < n && dir; k++)
    {
      if (dir == 1)
	{
	  unsigned int w = buf_read ();
	  mem_put_si (dar, w);
	  dar += 4;
	}
      else
	{
	  buf_write (mem_get_si (sar));
	  sar += 4;
	}
    }
  mem_put_si (DMAC2_BASE + 0x00, sar);
  mem_put_si (DMAC2_BASE + 0x04, dar);
  mem_put_si (DMAC2_BASE + 0x08, 0);
  mem_put_qi (DMAC2_BASE + 0x1c, mem_get_qi (DMAC2_BASE + 0x1c) & ~1);   /* DMCNT.DTE: the transfer is over */
  mem_put_qi (DMAC2_BASE + 0x1e, mem_get_qi (DMAC2_BASE + 0x1e) | 0x10); /* DMSTS.DTIF */
  dma_busy = 0;
  if (mem_get_qi (DMAC2_BASE + 0x13) & 0x10)   /* DMINT.DTIE */
    icu_raise (VEC_DMAC2I);
}

/* ---- register access (called for every I/O byte) ---- */
int
sdhi_access (unsigned int a, int write, unsigned char v, unsigned char *out)
{
  unsigned int off, r, k;
  if (a >= DMAC2_BASE && a < DMAC2_BASE + 0x20)
    {
      if (write && a == DMAC2_BASE + 0x1c && getenv ("SDLOG"))
	fprintf (stderr, "SD: DMCNT <= %02x (DMAST %02x SDDMAEN %x dir %d sts2 %x)\n", v, mem_get_qi (DMAST), reg[SDDMAEN / 4], dir, sts2);
      if (write && a == DMAC2_BASE + 0x1c && (v & 1))
	dma2_try ();            /* DMCNT.DTE set (the byte is already in memory when this hook runs) */
      return 0;
    }
  if (a < SDHI_BASE || a >= SDHI_END)
    return 0;
  off = (a - SDHI_BASE) & ~3;
  k = a & 3;
  if (write)
    {
      wbuf[k] = v;
      if (k != 3)
	return 1;
      r = (unsigned) wbuf[0] << 24 | wbuf[1] << 16 | wbuf[2] << 8 | wbuf[3];
      switch (off)
	{
	case SDCMD:
	  reg[0] = r;
	  command (r);
	  break;
	case SDSTS1:
	  sts1 &= r;            /* write 0 to clear */
	  break;
	case SDSTS2:
	  sts2 &= r | ~0x807fu;   /* only the error bits are cleared by software; BRE / BWE follow the buffer */
	  break;
	case SDBUFR:
	  buf_write (r);
	  break;
	default:
	  reg[off / 4] = r;
	  if (off == SDDMAEN)
	    dma2_try ();
	  break;
	}
      return 1;
    }
  switch (off)
    {
    case SDSTS1:
      r = sts1 | (img ? SDCDMON : 0);
      break;
    case SDSTS2:
      r = sts2 | SCLKDIVEN | 0x80;   /* SD clock can be changed, DAT0 high (not busy) */
      break;
    case SDBUFR:
      if (k == 3)               /* a longword is read from its last byte down */
	latch = buf_read ();
      r = latch;
      break;
    default:
      r = reg[off / 4];
      break;
    }
  *out = r >> (24 - 8 * k);
  return 1;
}

/* Open the card image (read / write). Without an image there is no card */
void
sdhi_init (const char *path)
{
  long size;
  if (!path)
    return;
  img = fopen (path, "r+b");
  if (!img)
    {
      fprintf (stderr, "SD: cannot open %s\n", path);
      return;
    }
  fseek (img, 0, SEEK_END);
  size = ftell (img);
  blocks = (unsigned long long) size / 512;
  if (blocks < 1024)
    {
      fprintf (stderr, "SD: %s is too small\n", path);
      fclose (img);
      img = NULL;
      return;
    }
  fprintf (stderr, "SD: %s (%llu MB)\n", path, blocks / 2048);
}
