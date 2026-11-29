/* Model of the EEPROM on the bit-banged I2C bus of PORT1 (SDA=P14, SCL=P15, open drain).
   Treated as a 256KB part with device address 0xA0, 2-byte addressing, bit1=A16 and bit2=A17
   (the firmware uses addresses such as 0x3EDxx). */
#include <stdio.h>
#include <string.h>
#include "periph.h"

#define EE_SIZE 0x40000
#define SDA_BIT 0x10
#define SCL_BIT 0x20

static unsigned char ee[EE_SIZE];
static unsigned char pdr, podr;     /* copies of the PORT1 direction / output registers */
static int sda_slave = 1;           /* SDA drive on the slave side (0=Low) */
static int last_sda = 1, last_scl = 1;

enum { ST_IDLE, ST_DEV, ST_AH, ST_AL, ST_WDATA, ST_RDATA, ST_NACKED };
static int state = ST_IDLE;
static int bitn;                    /* bit position within the byte, 0..8 */
static unsigned char shift;
static unsigned int addr;
static int block;                   /* A16 */
static int acking;                  /* return ACK on the 9th clock */

void
eeprom_init (const char *path)
{
  FILE *f;
  memset (ee, 0xff, sizeof ee);
  if (path && (f = fopen (path, "rb")))
    {
      fread (ee, 1, sizeof ee, f);
      fclose (f);
    }
}

void
eeprom_save (const char *path)
{
  FILE *f;
  if (path && (f = fopen (path, "wb")))
    {
      fwrite (ee, 1, sizeof ee, f);
      fclose (f);
    }
}

static int
master_sda (void)
{
  return (pdr & SDA_BIT) ? ((podr & SDA_BIT) ? 1 : 0) : 1;
}

static int
master_scl (void)
{
  return (pdr & SCL_BIT) ? ((podr & SCL_BIT) ? 1 : 0) : 1;
}

static int
bus_sda (void)
{
  return master_sda () & sda_slave;
}

/* Process one received byte and return whether to ACK it */
static int
rx_byte (unsigned char b)
{
  switch (state)
    {
    case ST_DEV:
      if ((b & 0xf0) != 0xa0)
	{
	  state = ST_NACKED;
	  return 0;
	}
      block = (b >> 1) & 3;   /* A17:A16 */
      if (b & 1)
	{
	  state = ST_RDATA;
	  addr = (addr & 0xffff) | (block << 16);
	}
      else
	state = ST_AH;
      return 1;
    case ST_AH:
      addr = (block << 16) | (b << 8);
      state = ST_AL;
      return 1;
    case ST_AL:
      addr |= b;
      state = ST_WDATA;
      return 1;
    case ST_WDATA:
      ee[addr % EE_SIZE] = b;
      addr = (addr + 1) % EE_SIZE;
      return 1;
    default:
      return 0;
    }
}

static void
update (void)
{
  int scl = master_scl ();
  int sda = bus_sda ();

  if (scl && last_scl && sda != last_sda)
    {
      /* an SDA change while SCL is High is START/STOP */
      if (!sda)
	state = ST_DEV;
      else
	state = ST_IDLE;
      bitn = 0;
      shift = 0;
      sda_slave = 1;
      acking = 0;
    }
  else if (scl && !last_scl)
    {
      /* rising edge: sample the data */
      if (state == ST_RDATA)
	{
	  if (bitn == 8 && sda)
	    state = ST_NACKED;   /* NACK from the master -> end of transmission */
	}
      else if (state != ST_IDLE && state != ST_NACKED && bitn < 8)
	shift = (shift << 1) | sda;
      bitn++;
    }
  else if (!scl && last_scl && state != ST_IDLE)
    {
      /* falling edge: update the slave output */
      if (bitn == 8 && state != ST_RDATA && state != ST_NACKED)
	{
	  acking = rx_byte (shift);
	  sda_slave = acking ? 0 : 1;
	}
      else if (bitn == 8 && state == ST_RDATA)
	sda_slave = 1;           /* wait for the master's ACK */
      else if (bitn == 9)
	{
	  bitn = 0;
	  shift = 0;
	  sda_slave = 1;
	  if (state == ST_RDATA && !acking)
	    addr = (addr + 1) % EE_SIZE;
	  acking = 0;
	}
      if (state == ST_RDATA && bitn < 8)
	sda_slave = (ee[addr % EE_SIZE] >> (7 - bitn)) & 1;
    }
  last_scl = scl;
  last_sda = bus_sda ();
}

void
eeprom_port_write (unsigned int a, unsigned char v)
{
  if (a == 0x8c001)
    pdr = v;
  else
    podr = v;
  update ();
}

unsigned char
eeprom_port_read (unsigned char stored)
{
  stored &= ~(SDA_BIT | SCL_BIT);
  if (bus_sda ())
    stored |= SDA_BIT;
  if (master_scl ())
    stored |= SCL_BIT;
  return stored;
}
