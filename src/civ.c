/* CI-V (PC link). As with the PC link of the DJ-X100 emulator, no USB / Bluetooth device is modeled; the data is
   handed over at the level of the firmware's own processing.
   Receive: frames are written into the UART receive ring of the built-in Bluetooth module (buffer 0x11711, 876 bytes, write index 0x4DB1A).
         The firmware routine 0xFFEA8904 counts FEs and accepts the frame if the second byte is the destination (RAM 0x164F7, default 0x9C).
   Transmit: the firmware builds the reply (including the FB acknowledgement) at 0x106B4 (0xFFE881EB) and calls 0xFFE88223, which writes the
         terminating FD. At its return instruction (0xFFE88226), if the FD was written inside the buffer at 0x106B4, the bytes from the start up to FD are taken.
   The environment variable CIV_PORT=port opens a TCP listener (127.0.0.1). In interactive mode `civ hex` sends a frame and replies are printed as `CIV hex`. */
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "mem.h"
#include "periph.h"
unsigned int get_reg (int id);

#define RING_BUF 0x11711
#define RING_SIZE 0x36c
#define RING_WIDX 0x4db1a
#define TX_FRAME 0x106b4
#define TX_DONE_PC 0xffe88226

static int lsock = -1, csock = -1;
static unsigned char rx[256];
static int nrx;
static int init;
int civ_interactive;   /* if 1, print replies to stdout as `CIV hex` */

/* Write bytes into the receive ring */
void
civ_inject (const unsigned char *d, int n)
{
  unsigned int w = mem_get_hi (RING_WIDX);
  int k;
  for (k = 0; k < n; k++)
    {
      mem_put_qi (RING_BUF + w, d[k]);
      w = (w + 1) % RING_SIZE;
    }
  mem_put_hi (RING_WIDX, w);
}

static void
civ_init (void)
{
  const char *p = getenv ("CIV_PORT");
  struct sockaddr_in a;
  int one = 1;
  init = 1;
  if (!p || !atoi (p))
    return;
  lsock = socket (AF_INET, SOCK_STREAM, 0);
  setsockopt (lsock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  memset (&a, 0, sizeof a);
  a.sin_family = AF_INET;
  a.sin_port = htons (atoi (p));
  a.sin_addr.s_addr = htonl (INADDR_LOOPBACK);
  if (bind (lsock, (struct sockaddr *) &a, sizeof a) || listen (lsock, 1))
    {
      fprintf (stderr, "CI-V: cannot open port %s\n", p);
      close (lsock);
      lsock = -1;
      return;
    }
  fcntl (lsock, F_SETFL, O_NONBLOCK);
  fprintf (stderr, "CI-V: listening on tcp 127.0.0.1:%s\n", p);
}

/* Called periodically: accept and receive on TCP (split at FD and pushed into the ring) */
void
civ_poll (void)
{
  unsigned char b[256];
  int n, k;
  if (!init)
    civ_init ();
  if (lsock >= 0 && csock < 0)
    {
      csock = accept (lsock, NULL, NULL);
      if (csock >= 0)
	{
	  fcntl (csock, F_SETFL, O_NONBLOCK);
	  fprintf (stderr, "CI-V: connected\n");
	}
    }
  if (csock < 0)
    return;
  n = (int) recv (csock, b, sizeof b, 0);
  if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK))
    {
      close (csock);
      csock = -1;
      nrx = 0;
      fprintf (stderr, "CI-V: disconnected\n");
      return;
    }
  for (k = 0; k < n; k++)
    {
      if (nrx < (int) sizeof rx)
	rx[nrx++] = b[k];
      if (b[k] == 0xfd)
	{
	  civ_inject (rx, nrx);
	  nrx = 0;
	}
    }
}

/* Called from the run loop on every instruction: at the point where a reply has been completed, take it out and send it */
void
civ_hook (unsigned int addr)
{
  unsigned char f[64];
  int n = 0, k;
  if (addr != TX_DONE_PC)
    return;
  {
    unsigned int at = get_reg (1);   /* address where FD was written */
    if (at < TX_FRAME || at >= TX_FRAME + 64)
      return;
  }
  while (n < (int) sizeof f)
    {
      f[n] = mem_get_qi (TX_FRAME + n);
      if (f[n++] == 0xfd)
	break;
    }
  if (csock >= 0)
    send (csock, f, n, 0);
  if (civ_interactive)
    {
      printf ("CIV ");
      for (k = 0; k < n; k++)
	printf ("%02X", f[k]);
      printf ("\n");
      fflush (stdout);
    }
  else
    {
      fprintf (stderr, "CI-V TX:");
      for (k = 0; k < n; k++)
	fprintf (stderr, " %02X", f[k]);
      fprintf (stderr, "\n");
    }
}
