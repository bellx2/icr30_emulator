/* Simulation of the built-in GPS module (SCI2, 9600bps).
   The firmware sends commands such as "@GSTP" and "@GSOP 1 1000 0" and waits for the reply "[GSTP] Done"
   (the command and reply strings are those found in the firmware; the format appears to be that of the CXD5603 family).
   While positioning, NMEA (GGA / RMC / ZDA) is returned every second. The time is taken from the PC clock (UTC).
   The firmware sets its clock only while it has a fix (GPS time correction), so a fix is always reported.
   The environment variable GPS=0 disables it (no replies); GPS_POS=lat,lon (decimal degrees, south / west negative) sets the position. Default 0,0 (a placeholder). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "periph.h"

static char cmd[64];
static int cmd_len;
static int running;                 /* positioning (started by @GSP / @GCD etc., stopped by @GSTP) */
static unsigned long long next_at;  /* ICLK time of the next NMEA output */
static int enabled = -1;
static double lat, lon;

static void
init (void)
{
  enabled = !(getenv ("GPS") && atoi (getenv ("GPS")) == 0);
  if (getenv ("GPS_POS"))
    sscanf (getenv ("GPS_POS"), "%lf,%lf", &lat, &lon);
}

/* Send with a checksum appended */
static void
send_nmea (const char *body)
{
  char line[160];
  unsigned char cs = 0;
  const char *q;
  for (q = body; *q; q++)
    cs ^= (unsigned char) *q;
  snprintf (line, sizeof line, "$%s*%02X\r\n", body, cs);
  sci_rx_push (2, line, strlen (line));
}

/* Degrees -> NMEA "degrees and minutes" notation */
static void
dm (char *out, int n, double deg, int lon_digits, char pos, char neg)
{
  char h = deg < 0 ? neg : pos;
  int d;
  if (deg < 0)
    deg = -deg;
  d = (int) deg;
  snprintf (out, n, "%0*d%07.4f,%c", lon_digits, d, (deg - d) * 60, h);
}

static void
send_fix (void)
{
  time_t t = time (NULL);
  struct tm u;
  char b[128], la[24], lo[24];
  gmtime_r (&t, &u);
  dm (la, sizeof la, lat, 2, 'N', 'S');
  dm (lo, sizeof lo, lon, 3, 'E', 'W');
  snprintf (b, sizeof b, "GPGGA,%02d%02d%02d.00,%s,%s,1,08,1.0,40.0,M,,M,,", u.tm_hour, u.tm_min, u.tm_sec, la, lo);
  send_nmea (b);
  snprintf (b, sizeof b, "GPRMC,%02d%02d%02d.00,A,%s,%s,0.0,0.0,%02d%02d%02d,,,A", u.tm_hour, u.tm_min, u.tm_sec, la, lo,
	    u.tm_mday, u.tm_mon + 1, u.tm_year % 100);
  send_nmea (b);
  snprintf (b, sizeof b, "GPZDA,%02d%02d%02d.00,%02d,%02d,%04d,,", u.tm_hour, u.tm_min, u.tm_sec, u.tm_mday,
	    u.tm_mon + 1, u.tm_year + 1900);
  send_nmea (b);
}

/* One byte sent by the firmware */
void
gps_tx (unsigned char v)
{
  if (enabled < 0)
    init ();
  if (!enabled)
    return;
  if (v == '@')
    cmd_len = 0;
  if (v == '\r')
    return;
  if (v == '\n')
    {
      char name[16], reply[32];
      if (cmd_len > 1 && cmd[0] == '@' && sscanf (cmd + 1, "%15[A-Z]", name) == 1)
	{
	  snprintf (reply, sizeof reply, "[%s] Done\r\n", name);
	  sci_rx_push (2, reply, strlen (reply));
	  if (!strcmp (name, "GSTP"))
	    running = 0;
	  else if (!strcmp (name, "GSP") || !strcmp (name, "GCD") || !strcmp (name, "GSR"))
	    running = 1;
	}
      cmd_len = 0;
      return;
    }
  if (cmd_len < (int) sizeof cmd - 1)
    {
      cmd[cmd_len++] = v;
      cmd[cmd_len] = 0;
    }
}

void
gps_tick (unsigned long long now)
{
  if (!running)
    return;
  if (now < next_at)
    return;
  next_at = now + 120000000ULL;   /* 1 second (ICLK 120MHz) */
  send_fix ();
}
