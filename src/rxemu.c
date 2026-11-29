/* Runs the image of the IC-R30 main CPU (RX64M, big endian) on GDB sim/rx.
   Usage: rxemu [-n max instructions] [-l I/O log] [-T instruction count to start tracing at] image.bin */
#include "config.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <setjmp.h>
#include "cpu.h"
#include "mem.h"
#include "err.h"
#include "misc.h"
#include "bfd.h"
#include "trace.h"
#include "periph.h"
#include "c55/r30dsp.h"
#include "sdr.h"
#include <math.h>
#include <time.h>
#include <pthread.h>
#ifdef __APPLE__
#include <pthread/qos.h>
#endif
#include <fcntl.h>
#include <signal.h>

#define ROM_BASE 0xffe00000u

/* History of the most recent PCs (shown on stop) */
#define HIST 64
static unsigned int pc_hist[HIST];

static void
fill (unsigned int start, unsigned int len, unsigned char v)
{
  static unsigned char z[4096];
  unsigned int a;
  memset (z, v, sizeof z);
  for (a = start; a - start < len; a += sizeof z)
    mem_put_blk (a, z, sizeof z);
}

static const char *ram_dump_path;

int dsp_enabled;
static unsigned int cpi;

/* Interactive mode (-i): handle commands from stdin and reply with one line on stdout */
static int interactive;
static char cmdbuf[512];
static int cmdlen;

static void
put_hex (const unsigned char *p, int n)
{
  static const char hx[] = "0123456789abcdef";
  int i;
  for (i = 0; i < n; i++)
    {
      putchar (hx[p[i] >> 4]);
      putchar (hx[p[i] & 15]);
    }
}

/* Environment variable INJECT=t_ms:buf:size:widx:hex[,..] (buf/size/widx in hex): at time t_ms, write bytes into the ring buffer buf (size bytes,
   the write index widx is BE 16-bit) and advance the write index. Used to push data into the firmware's receive rings, e.g. for CI-V */
struct inject { double t; unsigned int buf, size, widx; unsigned char d[64]; int n; };
static struct inject injects[16];
static int ninject, next_inject;

static void
inject_init (void)
{
  const char *s = getenv ("INJECT");
  while (s && ninject < 16)
    {
      struct inject *j = &injects[ninject];
      char hex[160];
      int k;
      if (sscanf (s, "%lf:%x:%x:%x:%159[0-9a-fA-F]", &j->t, &j->buf, &j->size, &j->widx, hex) != 5)
	break;
      for (k = 0; hex[2 * k] && hex[2 * k + 1] && k < 64; k++)
	{
	  unsigned int b;
	  sscanf (hex + 2 * k, "%2x", &b);
	  j->d[k] = b;
	}
      j->n = k;
      ninject++;
      s = strchr (s, ',');
      if (s)
	s++;
    }
}

static void
inject_tick (double now_ms)
{
  /* Environment variable USBCONN=1: hold the USB state (RAM 0x1112B, 2 = connected) (as with the PC link of the DJ-X100 emulator, no USB device is modeled) */
  static int usbconn = -1;
  if (usbconn < 0)
    usbconn = getenv ("USBCONN") && atoi (getenv ("USBCONN"));
  if (usbconn && now_ms > 6000)
    {
      mem_put_qi (0x1112b, 2);
      mem_put_qi (0x10ff1, 1);   /* connected flag (set by the USB state change event: 0xFFEA3225) */
    }
  while (next_inject < ninject && injects[next_inject].t <= now_ms)
    {
      struct inject *j = &injects[next_inject++];
      unsigned int w = mem_get_hi (j->widx);
      int k;
      for (k = 0; k < j->n; k++)
	{
	  mem_put_qi (j->buf + w, j->d[k]);
	  w = (w + 1) % j->size;
	}
      mem_put_hi (j->widx, w);
      fprintf (stderr, "INJECT %d bytes -> %05x (write index %05x = %u) at %.0f ms\n", j->n, j->buf, j->widx, w, now_ms);
    }
}

/* Receive level in dBm -> A/D value of the RSSI. The firmware compares 1/4 of the low 10 bits with the factory calibration values (defaults: S0 = 0x40 @ -117dBm,
   S3 = 0x60 @ -113dBm, full scale = 0x80 @ -102dBm; the adjustment points in the service manual), so a piecewise-linear curve through those points is used */
static unsigned int
rssi_raw (double dbm)
{
  static const double pt[][2] = { { -140, 0x10 }, { -117, 0x40 }, { -113, 0x60 }, { -102, 0x80 }, { -40, 0xf8 } };
  int i;
  double r = pt[0][1];
  for (i = 0; i < 4; i++)
    if (dbm >= pt[i][0])
      r = pt[i][1] + (pt[i + 1][1] - pt[i][1]) * (fmin (dbm, pt[i + 1][0]) - pt[i][0]) / (pt[i + 1][0] - pt[i][0]);
  return (unsigned int) (r * 4);
}

/* Measure the SDR channel and set the RSSI and the noise squelch. The threshold follows the radio's SQL setting (channel data +6, RAM 0x55242 / 0x55266:
   0 = OPEN, 1 = AUTO, 2-10 = LEVEL 1-9). OPEN is always open. AUTO opens when the SNR is at least SQL_SNR dB (default 5), and
   LEVEL n opens at 4 + 3(n-1) dB (LEVEL1 = 4dB to LEVEL9 = 28dB). It closes 2dB below the opening threshold (hysteresis;
   with a real SDR the SNR of noise alone fluctuates up to about 3dB). AUTO on the real radio counts noise pulses; here the SNR is used instead */
static void
rf_update (double t_sec)
{
  static double sql_snr = -1;
  static int busy[2];
  double dbm, snr;
  int ch;
  if (sql_snr < 0)
    sql_snr = getenv ("SQL_SNR") ? atof (getenv ("SQL_SNR")) : 5;
  (void) t_sec;
  for (ch = 0; ch < 2; ch++)
    if (sdr_level (ch, &dbm, &snr))
      {
	unsigned int sql = mem_get_qi (0x55242 + 0x24 * ch);
	double th = sql == 0 ? -1e9 : sql == 1 ? sql_snr : 4 + 3.0 * (sql - 2);
	busy[ch] = busy[ch] ? snr >= th - 2 : snr >= th;
	rf_set (ch, rssi_raw (dbm), busy[ch]);
      }
    else
      {
	busy[ch] = 0;
	rf_set (ch, rssi_raw (-140), 0);   /* outside the SDR band: no signal */
      }
}

/* Follow real time: wait when the simulation time gets ahead of real time (the default in interactive mode; the environment variable REALTIME=0 disables it,
   REALTIME=1 enables it in non-interactive mode too). A real SDR and audio playback advance in real time, so running too fast piles up audio that is then discarded */
static int realtime;

static void
pace_realtime (double sim_s)
{
  static struct timespec t0;
  static int init;
  struct timespec now;
  double wall;
  if (!init)
    {
      init = 1;
      clock_gettime (CLOCK_MONOTONIC, &t0);
    }
  clock_gettime (CLOCK_MONOTONIC, &now);
  wall = (now.tv_sec - t0.tv_sec) + (now.tv_nsec - t0.tv_nsec) * 1e-9;
  if (sim_s > wall + 0.005)
    {
      double d = sim_s - wall;
      struct timespec ts = { (time_t) d, (long) ((d - (time_t) d) * 1e9) };
      nanosleep (&ts, NULL);
    }
}

static int
do_command (char *line)
{
  char a[64], b[64];
  if (sscanf (line, "key %63s %63s", a, b) == 2)
    key_set (key_index (a), atoi (b));
  else if (!strncmp (line, "lcd", 3))
    {
      unsigned char fb[5120];
      int i;
      for (i = 0; i < 5120; i++)
	fb[i] = mem_get_qi (0x3d2f9 + i);
      fputs ("LCD ", stdout);
      put_hex (fb, sizeof fb);
      putchar ('\n');
    }
  else if (!strncmp (line, "audio", 5))
    {
      static int16_t au[48000];
      int n = dsp_enabled ? r30dsp_audio (au, 48000) : 0;
      fputs ("AUDIO ", stdout);
      put_hex ((unsigned char *) au, n * 2);
      putchar ('\n');
    }
  else if (sscanf (line, "freq %63s", a) == 1)
    {
      /* Have the firmware set the frequency of chain 0 with the CI-V frequency command (command 05, 5 BCD bytes, lowest digits first).
         Rewriting RAM and turning the dial back and forth made the display pass through a value that was off by one step */
      unsigned long long hz = strtoull (a, 0, 10);
      unsigned char d[11] = { 0xfe, 0xfe, 0x9c, 0xe0, 0x05 };
      int i;
      for (i = 0; i < 5; i++)
	{
	  d[5 + i] = (unsigned char) ((hz % 10) | ((hz / 10 % 10) << 4));
	  hz /= 100;
	}
      d[10] = 0xfd;
      civ_inject (d, sizeof d);
    }
  else if (!strncmp (line, "spec", 4))
    {
      /* For the spectrum display: `SPEC band_rate center_Hz rx_Hz band pre_channel post_channel`. IQ is float (re, im) LE in hex;
         band is 2048 pairs of raw IQ from the source and the channel is 1024 pairs each of the 76.8kHz of chain 0 (before / after the filter). `SPEC -` if there is no source */
      static float band[2 * 2048], pre[2 * 1024], post[2 * 1024];
      double rate = 0, center = 0, crate, rx = 0;
      int nb = sdr_spec (0, band, 2048, &rate, &center);
      int n1 = sdr_spec (1, pre, 1024, &crate, &rx);
      int n2 = sdr_spec (2, post, 1024, &crate, &rx);
      if (nb <= 0)
	puts ("SPEC -");
      else
	{
	  printf ("SPEC %.0f %.0f %.0f ", rate, center, rx);
	  put_hex ((unsigned char *) band, nb * 8);
	  putchar (' ');
	  put_hex ((unsigned char *) pre, n1 * 8);
	  putchar (' ');
	  put_hex ((unsigned char *) post, n2 * 8);
	  putchar ('\n');
	}
    }
  else if (sscanf (line, "iqrec %63s", a) == 1)
    {
      /* IQ recording: `iqrec directory` starts it and `iqrec stop` ends it. Replies `IQREC path` or `IQREC stop` */
      const char *path = sdr_iqrec (strcmp (a, "stop") ? a : NULL);   /* "" if there is no SDR */
      printf ("IQREC %s\n", *path ? path : "stop");
    }
  else if (sscanf (line, "civ %63s", a) == 1)
    {
      /* Push a CI-V frame (hex) into the receive ring. The reply comes back as `CIV hex` */
      unsigned char d[32];
      int n = 0;
      unsigned int b;
      while (n < 32 && a[2 * n] && sscanf (a + 2 * n, "%2x", &b) == 1)
	d[n++] = b;
      civ_inject (d, n);
    }
  else if (sscanf (line, "enc %63s", a) == 1)
    enc_turn (atoi (a));
  else if (sscanf (line, "poke %63s %63s", a, b) == 2)
    mem_put_qi (strtoul (a, 0, 16), strtoul (b, 0, 16));
  else if (!strncmp (line, "stat", 4))
    printf ("STAT %llu %.1f %u %u %u\n", cur_step, cur_step * (double) cpi / 120000.0,
	    (unsigned) mem_get_si (0x5523c), (unsigned) mem_get_qi (0x55240), (unsigned) mem_get_qi (0x55264));
  else if (!strncmp (line, "quit", 4))
    return 1;
  fflush (stdout);
  return 0;
}

/* On SIGTERM / SIGHUP / SIGINT, save the EEPROM and exit, as quit does */
static volatile sig_atomic_t stop_signal;

static void
on_stop_signal (int sig)
{
  (void) sig;
  stop_signal = 1;
}

/* exit if 1 */
static int
poll_commands (void)
{
  char c;
  ssize_t r;
  if (stop_signal)
    return 1;
  while ((r = read (0, &c, 1)) == 1)
    {
      if (c == '\n')
	{
	  cmdbuf[cmdlen] = 0;
	  cmdlen = 0;
	  if (do_command (cmdbuf))
	    return 1;
	}
      else if (cmdlen < (int) sizeof cmdbuf - 1)
	cmdbuf[cmdlen++] = c;
    }
  /* Exit when stdin is closed (the GUI ended without sending quit). Carrying on would leave the process holding the dongle and the EEPROM unsaved */
  return r == 0;
}

/* Advance the DSP (c55sim) in step with CPU time. The DSP runs at 196.608MHz and one CPU instruction is taken as one 120MHz clock */
int dsp_enabled;
static unsigned long long dsp_done;
/* ICLK cycles per instruction (environment variable CPI, default 1; the DJ-X100 emulator uses 4) */
static unsigned int cpi = 1;

static int dsp_threaded;

static void
dsp_sync (unsigned long long now)
{
  unsigned long long target = now * 196608 / 120000;
  if (dsp_threaded)
    {
      r30dsp_set_target (target);
      return;
    }
  if (dsp_enabled && target > dsp_done + 256)
    {
      r30dsp_run_to (target);
      dsp_done = target;
    }
}

/* Write the internal RAM 0x0-0x7FFFF to a file */
static void
dump_ram (void)
{
  FILE *f;
  unsigned int a;
  if (!ram_dump_path || !(f = fopen (ram_dump_path, "wb")))
    return;
  for (a = 0; a < 0x80000; a++)
    fputc (a == 0 ? 0 : mem_get_qi (a), f);
  fclose (f);
}

static void
dump_state (const char *why)
{
  int i;
  dump_ram ();
  icu_report ();
  if (dsp_enabled)
    {
      r30dsp_stat ds;
      r30dsp_status (&ds);
      fprintf (stderr, "DSP: pc %06X cycles %llu insns %llu halted %d idle %d %s\n", ds.dsp_pc, ds.cycles, ds.insns,
	       ds.halted, ds.idle, ds.error);
      r30dsp_report (stderr);
      sdr_report (stderr);
      r30dsp_close ();
    }
  fprintf (stderr, "\n== %s: step=%llu pc=%08x psw=%08x isp=%08x usp=%08x intb=%08x\n",
	   why, cur_step, (unsigned) regs.r_pc, (unsigned) regs.r_psw,
	   (unsigned) regs.r_isp, (unsigned) regs.r_usp, (unsigned) regs.r_intb);
  for (i = 0; i < 16; i++)
    fprintf (stderr, "r%-2d=%08x%s", i, (unsigned) regs.r[i], (i % 4 == 3) ? "\n" : "  ");
  {
    /* show the values on the stack that look like ROM/RAM addresses (return address candidates) */
    unsigned int stk = (regs.r_psw & FLAGBIT_U) ? regs.r_usp : regs.r_isp, k;
    fprintf (stderr, "stack ret candidates:");
    for (k = 0; k < 64; k++)
      {
	unsigned int w = mem_get_si (stk + k * 4);
	if (w >= ROM_BASE)
	  fprintf (stderr, " [%u]%08x", k, w);
      }
    fprintf (stderr, "\n");
  }
  fprintf (stderr, "last pcs:");
  for (i = 0; i < HIST; i++)
    {
      unsigned int p = pc_hist[(cur_step + i) % HIST];
      if (i % 8 == 0)
	fprintf (stderr, "\n ");
      fprintf (stderr, " %08x", p);
    }
  fprintf (stderr, "\n");
}

int
main (int argc, char **argv)
{
  unsigned long long max_steps = 50000000ULL, trace_from = ~0ULL;
  const char *log_path = "io.log";
  const char *ram_dump = NULL;
  const char *ee_path = NULL;
  const char *sd_path = NULL;   /* SD card image (-C) */
  const char *flash_path = NULL;   /* code flash kept across runs (-F) */
  const char *dsp_bin = NULL, *dsp_dis = NULL;
  const char *sdr_spec = NULL;
  double sdr_gain = NAN;
  FILE *cov = NULL;
  FILE *samp = getenv ("SAMPLE") ? fopen (getenv ("SAMPLE"), "w") : NULL; /* PC sampling output */
  unsigned long long waits = 0;
  /* Environment variable POKE=step:addr:val[,..] (step in decimal, addr/val in hex): write one byte to RAM at that instruction count */
  struct { unsigned long long t; unsigned int a, v; int done; } pokes[16];
  int npoke = 0;
  if (getenv ("POKE"))
    {
      const char *q = getenv ("POKE");
      while (npoke < 16 && sscanf (q, "%llu:%x:%x", &pokes[npoke].t, &pokes[npoke].a, &pokes[npoke].v) == 3)
	{
	  pokes[npoke++].done = 0;
	  q = strchr (q, ',');
	  if (!q)
	    break;
	  q++;
	}
    }
  /* Environment variable BREAK=addr[,count]: dump the state each time that PC is reached (3 times by default) */
  unsigned int brk_pc = 0, brk_left = 0, brk_val = 0;
  int debug_on;   /* any of the debugging aids below is enabled */
  int brk_reg = -1;   /* BREAK=addr,count,rN=value adds a register condition */
  if (getenv ("BREAK"))
    {
      brk_left = 3;
      sscanf (getenv ("BREAK"), "%x,%u,r%d=%x", &brk_pc, &brk_left, &brk_reg, &brk_val);
    }
  static unsigned char *seen_pc;
  int o, rc;
  FILE *f;
  unsigned char *img;
  long sz;

  while ((o = getopt (argc, argv, "n:l:T:D:P:E:C:F:S:L:R:G:i")) != -1)
    switch (o)
      {
      case 'n': max_steps = strtoull (optarg, 0, 0); break;
      case 'l': log_path = optarg; break;
      case 'T': trace_from = strtoull (optarg, 0, 0); break;
      case 'D': ram_dump = optarg; break;
      case 'P': cov = fopen (optarg, "w"); break;
      case 'E': ee_path = optarg; break;
      case 'C': sd_path = optarg; break;
      case 'F': flash_path = optarg; break;
      case 'S': dsp_bin = optarg; break;
      case 'L': dsp_dis = optarg; break;
      case 'R': sdr_spec = optarg; break;
      case 'G': sdr_gain = atof (optarg); break;
      case 'i': interactive = 1; civ_interactive = 1; break;
      default:
	fprintf (stderr, "usage: rxemu [-n steps] [-l iolog] [-T trace_from] [-D ramdump] [-P coverage] [-E eeprom.bin] [-S dsp.bin -L dsp.dis] [-R sdr] [-G gain] image.bin\n");
	return 1;
      }
  if (optind >= argc)
    {
      fprintf (stderr, "image required\n");
      return 1;
    }

  f = fopen (argv[optind], "rb");
  if (!f)
    {
      perror (argv[optind]);
      return 1;
    }
  fseek (f, 0, SEEK_END);
  sz = ftell (f);
  fseek (f, 0, SEEK_SET);
  img = malloc (sz);
  if (fread (img, 1, sz, f) != (size_t) sz)
    return 1;
  fclose (f);
  io_log = fopen (log_path, "w");

  ram_dump_path = ram_dump;
  init_regs ();
  init_mem ();
  rx_in_gdb = 1;
  rx_big_endian = 1;
  execution_error_init_standalone ();
  execution_error_set_action (SIM_ERR_READ_UNWRITTEN_BYTES, SIM_ERRACTION_WARN);
  execution_error_set_action (SIM_ERR_READ_UNWRITTEN_PAGES, SIM_ERRACTION_WARN);
  execution_error_set_action (SIM_ERR_CORRUPT_STACK, SIM_ERRACTION_IGNORE);
  /* on RX, address 0 is ordinary RAM too */
  execution_error_set_action (SIM_ERR_NULL_POINTER_DEREFERENCE, SIM_ERRACTION_IGNORE);

  /* RX64M memory map: zero-initialize the internal RAM, I/O, extended RAM and the standby RAM equivalent */
  fill (0x00000000, 0x00080000, 0);
  fill (0x00080000, 0x00080000, 0);
  fill (0x007f0000, 0x00010000, 0);
  fill (0x00800000, 0x00060000, 0);
  /* erased flash: 64KB of data flash and the lower 2MB of code flash */
  fill (0x00100000, 0x00010000, 0xff);
  fill (0xffc00000, 0x00200000, 0xff);
  /* place the 2MB image in the upper code flash */
  mem_put_blk (ROM_BASE, img, sz);
  faci_load (flash_path);   /* -F: the code flash (both 2 MB halves) from the previous run replaces the image */
  if (interactive)
    {
      signal (SIGTERM, on_stop_signal);
      signal (SIGHUP, on_stop_signal);
      signal (SIGINT, on_stop_signal);
      fcntl (0, F_SETFL, fcntl (0, F_GETFL) | O_NONBLOCK);
      if (max_steps == 50000000ULL)
	max_steps = ~0ULL;
    }
  if (getenv ("CPI"))
    cpi = atoi (getenv ("CPI")) > 0 ? atoi (getenv ("CPI")) : 1;
  if (getenv ("WATCH"))
    sscanf (getenv ("WATCH"), "%x-%x", &watch_lo, &watch_hi);
  if (getenv ("RWATCH"))
    sscanf (getenv ("RWATCH"), "%x-%x", &rwatch_lo, &rwatch_hi);
#ifdef __APPLE__
  /* Put the CPU interpreter thread on a performance core (as SDR and dongle threads are added it gets pushed to the efficiency cores and slows down) */
  pthread_set_qos_class_self_np (QOS_CLASS_USER_INTERACTIVE, 0);
#endif
  realtime = getenv ("REALTIME") ? atoi (getenv ("REALTIME")) : interactive;
  keys_init ();
  inject_init ();
  eeprom_init (ee_path);
  sdhi_init (sd_path);
  if (dsp_bin && dsp_dis)
    {
      const char *e = r30dsp_init (dsp_bin, dsp_dis, getenv ("DSP_IOLOGFILE"));
      if (e)
	{
	  fprintf (stderr, "DSP: %s\n", e);
	  return 1;
	}
      dsp_enabled = 1;
      fprintf (stderr, "DSP loaded: %s\n", dsp_bin);
      if (sdr_spec)
	{
	  if (sdr_open (sdr_spec, sdr_gain))
	    return 1;
	  r30dsp_set_if_source (sdr_if_pair, NULL);
	  r30dsp_set_rx_source (sdr_det_pair, NULL);
	}
      r30dsp_set_audio_mix (audio_mix);
      /* The DSP runs in a separate thread by default (environment variable DSP_THREAD=0 for sequential execution) */
      if (!getenv ("DSP_THREAD") || atoi (getenv ("DSP_THREAD")))
	{
	  r30dsp_start_thread ();
	  dsp_threaded = 1;
	}
    }
  periph_enabled = 1;

  regs.r_pc = mem_get_si (0xfffffffc);
  regs.r_psw = 0;
  fprintf (stderr, "rxemu %s\n", RXEMU_VERSION);
  fprintf (stderr, "reset vector = %08x, image %ld bytes at %08x\n",
	   (unsigned) regs.r_pc, sz, ROM_BASE);

  rc = setjmp (decode_jmp_buf);
  if (rc != 0)
    {
      /* sim/rx leaves through here on WAIT. The firmware only executes WAIT to power the radio off (power key held, 0xFFEA7E14):
         SBYCR.SSBY and DPSBYCR.DPSBY are set, so it is deep software standby. Waking up resets the MCU and boots again, which is
         what a new run does, so the run ends here with the EEPROM saved. The GUI starts the emulator again on the power key */
      if (RX_STOPPED (rc) && RX_STOP_SIG (rc) == 0 && (mem_get_hi (0x8000c) & 0x8000) && (mem_get_qi (0x8c280) & 0x80))
	{
	  dump_state ("deep software standby (power off)");   /* also stops the DSP thread */
	  if (interactive)
	    {
	      puts ("POWER off");
	      fflush (stdout);
	    }
	  eeprom_save (ee_path);
	  faci_save ();
	  if (io_log)
	    fclose (io_log);
	  return 0;
	}
      dump_state ("longjmp");
      return 2;
    }

  debug_on = cov || samp || trace_from != ~0ULL || brk_left;
  for (cur_step = 0; cur_step < max_steps; cur_step++)
    {
      cur_pc = regs.r_pc;
      pc_hist[cur_step % HIST] = cur_pc;
      /* Avoid a function call on every instruction; only compare against the hook entries (taking out CI-V replies, fast paths for heavy routines) */
      if (__builtin_expect (cur_pc == 0xffe88226, 0))
	civ_hook (cur_pc);
      if (__builtin_expect (cur_pc == 0xfff021ee || cur_pc == 0xfff2de92, 0) && !trace && !cov)
	{
	  unsigned int fn = fastpath (cur_pc);
	  if (fn)
	    {
	      cur_step += fn - 1;
	      continue;
	    }
	}
      /* Debugging aids (coverage, trace, PC sampling, break): one branch when none is enabled */
      if (__builtin_expect (debug_on, 0))
	{
	  if (cov)
	    {
	      /* record the PCs executed for the first time, in order (ROM and RAM only) */
	      unsigned int idx = cur_pc >= ROM_BASE ? cur_pc - ROM_BASE
		: cur_pc < 0x80000 ? 0x200000 + cur_pc : 0xffffffff;
	      if (!seen_pc)
		seen_pc = calloc (0x280000, 1);
	      if (idx != 0xffffffff && !seen_pc[idx])
		{
		  unsigned int prev = pc_hist[(cur_step + HIST - 1) % HIST];
		  seen_pc[idx] = 1;
		  fprintf (cov, "%08x %llu from %08x\n", cur_pc, cur_step, prev);
		}
	    }
	  trace = (cur_step >= trace_from);
	  if (trace)
	    {
	      printf ("\n");
	      printf ("PC %08x", cur_pc);
	    }
	  if (samp && cur_step % 9973 == 0)
	    fprintf (samp, "%08x\n", cur_pc);
	}
      if ((cur_step & 15) == 0)
	{
	  timers_tick (cur_step * cpi);
	  icu_accept ();
	  dsp_sync (cur_step * cpi);
	}
      if (sdr_spec && (cur_step & 0x3ffff) == 0)   /* the band scope switches chain 1 quickly, so follow it at the same interval as the level updates */
	{
	  /* tell the SDR the frequency the firmware tuned to (the first 32 bits of the channel data 0x5523C + 36 x chain) */
	  unsigned int f0 = mem_get_si (0x5523c), f1 = mem_get_si (0x55260);
	  if (f0)
	    sdr_set_freq (0, f0);
	  if (f1)
	    sdr_set_freq (1, f1);
	  /* the actual receive mode is at +4 of the channel data (0x15528 / 0x15590 hold the setting, where 15 = automatic by band) */
	  sdr_set_mode (0, mem_get_qi (0x55240));
	  sdr_set_mode (1, mem_get_qi (0x55264));
	}
      if (sdr_spec && (cur_step & 0x3ffff) == 0)
	rf_update (cur_step * (double) cpi / 120e6);
      if (realtime && (cur_step & 0x3ffff) == 0)
	pace_realtime (cur_step * (double) cpi / 120e6);
      if (interactive && (cur_step & 0x3ffff) == 0 && poll_commands ())
	break;
      if ((cur_step & 0x3fff) == 0)
	{
	  /* SWRR = A501h: the MCU restarts, which is a new run (the GUI starts the emulator again at once) */
	  if (sw_reset)
	    {
	      dump_state ("software reset");
	      if (interactive)
		{
		  puts ("POWER reset");
		  fflush (stdout);
		}
	      eeprom_save (ee_path);
	      faci_save ();
	      if (io_log)
		fclose (io_log);
	      return 0;
	    }
	  keys_tick (cur_step * (double) cpi / 120000.0);   /* converted to ms at ICLK 120MHz */
	  inject_tick (cur_step * (double) cpi / 120000.0);
	  /* Advance the SDR processing in small steps and slightly ahead (10ms). The DSP comes to read the detector output and audio up to the CPU time,
	     so advancing it in one go at the level update (about every 9ms) ran the supply dry, and the zeros inserted broke D-STAR sync and audio */
	  if (sdr_spec)
	    sdr_pump (cur_step * (double) cpi / 120e6 + 0.01);
	  civ_poll ();
	}
      if (npoke && (cur_step & 1023) == 0)
	{
	  int k;
	  for (k = 0; k < npoke; k++)
	    if (!pokes[k].done && cur_step >= pokes[k].t)
	      {
		mem_put_qi (pokes[k].a, pokes[k].v);
		pokes[k].done = 1;
		fprintf (stderr, "POKE %08x <= %02x at step %llu\n", pokes[k].a, pokes[k].v, cur_step);
	      }
	}
      if (__builtin_expect (debug_on, 0) && brk_left && cur_pc == brk_pc && (brk_reg < 0 || get_reg (brk_reg) == brk_val))
	{
	  brk_left--;
	  dump_state ("break");
	}
      rc = decode_opcode ();
      if (trace)
	trace_register_changes ();
      if (RX_STOPPED (rc) && RX_STOP_SIG (rc) == 0)
	{
	  /* WAIT: only let time pass until an interrupt is accepted */
	  while (cur_step < max_steps)
	    {
	      cur_step += 16;
	      timers_tick (cur_step * cpi);
	      dsp_sync (cur_step * cpi);
	      if (icu_accept ())
		break;
	    }
	  waits++;
	  continue;
	}
      if (!RX_STEPPED (rc))
	{
	  dump_state (RX_STOPPED (rc) ? "stopped" : "exited/break");
	  return 3;
	}
    }
  dump_state ("step limit");
  fprintf (stderr, "wait count=%llu\n", waits);
  eeprom_save (ee_path);
  faci_save ();
  if (io_log)
    fclose (io_log);
  return 0;
}
