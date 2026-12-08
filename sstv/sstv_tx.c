/* sstv_tx.c -- SSTV from a transmitter's DAC, fed over the PAL link.  */

#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "../include/pal_link.h"
#include "sstv_mod.h"

#define BATCH_LINES 64
#define MARGIN_MIN  10e3	/* carrier from 0 or fs/2, Hz */
#define MARGIN_FAIR 100e3
#define SEND_IDLE_S 10

static volatile sig_atomic_t g_stop;

static void
on_sig (int sig)
{
  (void) sig;
  g_stop = 1;
}

/* The (Hz, ms) pairs of F between two of QUIET_MS without a tone; the
   number of pairs in *N, or NULL.  */
static double *
tones_load (FILE *f, double quiet_ms, size_t *n)
{
  const size_t pair = 2 * sizeof (double);
  size_t cap = 1 << 16, got = 0, r;
  double *v = malloc (cap * sizeof (*v));

  /* Bytes, so that a part of a pair shows.  */
  while (v && (r = fread ((char *) (v + 2) + got, 1,
			  (cap - 2) * sizeof (*v) - got, f)) > 0)
    if ((got += r) == (cap - 2) * sizeof (*v))
      {
	double *w = realloc (v, 2 * cap * sizeof (*v));
	if (!w)
	  free (v);
	v = w;
	cap *= 2;
      }
  /* Whole pairs leave room for the tail.  */
  size_t len = 2 + got / sizeof (double);
  int bad = !v || !got || got % pair || ferror (f);
  for (size_t i = 2; !bad && i < len; i += 2)
    bad = !(v[i] >= 0 && v[i] < 10e3 && v[i + 1] >= 0 && v[i + 1] < 60e3);
  if (bad)
    {
      free (v);
      return NULL;
    }
  v[0] = v[len] = 0;
  v[1] = v[len + 1] = quiet_ms;
  *n = len / 2 + 1;
  return v;
}

static void
usage (const char *prog)
{
  fprintf (stderr,
	   "Usage: %s [options] TONES\n"
	   "  SSTV from a transmitter's DAC (bin/pal_*_tx), fed over the PAL"
	   " link.\n"
	   "  TONES: (Hz, ms) pairs of doubles from bin/sstv_encode, -"
	   " for stdin.\n"
	   "  -l ADDR   the transmitter, tcp:HOST:PORT (default"
	   " tcp:127.0.0.1:%s)\n"
	   "  -f MHZ    carrier (default 14.230)\n"
	   "  -m MOD    usb, lsb or fm (default: lsb below 10 MHz, usb to"
	   " 30 MHz,\n"
	   "            fm above)\n"
	   "  -d HZ     FM deviation (default 3000)\n"
	   "  -g GAIN   level, 0 to 1 of the DAC's range (default 1)\n"
	   "  -q MS     quiet before and after the picture (default 500)\n",
	   prog, PAL_LINK_PORT);
}

int
main (int argc, char **argv)
{
  const char *addr = "tcp:127.0.0.1:" PAL_LINK_PORT, *mod = NULL;
  double mhz = 14.230, dev = 3000, gain = 1, quiet = 500;
  int opt;

  while ((opt = getopt (argc, argv, "l:f:m:d:g:q:h")) != -1)
    switch (opt)
      {
      case 'l':
	addr = optarg;
	break;
      case 'f':
	mhz = strtod (optarg, NULL);
	break;
      case 'm':
	mod = optarg;
	break;
      case 'd':
	dev = strtod (optarg, NULL);
	break;
      case 'g':
	gain = strtod (optarg, NULL);
	break;
      case 'q':
	quiet = strtod (optarg, NULL);
	break;
      default:
	usage (argv[0]);
	return opt == 'h' ? 0 : 2;
      }
  enum sstv_kind kind = mhz < 10 ? SSTV_LSB : mhz < 30 ? SSTV_USB : SSTV_FM;
  if (mod && strcmp (mod, "usb") == 0)
    kind = SSTV_USB;
  else if (mod && strcmp (mod, "lsb") == 0)
    kind = SSTV_LSB;
  else if (mod && strcmp (mod, "fm") == 0)
    kind = SSTV_FM;
  else if (mod)
    optind = argc;
  if (optind != argc - 1 || !(mhz > 0) || !(dev > 0 && dev < 20e3)
      || !(gain > 0 && gain <= 1) || !(quiet >= 0 && quiet < 60e3))
    {
      usage (argv[0]);
      return 2;
    }

  FILE *f = strcmp (argv[optind], "-") ? fopen (argv[optind], "rb") : stdin;
  if (!f)
    {
      perror (argv[optind]);
      return 1;
    }
  size_t count;
  double *tone = tones_load (f, quiet, &count), total = 0;
  if (!tone)
    {
      fprintf (stderr, "%s is not a tone list\n", argv[optind]);
      return 1;
    }
  for (size_t i = 0; i < count; i++)
    total += tone[2 * i + 1] * 1e-3;

  struct sigaction sa;
  memset (&sa, 0, sizeof (sa));
  sa.sa_handler = on_sig;
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);
  signal (SIGPIPE, SIG_IGN);

  int fd = pal_link_socket (addr, 0);
  if (fd < 0)
    {
      fprintf (stderr, "No transmitter at %s\n", addr);
      return 1;
    }
  struct pal_hello h;
  if (pal_link_full (fd, &h, sizeof (h), 0) < 0
      || memcmp (h.magic, PAL_LINK_MAGIC, 8) != 0 || !h.hact
      || h.hact >= h.htot || !h.vact || h.vact >= h.vtot
      || !(h.fs_hz > 0) || h.levels < 2 || h.levels > 256)
    {
      fprintf (stderr, "%s is not a PAL transmitter\n", addr);
      return 1;
    }

  static const char *const names[] = { "USB", "LSB", "FM" };
  struct sstv_plan p;
  sstv_plan (mhz * 1e6, h.fs_hz, &p);
  fprintf (stderr,
	   "=== SSTV ===\n" "  Carrier : %.6f MHz %s", mhz, names[kind]);
  if (kind == SSTV_FM)
    fprintf (stderr, ", %.0f Hz deviation", dev);
  fprintf (stderr,
	   "\n"
	   "  DAC     : %.6f MHz, %ux%u of %ux%u\n"
	   "  Image   : %d x fs %s %.6f MHz, %.1f dB, %.0f kHz from 0 and"
	   " fs/2\n"
	   "  Picture : %.1f s with the quiet\n", h.fs_hz / 1e6, h.hact,
	   h.vact, h.htot, h.vtot, p.k, p.inverted ? "-" : "+",
	   p.f_dac / 1e6, p.level_db, p.margin / 1e3, total);
  if (p.margin < MARGIN_MIN)
    {
      fprintf (stderr, "The carrier is too close to a multiple of fs/2\n");
      return 1;
    }
  if (p.margin < MARGIN_FAIR)
    fprintf (stderr, "warning: the next image is only %.0f kHz away\n",
	     2 * p.margin / 1e3);

  static struct sstv_mod m;
  sstv_mod_init (&m, &p, kind, dev, gain, h.levels);
  struct timeval tv = { .tv_sec = SEND_IDLE_S };
  setsockopt (fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof (tv));
  uint8_t *line = malloc (h.htot);
  uint8_t *buf = malloc ((size_t) BATCH_LINES * h.hact);
  if (!line || !buf)
    return 1;

  /* Samples since the start; the next tone and where this one ends.  */
  uint64_t n = 0;
  size_t next = 0;
  double edge = 0, shown = 0;
  int rc = 0;
  size_t fill = 0;
  while (next <= count && !g_stop && !rc)
    for (uint32_t l = 0; l < h.vtot && !rc; l++)
      {
	for (uint32_t i = 0; i < h.htot;)
	  {
	    for (; next <= count && n >= edge; next++)
	      if (next < count)
		{
		  sstv_mod_tone (&m, tone[2 * next]);
		  edge += tone[2 * next + 1] * 1e-3 * h.fs_hz;
		}
	      else
		sstv_mod_tone (&m, 0);
	    uint32_t run = h.htot - i;
	    if (next <= count && edge - n < run)
	      run = (uint32_t) ceil (edge - n);
	    sstv_mod_run (&m, line + i, run);
	    i += run;
	    n += run;
	  }
	if (l >= h.vact)
	  continue;
	memcpy (buf + fill, line, h.hact);
	fill += h.hact;
	if (l + 1 < h.vact && fill < (size_t) BATCH_LINES * h.hact)
	  continue;
	if (pal_link_full (fd, buf, fill, 1) < 0)
	  {
	    fprintf (stderr, "\nThe transmitter stopped taking lines\n");
	    rc = 1;
	  }
	fill = 0;
	if (n / h.fs_hz >= shown + 1)
	  {
	    shown = floor (n / h.fs_hz);
	    fprintf (stderr, "\r[SSTV %.3f MHz %s] %.0f of %.0f s   ", mhz,
		     names[kind], shown, total);
	  }
      }
  fprintf (stderr, "\n%s\n", rc ? "Failed" : g_stop ? "Stopped" : "Sent");
  close (fd);
  return rc;
}
