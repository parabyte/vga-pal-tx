/* pal_radeon_tx.c -- PAL link transmitter on a Radeon X300 VGA DAC.  */

#define _GNU_SOURCE
#include <errno.h>
#include <getopt.h>
#include <inttypes.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "../intel/intel_kms.h"
#include "../../include/pal_link.h"
#include "radeon.h"

#define LINE_HZ   15625
#define PAL_LINES 625
#define BATCH     64		/* lines copied at a time */

static volatile sig_atomic_t g_stop = 0;

/* Ask the main loop to stop.  */
static void
on_sig (int s)
{
  (void) s;
  g_stop = 1;
}

/* Print the usage for PROG.  */
static void
usage (const char *prog)
{
  fprintf (stderr,
	   "Usage: %s [options]\n"
	   "  PAL transmitter on a Radeon X300's VGA DAC, fed over the link"
	   " by\n"
	   "  bigusbdac_pal_tx -l tcp:THIS-HOST:PORT on another machine.  As\n"
	   "  root, with no display server on the card.\n"
	   "  -d N      /dev/dri/cardN (default 0)\n"
	   "  -s KHZ    DAC clock, a whole MHz up to 64000 (default 64000:\n"
	   "            4096 clocks a line)\n"
	   "  -n N      PAL frames in a raster frame, 1..6 (default 4)\n"
	   "  -p PPM    crystal error, + = clock fast, told to the studio\n"
	   "  -l ADDR   listen on tcp:HOST:PORT (default tcp:0.0.0.0:%s)\n"
	   "  -L MS     write-ahead of the beam in ms (default 100)\n"
	   "  -H PX     horizontal blanking, pixels, a multiple of 8\n"
	   "            (default 8, the floor)\n"
	   "  -V LINES  vertical blanking, lines (default 1, the floor)\n",
	   prog, PAL_LINK_PORT);
}

/* Clock ID in seconds.  */
static double
clock_secs (clockid_t id)
{
  struct timespec ts;
  clock_gettime (id, &ts);
  return (double) ts.tv_sec + 1e-9 * (double) ts.tv_nsec;
}

/* The DAC clock's error from FS in ppm, from a second of frames timed
   against CLOCK_MONOTONIC_RAW.  NAN if the beam can't be followed.  */
static double
clock_check (const struct ikms *k, double fs, uint32_t vact, uint32_t htot,
	     uint32_t vtot)
{
  const double line_s = htot / fs, P = vtot * line_s;
  uint64_t s0, s1;
  double t0, t1;
  if (ikms_beam_frame (k, vact, vtot, line_s, &s0, &t0) < 0)
    return NAN;
  double m0 = clock_secs (CLOCK_MONOTONIC);
  double r0 = clock_secs (CLOCK_MONOTONIC_RAW);
  do
    if (ikms_beam_frame (k, vact, vtot, line_s, &s1, &t1) < 0)
      return NAN;
  while (t1 - t0 < 1.0 && !g_stop);
  double m1 = clock_secs (CLOCK_MONOTONIC);
  double r1 = clock_secs (CLOCK_MONOTONIC_RAW);
  if (s1 <= s0 || !(r1 > r0) || !(m1 > m0))
    return NAN;
  double slew = (m1 - m0) / (r1 - r0);
  return (P / ((t1 - t0) / (double) (s1 - s0) / slew) - 1.0) * 1e6;
}

/* Serve one studio at a time until stopped.  */
int
main (int argc, char **argv)
{
  int card = 0, khz = 64000, frames = 4, opt;
  uint32_t hbl = 8, vbl = 1;
  double ppm = 0.0, lead = 0.100;
  const char *addr = "tcp:0.0.0.0:" PAL_LINK_PORT;
  while ((opt = getopt (argc, argv, "d:s:n:p:l:L:H:V:h")) != -1)
    switch (opt)
      {
      case 'd':
	card = atoi (optarg);
	break;
      case 's':
	khz = atoi (optarg);
	break;
      case 'n':
	frames = atoi (optarg);
	break;
      case 'p':
	ppm = strtod (optarg, NULL);
	break;
      case 'l':
	addr = optarg;
	break;
      case 'L':
	lead = strtod (optarg, NULL) * 1e-3;
	break;
      case 'H':
	hbl = (uint32_t) atoi (optarg);
	break;
      case 'V':
	vbl = (uint32_t) atoi (optarg);
	break;
      default:
	usage (argv[0]);
	return opt == 'h' ? 0 : 2;
      }
  /* Whole MHz give whole characters a line; the PLL makes each exactly.  */
  if (!radeon_clock_ok (khz) || frames < 1 || frames > 6 || hbl < 8
      || hbl % 8 || vbl < 1)
    {
      usage (argv[0]);
      return 2;
    }
  const uint32_t htot = (uint32_t) ((int64_t) khz * 1000 / LINE_HZ);
  const uint32_t vtot = (uint32_t) frames * PAL_LINES;
  if (hbl >= htot || htot - hbl > 4096 || vbl >= vtot || vtot > 4096)
    {
      fprintf (stderr, "%u x %u lines with %u px / %u lines of blank: the"
	       " CRTC scans at most 4096 active pixels a line and 4096"
	       " lines (64 MHz with 8 px)\n",
	       htot, vtot, hbl, vbl);
      return 2;
    }
  const uint32_t hact = htot - hbl, vact = vtot - vbl;
  const double fs = khz * 1e3 * (1.0 + ppm * 1e-6);
  const double P = (double) htot * vtot / fs;
  if (lead > 0.6 * P)
    lead = 0.6 * P;

  /* No SA_RESTART: accept and recv return on a signal.  */
  struct sigaction sa;
  memset (&sa, 0, sizeof (sa));
  sa.sa_handler = on_sig;
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);
  signal (SIGPIPE, SIG_IGN);

  /* Only on a card whose registers this knows.  */
  unsigned vendor = ikms_sysfs_hex (card, "vendor");
  unsigned device = ikms_sysfs_hex (card, "device");
  if (vendor != RADEON_VENDOR || !radeon_has_dac (device))
    {
      fprintf (stderr, "card%d (PCI %04x:%04x) is not a Radeon X300 family"
	       " card: not going on air\n", card, vendor, device);
      return 1;
    }
  static struct ikms k;
  memset (&k, 0, sizeof (k));
  k.fd = -1;
  if (ikms_open (&k, card, NULL, 1) < 0)
    return 1;
  static struct radeon rad;
  int rc = radeon_open (&rad, card);
  if (rc < 0)
    {
      fprintf (stderr, "the Radeon's registers: %s (it needs root)\n",
	       strerror (-rc));
      ikms_close (&k);
      return 1;
    }
  rc = ikms_fb_create (&k, hact, vact);
  if (rc < 0)
    {
      fprintf (stderr, "framebuffer %ux%u C8: %s\n", hact, vact,
	       strerror (-rc));
      radeon_close (&rad);
      ikms_close (&k);
      return 1;
    }
  struct drm_mode_modeinfo mode;
  ikms_make_mode (&mode, khz, hact, vact, htot, vtot);

  int lfd = pal_link_socket (addr, 1);
  uint8_t *buf = malloc ((size_t) BATCH * hact);
  if (lfd < 0 || !buf)
    {
      fprintf (stderr, "can't listen on %s: %s\n", addr, strerror (errno));
      radeon_close (&rad);
      ikms_close (&k);
      return 1;
    }
  fprintf (stderr,
	   "=== PAL transmitter, Radeon VGA DAC ===\n"
	   "  DAC     : %.6f MHz (%d kHz, crystal %+.1f ppm)\n"
	   "  Raster  : %ux%u active of %ux%u, one line per PAL line, %d PAL"
	   " frames a frame (%.1f ms), %.2f %% signal\n"
	   "  Link    : listening on %s, %.1f MB/s when on air\n",
	   fs / 1e6, khz, ppm, hact, vact, htot, vtot, frames, P * 1e3,
	   100.0 * hact * vact / ((double) htot * vtot), addr,
	   hact * (double) LINE_HZ / 1e6);

  int err = 0;
  while (!g_stop && !err)
    {
      fprintf (stderr, "\nTransmitter off, waiting for a studio on %s\n",
	       addr);
      int cfd = accept (lfd, NULL, NULL);
      if (cfd < 0)
	{
	  if (errno == EINTR)
	    continue;
	  break;
	}
      int big = 8 << 20;
      setsockopt (cfd, SOL_SOCKET, SO_RCVBUF, &big, sizeof (big));
      struct pal_hello h;
      memset (&h, 0, sizeof (h));
      memcpy (h.magic, PAL_LINK_MAGIC, 8);
      h.fs_hz = fs;
      h.htot = htot;
      h.hact = hact;
      h.vtot = vtot;
      h.vact = vact;
      h.levels = 256;
      if (pal_link_full (cfd, &h, sizeof (h), 1) < 0)
	{
	  close (cfd);
	  continue;
	}

      /* Mode on with a dark frame, then the exact clock.  */
      memset (k.map, 0, k.size);
      ikms_palette (&k, NULL);
      rc = ikms_on (&k, &mode);
      if (rc < 0)
	{
	  fprintf (stderr, "modeset %ux%u (%ux%u total) at %d kHz: %s\n",
		   hact, vact, htot, vtot, khz, strerror (-rc));
	  close (cfd);
	  err = 1;
	  break;
	}
      ikms_palette (&k, NULL);
      radeon_set_clock (&rad, khz);
      k.beam = radeon_beam;
      k.beam_ctx = &rad;
      uint32_t rh, rht, rv, rvt;
      radeon_raster (&rad, &rh, &rht, &rv, &rvt);
      double cp = clock_check (&k, fs, vact, htot, vtot);
      fprintf (stderr, "DAC clock %+.1f ppm from the plan (1 s against the"
	       " CPU clock)\n", cp);
      if (rh != hact || rht != htot || rv != vact || rvt != vtot
	  || !(fabs (cp) < 200.0))
	{
	  if (rh != hact || rht != htot || rv != vact || rvt != vtot)
	    fprintf (stderr, "the CRTC's timing registers say %ux%u of"
		     " %ux%u\n", rh, rv, rht, rvt);
	  fprintf (stderr, "That is not the planned raster: not"
		   " transmitting\n");
	  close (cfd);
	  err = 1;
	  break;
	}
      struct iring ring;
      rc = iring_start (&ring, &k, fs, hact, vact, htot, vtot);
      if (rc < 0)
	{
	  fprintf (stderr, "the raster isn't running: %s\n", strerror (-rc));
	  close (cfd);
	  err = 1;
	  break;
	}
      fprintf (stderr, "On air\n");

      uint64_t lines = 0, skipped = 0;
      double t_on = ikms_now (), t_stat = t_on + 1.0;
      while (!g_stop)
	{
	  if (pal_link_full (cfd, buf, (size_t) BATCH * hact, 0) < 0)
	    break;
	  double D = iring_wait (&ring, lead);
	  double now = ikms_now ();
	  if (D < now)
	    {
	      /* Late: show these lines whole raster frames later.  */
	      uint64_t n = (uint64_t) ceil ((now + lead - D) / ring.P);
	      ring.pos += n * vact;
	      skipped += n;
	      D = iring_wait (&ring, lead);
	    }
	  for (uint32_t i = 0; i < BATCH; i++)
	    memcpy (k.map + (size_t) ((ring.pos + i) % vact) * k.pitch,
		    buf + (size_t) i * hact, hact);
	  iring_done (&ring, BATCH, D);
	  lines += BATCH;
	  now = ikms_now ();
	  if (now >= t_stat)
	    {
	      fprintf (stderr, "\r[PAL %d kHz] %.0f s  lines=%" PRIu64
		       "  lead_min=%+.1f ms  underflows=%u  frames_late=%"
		       PRIu64 "  jumps=%" PRIu64 "   ", khz, now - t_on, lines,
		       ring.min_lead * 1e3, ring.underflows, skipped,
		       ring.jumps);
	      fflush (stderr);
	      ring.min_lead = 1e9;
	      t_stat = now + 1.0;
	    }
	}
      close (cfd);
      /* Dark, the driver's PLL back, mode off.  */
      memset (k.map, 0, k.size);
      radeon_restore (&rad);
      k.beam = NULL;
      ikms_off (&k);
    }
  fprintf (stderr, "\nStopping PAL transmitter\n");
  radeon_close (&rad);
  ikms_close (&k);
  close (lfd);
  free (buf);
  return err;
}
