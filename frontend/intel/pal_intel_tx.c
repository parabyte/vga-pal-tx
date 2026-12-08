/* pal_intel_tx.c -- the PAL link's transmitter on an Intel VGA DAC.  */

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
#include <unistd.h>

#include "intel_kms.h"
#include "intel_dpll.h"
#include "intel_mmio.h"
#include "../../include/pal_link.h"

#define LINE_HZ   15625
#define PAL_LINES 625
#define BATCH     64		/* lines copied at a time */

static volatile sig_atomic_t g_stop = 0;

/* The ikms beam callback: frame and line from the pipe's counters.  */
static void
pipe_beam (const void *io, uint32_t vtot, uint32_t *frame, uint32_t *line)
{
  immio_beam (io, vtot, frame, line);
}

/* Signal handler: stop the transmitter.  */
static void
on_sig (int s)
{
  (void) s;
  g_stop = 1;
}

/* Print the usage text.  */
static void
usage (const char *prog)
{
  fprintf (stderr,
	   "Usage: %s [options]\n"
	   "  PAL transmitter on an Intel VGA DAC, fed over the link by\n"
	   "  bigusbdac_pal_tx -l tcp:THIS-HOST:PORT on a faster machine.\n"
	   "  -d N      /dev/dri/cardN (default 0)\n"
	   "  -s KHZ    DAC clock (default 33000: 2112 clocks a line).  It"
	   " has\n"
	   "            to be a multiple of 15.625 kHz that the PLL makes\n"
	   "            exactly, e.g. 31875, 33000, 42500, 64000 (32000 is"
	   " not)\n"
	   "  -n N      PAL frames in a raster frame, 1..6 (default 4)\n"
	   "  -p PPM    crystal error, + = clock fast, told to the studio\n"
	   "  -l ADDR   listen on tcp:HOST:PORT (default tcp:0.0.0.0:%s)\n"
	   "  -L MS     write-ahead of the beam in ms (default 100)\n"
	   "  -H PX     horizontal blanking, pixels (default 32, the floor)\n"
	   "  -V LINES  vertical blanking, lines (default 3, the floor)\n",
	   prog, PAL_LINK_PORT);
}

/* Serve studios one at a time, putting their lines on the DAC.  */
int
main (int argc, char **argv)
{
  int card = 0, khz = 33000, frames = 4, opt;
  uint32_t hbl = 32, vbl = 3;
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
  if (khz <= 0 || ((int64_t) khz * 1000) % LINE_HZ || frames < 1 || frames > 6)
    {
      usage (argv[0]);
      return 2;
    }
  /* One PAL line, FRAMES PAL frames a frame, at the DAC's clock.  */
  const uint32_t htot = (uint32_t) ((int64_t) khz * 1000 / LINE_HZ);
  const uint32_t hact = htot - hbl;
  const uint32_t vtot = (uint32_t) frames * PAL_LINES, vact = vtot - vbl;
  if (hbl < 32 || hact > 4096 || vbl < 3 || vact > 4096)
    {
      fprintf (stderr, "%ux%u of %ux%u is outside what the pipe scans"
	       " (4096 active each way, 32 px / 3 lines of blanking)\n",
	       hact, vact, htot, vtot);
      return 2;
    }
  /* Only a clock the PLL makes exactly gives an exact PAL line.  */
  struct ilk_dpll pll;
  if (ilk_dpll_find (khz, &pll) < 0
      || fabs (ilk_dpll_hz (&pll) / (khz * 1e3) - 1.0) > 50e-6)
    {
      fprintf (stderr, "The PLL doesn't make %d kHz (it would give %.3f kHz)."
	       "  Exact line-locked clocks near it, kHz:", khz,
	       ilk_dpll_hz (&pll) / 1e3);
      for (int h = (int) htot - 200; h <= (int) htot + 200; h += 8)
	{
	  struct ilk_dpll c;
	  int kk = h * LINE_HZ / 1000;
	  if (h > 0 && (h * LINE_HZ) % 1000 == 0 && ilk_dpll_find (kk, &c) >= 0
	      && fabs (ilk_dpll_hz (&c) / (kk * 1e3) - 1.0) < 20e-6)
	    fprintf (stderr, " %d", kk);
	}
      fprintf (stderr, "\n");
      return 2;
    }
  const double fs = ilk_dpll_hz (&pll) * (1.0 + ppm * 1e-6);
  const double P = (double) htot * vtot / fs;
  if (lead > 0.6 * P)
    lead = 0.6 * P;

  /* No SA_RESTART, so that a signal ends accept and recv.  */
  struct sigaction sa;
  memset (&sa, 0, sizeof (sa));
  sa.sa_handler = on_sig;
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);
  signal (SIGPIPE, SIG_IGN);

  /* Only these GPUs: the DPLL limits and registers are theirs.  */
  unsigned vendor = ikms_sysfs_hex (card, "vendor");
  unsigned device = ikms_sysfs_hex (card, "device");
  if (vendor != 0x8086 || !ikms_pch_dac_gpu (device))
    {
      fprintf (stderr, "card%d (PCI %04x:%04x) is not an Intel Ironlake,"
	       " Sandy Bridge or Ivy Bridge GPU: not going on air\n", card,
	       vendor, device);
      return 1;
    }
  static struct ikms k;
  memset (&k, 0, sizeof (k));
  k.fd = -1;
  if (ikms_open (&k, card, NULL, 1) < 0)
    return 1;
  int rc = ikms_fb_create (&k, hact, vact);
  if (rc < 0)
    {
      fprintf (stderr, "framebuffer %ux%u C8: %s\n", hact, vact,
	       strerror (-rc));
      return 1;
    }
  struct drm_mode_modeinfo mode;
  ikms_make_mode (&mode, khz, hact, vact, htot, vtot);
  static struct immio io;
  const int have_io = immio_open (&io, card, k.crtc_idx) == 0;

  int lfd = pal_link_socket (addr, 1);
  if (lfd < 0)
    {
      fprintf (stderr, "can't listen on %s: %s\n", addr, strerror (errno));
      return 1;
    }
  uint8_t *buf = malloc ((size_t) BATCH * hact);
  if (!buf)
    return 1;
  fprintf (stderr,
	   "=== PAL transmitter, Intel VGA DAC ===\n"
	   "  DAC     : %.6f MHz (%d kHz, crystal %+.1f ppm)\n"
	   "  Raster  : %ux%u active of %ux%u, one line per PAL line, %d PAL"
	   " frames a frame (%.1f ms)\n"
	   "  Link    : listening on %s, %.1f MB/s when on air\n"
	   "  Beam    : %s\n", fs / 1e6, khz, ppm, hact, vact, htot, vtot,
	   frames, P * 1e3, addr, hact * (double) LINE_HZ / 1e6,
	   have_io ? "pipe scanline and frame counters"
	   : "kernel vblank events (the registers need root)");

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

      /* Light the DAC on a dark frame, then race the beam.  */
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
      if (have_io)
	{
	  struct immio_raster rr;
	  immio_raster (&io, &rr);
	  if (rr.hact != hact || rr.htot != htot || rr.vact != vact
	      || rr.vtot != vtot)
	    {
	      fprintf (stderr, "the pipe's timing registers say %ux%u of"
		       " %ux%u\n", rr.hact, rr.vact, rr.htot, rr.vtot);
	      close (cfd);
	      err = 1;
	      break;
	    }
	  k.beam = pipe_beam;
	  k.beam_ctx = &io;
	}
      /* Check the frame period against the system clock.  */
      {
	uint64_t s0 = 0, s1 = 0;
	double t0 = 0.0, t1 = 0.0;
	if (ikms_wait_vblank (&k, &s0, &t0) == 0)
	  {
	    do
	      if (ikms_wait_vblank (&k, &s1, &t1) < 0)
		break;
	    while (t1 - t0 < 1.0 && !g_stop);
	  }
	if (s1 > s0)
	  {
	    double cp = (P / ((t1 - t0) / (double) (s1 - s0)) - 1.0) * 1e6;
	    fprintf (stderr, "DAC clock %+.1f ppm from the plan (system"
		     " clock)\n", cp);
	    if (fabs (cp) > 200.0)
	      {
		fprintf (stderr, "That is not the planned clock: not"
			 " transmitting\n");
		close (cfd);
		err = 1;
		break;
	      }
	  }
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
      ikms_off (&k);
      memset (k.map, 0, k.size);
    }
  fprintf (stderr, "\nStopping PAL transmitter\n");
  ikms_close (&k);
  close (lfd);
  return err;
}
