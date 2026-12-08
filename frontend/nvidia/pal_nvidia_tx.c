/* pal_nvidia_tx.c -- PAL link transmitter on a GeForce 7300 GS VGA DAC.  */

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
#include <strings.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "../intel/intel_kms.h"
#include "pal_conf.h"
#include "pal_link.h"
#include "nvidia.h"

#define LINE_HZ   15625
#define PAL_LINES 625
#define BATCH     64		/* lines copied at a time */
#define BORDER    128		/* border level, mid-scale */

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
	   "  PAL transmitter on a GeForce 7300's VGA DAC (direct hardware,\n"
	   "  nouveau unloaded), fed over the link by\n"
	   "  bigusbdac_pal_tx -l tcp:THIS-HOST:PORT on another machine.\n"
	   "  -d N      G72 card index (default 0)\n"
	   "  -c CHAN   pick the best single-stage DAC clock for CHAN\n"
	   "            (UHF 21..69, E2..E12 or e.g. 54MHz)\n"
	   "  -s KHZ    explicit DAC clock, multiple of 125 kHz\n"
	   "            (default 61875 when neither -c nor -s is given)\n"
	   "  -n N      PAL frames in a raster frame, 1..6 (default 4)\n"
	   "  -p PPM    crystal error, + = clock fast, told to the studio\n"
	   "  -l ADDR   listen on tcp:HOST:PORT (default tcp:0.0.0.0:%s)\n"
	   "  -L MS     write-ahead of the beam in ms (default 100)\n"
	   "  -o NAME   both (default), DVI-I-1 (DAC A) or VGA-1 (DAC B)\n"
	   "  -i N      DAC output current 0..%d (default %d; the card's BIOS\n"
	   "            sets 3, 4.6 dB under %d)\n",
	   prog, PAL_LINK_PORT, NVIDIA_CURRENT_MAX, NVIDIA_CURRENT_MAX,
	   NVIDIA_CURRENT_MAX);
}

/* Parse output selector S into an NVIDIA_OUT_* value, or -1.  */
static int
parse_out (const char *s)
{
  if (!s || strcasecmp (s, "both") == 0)
    return NVIDIA_OUT_BOTH;
  if (strcasecmp (s, "DVI-I-1") == 0 || strcasecmp (s, "dvi") == 0)
    return NVIDIA_OUT_DVI;
  if (strcasecmp (s, "VGA-1") == 0 || strcasecmp (s, "vga") == 0)
    return NVIDIA_OUT_VGA;
  return -1;
}

/* Best single-stage line-locked clock in kHz for vision carrier RF Hz.  */
static int
pick_clock (double rf, double ppm)
{
  int best_k = 0, best_ok = 0, best_pfd = 0;
  double best_db = -1e9;
  for (int k = 30000; k <= 63875; k += 125)
    {
      int pfd = nvidia_clock_pfd (k);
      if (pfd <= 0)
	continue;
      double fs = k * 1e3 * (1.0 + ppm * 1e-6), half = 0.5 * fs;
      double lo = rf - 2.25e6, hi = rf + 6.92e6;
      double zl = floor (lo / half), zh = floor (hi / half);
      if (zl != zh || zl < 0.0)
	continue;
      int inv = ((int) zl) & 1;
      double e0 = zl * half, e1 = (zl + 1.0) * half;
      double mdc = inv ? e1 - hi : lo - e0;
      double mhalf = inv ? lo - e0 : e1 - hi;
      int ok = mdc >= 2.5e6 && mhalf >= 0.4e6;
      double x = M_PI * rf / fs;
      double db = x > 1e-9 ? 20.0 * log10 (fabs (sin (x) / x)) : 0.0;
      int better = !best_k || (ok && !best_ok)
	|| (ok == best_ok
	    && (db > best_db + 0.5
		|| (fabs (db - best_db) <= 0.5
		    && (pfd > best_pfd
			|| (pfd == best_pfd && db > best_db)))));
      if (better)
	{
	  best_k = k;
	  best_ok = ok;
	  best_pfd = pfd;
	  if (db > best_db)
	    best_db = db;
	}
    }
  return best_k;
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
  int card = 0, khz = 0, frames = 4, opt, current = NVIDIA_CURRENT_MAX;
  double ppm = 0.0, lead = 0.100;
  const char *addr = "tcp:0.0.0.0:" PAL_LINK_PORT, *output = NULL;
  const char *chan = NULL;
  while ((opt = getopt (argc, argv, "d:c:s:n:p:l:L:o:i:h")) != -1)
    switch (opt)
      {
      case 'i':
	current = atoi (optarg);
	break;
      case 'd':
	card = atoi (optarg);
	break;
      case 'c':
	chan = optarg;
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
      case 'o':
	output = optarg;
	break;
      default:
	usage (argv[0]);
	return opt == 'h' ? 0 : 2;
      }
  if (!khz && chan)
    {
      double rf = pal_channel_hz (chan);
      if (!rf)
	{
	  fprintf (stderr, "unknown channel '%s'\n", chan);
	  return 2;
	}
      khz = pick_clock (rf, ppm);
    }
  if (!khz)
    khz = 61875;

  int out = parse_out (output);
  const uint32_t htot = (uint32_t) ((int64_t) khz * 1000 / LINE_HZ);
  const uint32_t vtot = (uint32_t) frames * PAL_LINES;
  if (out < 0 || khz % 125 || htot > NVIDIA_HTOT_MAX
      || !nvidia_clock_ok (khz) || frames < 1 || vtot > NVIDIA_VTOT_MAX
      || current < 0 || current > NVIDIA_CURRENT_MAX)
    {
      usage (argv[0]);
      return 2;
    }
  const uint32_t hact = htot - NVIDIA_HBORDER, vact = vtot - NVIDIA_VBORDER;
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

  static struct nvidia nv;
  int rc = nvidia_open (&nv, card, hact, vact);
  if (rc < 0)
    {
      if (rc == -ENOENT)
	fprintf (stderr, "no GeForce 7300 card %d on PCI\n", card);
      else if (rc == -EBUSY)
	fprintf (stderr, "PCI %s has a kernel driver bound; unload nouveau"
		 " first (modprobe -r nouveau)\n", nv.slot);
      else if (rc == -EINVAL)
	fprintf (stderr, "GeForce %s: the kernel won't map the card's"
		 " memory: a driver holds it (see /proc/iomem)\n", nv.slot);
      else
	fprintf (stderr, "GeForce %s: %s (needs root)\n", nv.slot,
		 strerror (-rc));
      return 1;
    }
  fprintf (stderr, "PCI %s: GeForce 7300 (%04x:%04x), direct BAR0/BAR1,"
	   " output %s, DAC current %d of %d\n", nv.slot, NVIDIA_VENDOR,
	   nv.device, out == NVIDIA_OUT_DVI ? "DVI-I-1 (DAC A)"
	   : out == NVIDIA_OUT_VGA ? "VGA-1 (DAC B)" : "DVI-I-1 + VGA-1",
	   current, NVIDIA_CURRENT_MAX);
  if (nv.fb_dev[0])
    fprintf (stderr, "%s taken off the card: the console is dark until"
	     " the next boot\n", nv.fb_dev);

  static struct ikms k;
  memset (&k, 0, sizeof (k));
  k.fd = -1;
  k.beam = nvidia_beam;
  k.beam_ctx = &nv;

  int lfd = pal_link_socket (addr, 1);
  uint8_t *buf = malloc ((size_t) BATCH * hact);
  if (lfd < 0 || !buf)
    {
      fprintf (stderr, "can't listen on %s: %s\n", addr, strerror (errno));
      nvidia_close (&nv);
      return 1;
    }
  int pfd = nvidia_clock_pfd (khz);
  fprintf (stderr,
	   "=== PAL transmitter, GeForce VGA DAC ===\n"
	   "  DAC     : %.6f MHz (%d kHz, %s, crystal %+.1f ppm)\n"
	   "  Raster  : %ux%u active of %ux%u, one line per PAL line, %d PAL"
	   " frames a frame (%.1f ms), %.2f %% signal, the rest border at the"
	   " DAC's middle\n"
	   "  Link    : listening on %s, %.1f MB/s when on air\n",
	   fs / 1e6, khz,
	   pfd > 0 ? "single-stage PLL" : "two-stage PLL", ppm,
	   hact, vact, htot, vtot, frames, P * 1e3,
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
      h.blank_level = BORDER;
      if (pal_link_full (cfd, &h, sizeof (h), 1) < 0)
	{
	  close (cfd);
	  continue;
	}

      memset (nv.map, BORDER, nv.size);
      if (nvidia_on (&nv, khz, hact, htot, vact, vtot, BORDER, out,
		     current) < 0)
	{
	  fprintf (stderr, "can't light %ux%u (%ux%u total) at %d kHz\n",
		   hact, vact, htot, vtot, khz);
	  close (cfd);
	  err = 1;
	  break;
	}
      uint32_t rh, rht, rv, rvt;
      nvidia_raster (&nv, &rh, &rht, &rv, &rvt);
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
	  nvidia_off (&nv);
	  close (cfd);
	  err = 1;
	  break;
	}
      struct iring ring;
      rc = iring_start (&ring, &k, fs, hact, vact, htot, vtot);
      if (rc < 0)
	{
	  fprintf (stderr, "the raster isn't running: %s\n", strerror (-rc));
	  nvidia_off (&nv);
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
	    memcpy (nv.map + (size_t) ((ring.pos + i) % vact) * nv.pitch,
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
      nvidia_off (&nv);
    }
  fprintf (stderr, "\nStopping PAL transmitter\n");
  nvidia_close (&nv);
  close (lfd);
  free (buf);
  return err;
}
