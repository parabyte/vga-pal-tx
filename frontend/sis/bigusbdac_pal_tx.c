/* bigusbdac_pal_tx.c -- PAL system I TV transmitter: picture, FM sound
   and NICAM, sent as an image of the SiS 315 adapter's DAC clock.  */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <inttypes.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "../../include/bigusbdac.h"
#include "../../include/pal_conf.h"
#include "../common/pal_nicam.h"
#include "../../include/pal_link.h"
#include "../common/pal_teletext.h"

#define LINE_HZ     15625.0
#define BB_HZ       13.5e6	/* nominal baseband rate */
#define BB_LINE     864		/* baseband samples a line */
#define PAL_LINES   625
#define VGA_LINES   1875	/* three PAL frames */
#define RING_VBL    3U		/* blank lines a VGA frame */
#define RING_HBL    32U		/* blank pixels a VGA line */
#define VBL_LINE    316		/* PAL line the vertical blank starts on */
#define T_START_US  (-0.30)	/* VGA line start, us from 0H */

#define SRC_W       720		/* BT.601 row */
#define SRC_H       576
#define SRC_X0      132		/* pixel 0, baseband samples after 0H */

#define IP_TAPS     14		/* resampler, 13.5 MHz to DAC rate */
#define VSB_TAPS    41
#define NIC_SPAN    4		/* NICAM pulse, +-4 symbols */
#define NIC_PH      256		/* pulse table steps a symbol */
#define LUT_BITS    14
#define LUT_N       (1 << LUT_BITS)

#define BB_CENTRE   (150.0 * LINE_HZ)	/* baseband centre above vision */
#define CENTRE_PER  144		/* samples the shift to it repeats in */

#define CHUNK_LINES 50
#define PRE         160		/* baseband samples kept before a chunk */
#define POST        48		/* and after it */
#define NSLOTS      6		/* chunks in the pool */
#define META_RING   512		/* lines of state kept */
#define SYM_RING    65536	/* NICAM symbols kept */
#define DEV_RING    16384	/* FM deviation samples kept, 128 kHz */
#define AUD_RING    (1 << 17)	/* stereo audio samples kept */
#define VID_SLOTS   8

static volatile sig_atomic_t g_stop = 0;
static int g_link_mode = 0;	/* studio end of a link */

/* Signal handler: stop everything.  */
static void
on_sig (int s)
{
  (void) s;
  g_stop = 1;
}

/* Modified Bessel function I0 of X.  */
static double
bessel_i0 (double x)
{
  double sum = 1.0, term = 1.0, half = 0.5 * x;
  for (int k = 1; k <= 25; k++)
    {
      term *= (half * half) / ((double) k * (double) k);
      sum += term;
    }
  return sum;
}

/* Kaiser window of shape BETA at X in -1..1.  */
static double
kaiser (double x, double beta)
{
  if (x <= -1.0 || x >= 1.0)
    return 0.0;
  return bessel_i0 (beta * sqrt (1.0 - x * x)) / bessel_i0 (beta);
}

/* Normalised sinc of X.  */
static double
sinc (double x)
{
  return fabs (x) < 1e-12 ? 1.0 : sin (M_PI * x) / (M_PI * x);
}

/* N lowpass taps into H, cutoff FC of the sample rate, unity at DC.  */
static void
design_lowpass (float *h, int n, double fc, double beta)
{
  double sum = 0.0, c = 0.5 * (n - 1);
  double *t = malloc (sizeof (double) * (size_t) n);
  for (int k = 0; k < n; k++)
    {
      t[k] = 2.0 * fc * sinc (2.0 * fc * (k - c))
	* kaiser ((k - c) / (c + 1.0), beta);
      sum += t[k];
    }
  for (int k = 0; k < n; k++)
    h[k] = (float) (t[k] / sum);
  free (t);
}

static float lut_cos[LUT_N], lut_sin[LUT_N];

/* Fill the cosine and sine tables.  */
static void
lut_init (void)
{
  for (int i = 0; i < LUT_N; i++)
    {
      lut_cos[i] = (float) cos (2.0 * M_PI * i / LUT_N);
      lut_sin[i] = (float) sin (2.0 * M_PI * i / LUT_N);
    }
}

/* Phase step of CYCLES_PER_SAMPLE, 2^64 a turn.  */
static inline uint64_t
step64 (double cycles_per_sample)
{
  double f = cycles_per_sample - floor (cycles_per_sample);
  return (uint64_t) llround (f * 18446744073709551616.0);
}

/* The DAC set-up for a channel.  */
struct plan
{
  double rf;			/* vision carrier */
  uint32_t htot, hact, vtot, vact;
  uint32_t blank_level;		/* DAC level in the blanks */
  double fs_nom;		/* htot line frequencies */
  struct bigusbdac_pll pll;
  double fs;			/* the DAC clock as it really is */
  int k, inverted;		/* rf near k fs, below it if inverted */
  double if_vision;		/* where vision sits in the DAC output */
  double level_db;		/* sinc loss of the image */
  double margin_dc, margin_half;	/* Hz clear of k fs and of fs/2 */
};

/* Plan P for vision at RF: the line length that puts the channel in one
   Nyquist zone, clear of its edges, with the strongest image.  */
static int
plan_channel (double rf, double ppm, int htot_force, struct plan *p)
{
  memset (p, 0, sizeof (*p));
  p->rf = rf;
  double best = -1.0;
  for (uint32_t htot = 2200; htot >= 1800; htot -= 8)
    {
      if (htot_force && htot != (uint32_t) htot_force)
	continue;
      double fs_nom = htot * LINE_HZ;
      struct bigusbdac_pll pll;
      if (bigusbdac_calc_pll (fs_nom, 0, &pll) < 0)
	continue;
      if (fabs (pll.pixel_hz / fs_nom - 1.0) > 300e-6)
	continue;
      double fs = pll.pixel_hz * (1.0 + ppm * 1e-6);
      double lo = rf - 2.25e6, hi = rf + 6.92e6, half = 0.5 * fs;
      long zl = (long) floor (lo / half), zh = (long) floor (hi / half);
      if (zl != zh)
	continue;
      double e0 = zl * half, e1 = (zl + 1) * half;
      int inv = (int) (zl & 1);
      double mdc = inv ? e1 - hi : lo - e0;
      double mhalf = inv ? lo - e0 : e1 - hi;
      if (mdc < 2.5e6 || mhalf < 0.4e6)
	continue;
      double x = M_PI * rf / fs, amp = fabs (sin (x) / x);
      if (amp > best)
	{
	  best = amp;
	  p->htot = htot;
	  p->hact = htot - RING_HBL;
	  p->vtot = VGA_LINES;
	  p->vact = VGA_LINES - RING_VBL;
	  p->fs_nom = fs_nom;
	  p->pll = pll;
	  p->fs = fs;
	  p->inverted = inv;
	  p->k = (int) (inv ? (zl + 1) / 2 : zl / 2);
	  p->if_vision = inv ? p->k * fs - rf : rf - p->k * fs;
	  p->level_db = 20.0 * log10 (amp);
	  p->margin_dc = mdc;
	  p->margin_half = mhalf;
	}
    }
  return best > 0.0 ? 0 : -1;
}

/* Open link *FD to the transmitter at ADDR and plan P for RF on its raster
   and clock; *DAC8 if its DAC has 256 levels.  */
static int
plan_link_open (const char *addr, double rf, struct plan *p, int *fd,
		int *dac8)
{
  struct pal_hello h;
  *fd = pal_link_socket (addr, 0);
  if (*fd < 0)
    {
      fprintf (stderr, "No transmitter at %s\n", addr);
      return -1;
    }
  if (pal_link_full (*fd, &h, sizeof (h), 0) < 0
      || memcmp (h.magic, PAL_LINK_MAGIC, 8) != 0 || h.hact >= h.htot
      || h.vact >= h.vtot || !(h.fs_hz > 0.0) || h.blank_level >= h.levels)
    {
      fprintf (stderr, "%s is not a PAL transmitter\n", addr);
      return -1;
    }
  memset (p, 0, sizeof (*p));
  p->rf = rf;
  p->htot = h.htot;
  p->hact = h.hact;
  p->vtot = h.vtot;
  p->vact = h.vact;
  p->blank_level = h.blank_level;
  p->fs_nom = h.htot * LINE_HZ;
  p->fs = h.fs_hz;
  p->pll.pixel_hz = h.fs_hz;
  double lo = rf - 2.25e6, hi = rf + 6.92e6, half = 0.5 * p->fs;
  long zl = (long) floor (lo / half), zh = (long) floor (hi / half);
  if (zl != zh)
    {
      fprintf (stderr, "The transmitter's %.3f MHz clock splits the channel"
	       " over two Nyquist zones\n", p->fs / 1e6);
      return -1;
    }
  double e0 = zl * half, e1 = (zl + 1) * half;
  int inv = (int) (zl & 1);
  double x = M_PI * rf / p->fs;
  p->inverted = inv;
  p->k = (int) (inv ? (zl + 1) / 2 : zl / 2);
  p->if_vision = inv ? p->k * p->fs - rf : rf - p->k * p->fs;
  p->level_db = 20.0 * log10 (fabs (sin (x) / x));
  p->margin_dc = inv ? e1 - hi : lo - e0;
  p->margin_half = inv ? lo - e0 : e1 - hi;
  if (p->margin_dc < 2.5e6 || p->margin_half < 0.4e6)
    fprintf (stderr, "warning: the channel is only %.2f MHz from k fs and"
	     " %.2f from fs/2 at this clock\n", p->margin_dc / 1e6,
	     p->margin_half / 1e6);
  *dac8 = h.levels == 256;
  /* Sends time out after a second (link_send).  */
  struct timeval tv = { .tv_sec = 1 };
  setsockopt (*fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof (tv));
  return 0;
}

#define LINK_IDLE_S 10

/* Send N bytes at P down link FD.  -1 if not all went, with *GONE set
   if the link failed or took nothing for LINK_IDLE_S seconds.  */
static int
link_send (int fd, const uint8_t *p, size_t n, int *gone)
{
  int idle = 0;
  *gone = 0;
  while (n && !g_stop)
    {
      ssize_t r = send (fd, p, n, MSG_NOSIGNAL);
      if (r > 0)
	{
	  p += r;
	  n -= (size_t) r;
	  idle = 0;
	}
      else if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK
			 || errno == EINTR))
	{
	  if (errno != EINTR && ++idle >= LINK_IDLE_S)
	    *gone = 1;
	}
      else
	*gone = 1;
      if (*gone)
	return -1;
    }
  return n ? -1 : 0;
}

/* Pulses: none, line sync, equalising, broad.  */
enum pulse
{ P_NONE, P_SYNC, P_EQ, P_BROAD };
/* Picture on a line: none, whole, second half, first half.  */
enum act
{ A_NONE, A_FULL, A_SECOND, A_FIRST };

/* What a PAL line holds.  */
struct pal_line
{
  uint8_t first, second;	/* pulse at 0H and at 32 us */
  uint8_t act;			/* picture, enum act */
  uint8_t burst;
};

/* Pulses, picture and burst of PAL line L, 1..625, as in BT.470.  */
static struct pal_line
pal_line_info (int l)
{
  struct pal_line pl = { P_SYNC, P_NONE, A_NONE, 0 };
  if (l <= 2 || l == 314 || l == 315)
    pl.first = pl.second = P_BROAD;
  else if (l == 3)
    {
      pl.first = P_BROAD;
      pl.second = P_EQ;
    }
  else if (l == 313)
    {
      pl.first = P_EQ;
      pl.second = P_BROAD;
    }
  else if (l == 4 || l == 5 || l == 311 || l == 312 || l == 316
	   || l == 317 || l == 624 || l == 625)
    pl.first = pl.second = P_EQ;
  else if (l == 318)
    pl.first = P_EQ;
  else if (l == 623)
    pl.second = P_EQ;

  if (l == 23)
    pl.act = A_SECOND;
  else if ((l >= 24 && l <= 310) || (l >= 336 && l <= 622))
    pl.act = A_FULL;
  else if (l == 623)
    pl.act = A_FIRST;
  pl.burst = (l >= 7 && l <= 310) || (l >= 320 && l <= 622);
  return pl;
}

/* Source row on PAL line L, or -1; field one has the even rows.  */
static int
pal_row (int l)
{
  if (l >= 23 && l <= 310)
    return 2 * (l - 23);
  if (l >= 336 && l <= 623)
    return 2 * (l - 336) + 1;
  return -1;
}

/* Value at T of a 0..1 raised cosine step, 50 % at AT, 10-90 % in RISE.  */
static double
edge (double t, double at, double rise)
{
  double w = rise / 0.59;
  if (t <= at - 0.5 * w)
    return 0.0;
  if (t >= at + 0.5 * w)
    return 1.0;
  return 0.5 - 0.5 * cos (M_PI * (t - at + 0.5 * w) / w);
}

/* Envelopes along a line, a value a baseband sample.  */
struct shapes
{
  float sync[4][2][BB_LINE];	/* 1 while in sync, by kind and half */
  float next_edge[BB_LINE];	/* start of the next line's sync */
  float win[4][BB_LINE];	/* picture, by enum act */
  float burst[BB_LINE];
};

/* Work out the envelopes in S.  */
static void
shapes_init (struct shapes *s)
{
  /* Pulse widths in us, by enum pulse.  */
  static const double width[4] = { 0.0, 4.7, 2.35, 27.3 };
  for (int i = 0; i < BB_LINE; i++)
    {
      /* Microseconds from 0H.  */
      double t = i / 13.5;
      for (int k = 1; k < 4; k++)
	for (int h = 0; h < 2; h++)
	  {
	    double t0 = 32.0 * h;
	    s->sync[k][h][i] = (float) (edge (t, t0, 0.2)
					- edge (t, t0 + width[k], 0.2));
	  }
      s->next_edge[i] = (float) edge (t, 64.0, 0.2);
      double on = edge (t, 10.4, 0.3), off = edge (t, 62.35, 0.3);
      s->win[A_NONE][i] = 0.0f;
      s->win[A_FULL][i] = (float) (on - off);
      /* Half lines are blanked about 32 us as whole lines are about 0H.  */
      s->win[A_SECOND][i] = (float) (edge (t, 32.0 + 10.4, 0.3) - off);
      s->win[A_FIRST][i] = (float) (on - edge (t, 32.0 - 1.65, 0.3));
      s->burst[i] = (float) (edge (t, 5.6, 0.3) - edge (t, 7.85, 0.3));
    }
}

/* A picture as filtered Y, U and V in volts, white 0.7.  */
struct frame
{
  float y[SRC_H][SRC_W], u[SRC_H][SRC_W], v[SRC_H][SRC_W];
};

#define YF_TAPS 41		/* Y filter */
#define CF_TAPS 61		/* U and V filter */
static float yf[YF_TAPS], cf[CF_TAPS];

/* Filter row SRC, padded by N / 2 samples each side, into DST with the
   N symmetric taps H.  */
static void
filter_row (float *restrict dst, const float *restrict src,
	    const float *restrict h, int n)
{
  const float *mid = src + n / 2;
  for (int x = 0; x < SRC_W; x++)
    dst[x] = h[n / 2] * mid[x];
  for (int k = 0; k < n / 2; k++)
    {
      float c = h[k];
      const float *a = src + k, *b = src + n - 1 - k;
      for (int x = 0; x < SRC_W; x++)
	dst[x] += c * (a[x] + b[x]);
    }
}

/* Fill F from the R'G'B' 0..255 rows RGB.  */
static void
frame_from_rgb (struct frame *f, const uint8_t *rgb)
{
  enum
  { PAD = CF_TAPS / 2 };
  float ry[SRC_W + 2 * PAD], ru[SRC_W + 2 * PAD], rv[SRC_W + 2 * PAD];
  for (int r = 0; r < SRC_H; r++)
    {
      const uint8_t *p = rgb + (size_t) r * SRC_W * 3;
      for (int x = 0; x < SRC_W; x++)
	{
	  float R = p[3 * x] * (0.7f / 255.0f);
	  float G = p[3 * x + 1] * (0.7f / 255.0f);
	  float B = p[3 * x + 2] * (0.7f / 255.0f);
	  float Y = 0.299f * R + 0.587f * G + 0.114f * B;
	  ry[PAD + x] = Y;
	  ru[PAD + x] = 0.493f * (B - Y);
	  rv[PAD + x] = 0.877f * (R - Y);
	}
      for (int i = 0; i < PAD; i++)
	{
	  ry[i] = ry[PAD];
	  ru[i] = ru[PAD];
	  rv[i] = rv[PAD];
	  ry[PAD + SRC_W + i] = ry[PAD + SRC_W - 1];
	  ru[PAD + SRC_W + i] = ru[PAD + SRC_W - 1];
	  rv[PAD + SRC_W + i] = rv[PAD + SRC_W - 1];
	}
      filter_row (f->y[r], ry + PAD - YF_TAPS / 2, yf, YF_TAPS);
      filter_row (f->u[r], ru, cf, CF_TAPS);
      filter_row (f->v[r], rv, cf, CF_TAPS);
    }
}

/* EBU 100/0/75/0 bars into RGB, across the 702 active samples.  */
static void
bars_rgb (uint8_t *rgb)
{
  static const uint8_t bar[8][3] = {
    {255, 255, 255}, {191, 191, 0}, {0, 191, 191}, {0, 191, 0},
    {191, 0, 191}, {191, 0, 0}, {0, 0, 191}, {0, 0, 0}
  };
  for (int r = 0; r < SRC_H; r++)
    for (int x = 0; x < SRC_W; x++)
      {
	int b = (int) floor ((x - 9) / (702.0 / 8.0));
	if (b < 0)
	  b = 0;
	if (b > 7)
	  b = 7;
	memcpy (rgb + ((size_t) r * SRC_W + x) * 3, bar[b], 3);
      }
}

/* Frames and sound from ffmpeg, or the bars.  */
struct source
{
  int bars, screen;
  char **list;			/* what ffmpeg plays, in turn */
  int nlist, at;		/* how many, and the next one */
  int loop;			/* after the last, the first again */
  int duds;			/* how many in a row gave no picture */
  pid_t pid;
  int vfd, afd;			/* ffmpeg's picture and sound pipes */
  pthread_t vth, ath;
  pthread_mutex_t mu;
  pthread_cond_t cv;
  struct frame *slot[VID_SLOTS];
  uint64_t vhead, vtail;	/* frames written, frames taken */
  int vend;			/* nothing more will be written */
  int aeof;			/* ffmpeg's sound has all been read */
  int cut;			/* vcut, acut mark a file not yet out */
  uint64_t vcut, acut;		/* its first frame and sample */
  int16_t *aring;		/* stereo */
  uint64_t ahead, atail;	/* samples written, samples taken */
  uint64_t repeats, pads;	/* frames repeated, samples padded */
  double tone_ph[2];		/* the bars' tones */
};

/* Read N bytes from FD into BUF: 1, or 0 at end of file, -1 on error.  */
static int
read_full (int fd, void *buf, size_t n)
{
  uint8_t *b = buf;
  while (n)
    {
      ssize_t r = read (fd, b, n);
      if (r == 0)
	return 0;
      if (r < 0)
	{
	  if (errno == EINTR && !g_stop)
	    continue;
	  return -1;
	}
      b += r;
      n -= (size_t) r;
    }
  return 1;
}

/* The default Pulse sink's monitor into OUT (N bytes).  -1 if none.  */
static int
default_monitor (char *out, size_t n)
{
  FILE *p = popen ("pactl get-default-sink 2>/dev/null", "r");
  if (!p)
    return -1;
  char sink[256] = "";
  if (!fgets (sink, sizeof (sink), p))
    sink[0] = '\0';
  pclose (p);
  sink[strcspn (sink, "\n")] = '\0';
  if (!sink[0])
    return -1;
  snprintf (out, n, "%s.monitor", sink);
  return 0;
}

/* Start ffmpeg on NAME, or on the display: 720x576 RGB at 25 Hz on fd 3,
   32 kHz stereo on fd 4.  */
static int
source_start (struct source *s, const char *name)
{
  char vf[] = "scale=768:576:force_original_aspect_ratio=decrease,"
    "pad=768:576:-1:-1:black,scale=702:576,pad=720:576:9:0:black,"
    "setsar=1,format=rgb24";
  char display[64], monitor[300];
  const char *argv[48];
  int a = 0;
  argv[a++] = "ffmpeg";
  argv[a++] = "-hide_banner";
  argv[a++] = "-loglevel";
  argv[a++] = "error";
  argv[a++] = "-nostdin";
  if (s->screen)
    {
      const char *d = getenv ("DISPLAY");
      if (!d || !*d)
	{
	  fprintf (stderr, "SOURCE=screen needs DISPLAY\n");
	  return -1;
	}
      snprintf (display, sizeof (display), "%s", d);
      if (default_monitor (monitor, sizeof (monitor)) < 0)
	{
	  fprintf (stderr, "SOURCE=screen: pactl can't tell the default"
		   " sink\n");
	  return -1;
	}
      argv[a++] = "-f";
      argv[a++] = "x11grab";
      argv[a++] = "-framerate";
      argv[a++] = "25";
      argv[a++] = "-i";
      argv[a++] = display;
      argv[a++] = "-f";
      argv[a++] = "pulse";
      argv[a++] = "-i";
      argv[a++] = monitor;
    }
  else
    {
      argv[a++] = "-i";
      argv[a++] = name;
    }
  argv[a++] = "-map";
  argv[a++] = "0:v:0";
  argv[a++] = "-vf";
  argv[a++] = vf;
  argv[a++] = "-r";
  argv[a++] = "25";
  argv[a++] = "-f";
  argv[a++] = "rawvideo";
  argv[a++] = "pipe:3";
  argv[a++] = "-map";
  argv[a++] = s->screen ? "1:a:0" : "0:a:0?";
  argv[a++] = "-ac";
  argv[a++] = "2";
  argv[a++] = "-ar";
  argv[a++] = "32000";
  argv[a++] = "-f";
  argv[a++] = "s16le";
  argv[a++] = "pipe:4";
  argv[a] = NULL;

  int vp[2], ap[2];
  if (pipe (vp) < 0 || pipe (ap) < 0)
    return -1;
  pid_t pid = fork ();
  if (pid < 0)
    return -1;
  if (pid == 0)
    {
      /* Leave the real-time class behind.  */
      struct sched_param sp = { 0 };
      sched_setscheduler (0, SCHED_OTHER, &sp);
      int v = dup (vp[1]), au = dup (ap[1]);
      if (dup2 (v, 3) < 0 || dup2 (au, 4) < 0)
	_exit (127);
      for (int fd = 5; fd < 256; fd++)
	close (fd);
      execvp ("ffmpeg", (char *const *) argv);
      _exit (127);
    }
  close (vp[1]);
  close (ap[1]);
  s->pid = pid;
  s->vfd = vp[0];
  s->afd = ap[0];
  /* On its own line when the status line is running.  */
  fprintf (stderr, "%sSource  : ffmpeg (pid %d) playing %s\n",
	   s->vhead ? "\n" : "", (int) pid, name);
  return 0;
}

/* Once ffmpeg's picture (PLAYED if there was any) and sound have ended,
   mark the cut and start the next file.  0 if nothing more.  */
static int
source_next (struct source *s, int played)
{
  int more = 0;
  pthread_mutex_lock (&s->mu);
  while (!s->aeof && !g_stop)
    pthread_cond_wait (&s->cv, &s->mu);
  if (!g_stop)
    {
      /* Both pipes are closed: reap ffmpeg.  */
      kill (s->pid, SIGKILL);
      waitpid (s->pid, NULL, 0);
      s->pid = 0;
      close (s->vfd);
      close (s->afd);
      s->vfd = s->afd = -1;
      if (played)
	{
	  /* One cut at a time: wait for this file's start to go out.  */
	  while (s->cut && !g_stop)
	    pthread_cond_wait (&s->cv, &s->mu);
	  s->cut = 1;
	  s->vcut = s->vhead;
	  s->acut = s->ahead;
	  s->duds = 0;
	}
      else
	{
	  /* Drop what is left of sound with no picture.  */
	  s->ahead = s->atail > s->acut ? s->atail : s->acut;
	  s->duds++;
	}
      if (s->at == s->nlist && s->loop)
	s->at = 0;
      /* Stop when no file of the list plays.  */
      if (!g_stop && s->at < s->nlist && s->duds < s->nlist
	  && source_start (s, s->list[s->at]) == 0)
	{
	  s->at++;
	  s->aeof = 0;
	  more = 1;
	}
      pthread_cond_broadcast (&s->cv);
    }
  pthread_mutex_unlock (&s->mu);
  return more;
}

/* Reader thread: ffmpeg's frames into the slots, file after file.  */
static void *
video_reader (void *arg)
{
  struct source *s = arg;
  size_t n = (size_t) SRC_W * SRC_H * 3;
  uint8_t *rgb = malloc (n);
  uint64_t first;
  do
    {
      first = s->vhead;
      while (rgb && !g_stop && read_full (s->vfd, rgb, n) == 1)
	{
	  pthread_mutex_lock (&s->mu);
	  while (s->vhead - s->vtail >= VID_SLOTS - 3 && !g_stop)
	    pthread_cond_wait (&s->cv, &s->mu);
	  struct frame *f = s->slot[s->vhead % VID_SLOTS];
	  pthread_mutex_unlock (&s->mu);
	  frame_from_rgb (f, rgb);
	  pthread_mutex_lock (&s->mu);
	  s->vhead++;
	  pthread_cond_broadcast (&s->cv);
	  pthread_mutex_unlock (&s->mu);
	}
    }
  while (rgb && source_next (s, s->vhead > first));
  pthread_mutex_lock (&s->mu);
  s->vend = 1;
  pthread_cond_broadcast (&s->cv);
  pthread_mutex_unlock (&s->mu);
  free (rgb);
  return NULL;
}

/* Reader thread: ffmpeg's sound into the ring, file after file.  */
static void *
audio_reader (void *arg)
{
  struct source *s = arg;
  int16_t buf[2048];
  pthread_mutex_lock (&s->mu);
  while (!g_stop && !s->vend)
    {
      int fd = s->afd;
      pthread_mutex_unlock (&s->mu);
      while (!g_stop)
	{
	  ssize_t r = read (fd, buf, sizeof (buf));
	  if (r < 0 && errno == EINTR)
	    continue;
	  if (r <= 0)
	    break;
	  /* Whole stereo samples; a partial one is lost.  */
	  size_t n = (size_t) r / 4;
	  pthread_mutex_lock (&s->mu);
	  while (s->ahead - s->atail + n > AUD_RING && !g_stop)
	    {
	      /* Full at a cut: the sound stops waiting for its picture.  */
	      if (s->cut && s->atail == s->acut)
		s->cut = 0;
	      pthread_cond_wait (&s->cv, &s->mu);
	    }
	  for (size_t i = 0; i < n; i++)
	    {
	      size_t at = (size_t) ((s->ahead + i) % AUD_RING);
	      s->aring[2 * at] = buf[2 * i];
	      s->aring[2 * at + 1] = buf[2 * i + 1];
	    }
	  s->ahead += n;
	  pthread_cond_broadcast (&s->cv);
	  pthread_mutex_unlock (&s->mu);
	}
      /* This file's sound is over: wait for source_next.  */
      pthread_mutex_lock (&s->mu);
      s->aeof = 1;
      pthread_cond_broadcast (&s->cv);
      while (s->aeof && !s->vend && !g_stop)
	pthread_cond_wait (&s->cv, &s->mu);
    }
  pthread_mutex_unlock (&s->mu);
  return NULL;
}

/* Add NAME to the list.  */
static int
source_add (struct source *s, const char *name)
{
  char **l = realloc (s->list, (size_t) (s->nlist + 1) * sizeof (*l));
  if (!l)
    return -1;
  s->list = l;
  if (!(l[s->nlist] = strdup (name)))
    return -1;
  s->nlist++;
  return 0;
}

/* Fill the list from SRC: the display, one file or stream, or for
   list:FILE the lines of FILE but empty ones and # comments.  */
static int
source_list (struct source *s, const char *src)
{
  if (strncmp (src, "list:", 5) != 0)
    return source_add (s, s->screen ? src : strchr (src, ':') + 1);
  FILE *f = fopen (src + 5, "r");
  if (!f)
    {
      fprintf (stderr, "%s: %s\n", src + 5, strerror (errno));
      return -1;
    }
  char *line = NULL;
  size_t cap = 0;
  int rc = 0;
  while (rc == 0 && getline (&line, &cap, f) > 0)
    {
      line[strcspn (line, "\r\n")] = '\0';
      if (line[0] && line[0] != '#')
	rc = source_add (s, line);
    }
  free (line);
  fclose (f);
  if (rc == 0 && !s->nlist)
    {
      fprintf (stderr, "%s: nothing to play in it\n", src + 5);
      rc = -1;
    }
  return rc;
}

/* Set up S for SRC and start ffmpeg; LOOP to repeat the list.  */
static int
source_init (struct source *s, const char *src, int loop)
{
  memset (s, 0, sizeof (*s));
  pthread_mutex_init (&s->mu, NULL);
  pthread_cond_init (&s->cv, NULL);
  s->bars = strcmp (src, "bars") == 0;
  s->screen = strcmp (src, "screen") == 0;
  s->loop = loop;
  s->aring = calloc (AUD_RING * 2, sizeof (int16_t));
  for (int i = 0; i < (s->bars ? 1 : VID_SLOTS); i++)
    if (!(s->slot[i] = malloc (sizeof (struct frame))))
      return -1;
  if (s->bars)
    {
      uint8_t *rgb = malloc ((size_t) SRC_W * SRC_H * 3);
      if (!rgb)
	return -1;
      bars_rgb (rgb);
      frame_from_rgb (s->slot[0], rgb);
      free (rgb);
      fprintf (stderr, "Source  : EBU 75%% bars, 1 kHz left, 400 Hz"
	       " right at -12 dBFS\n");
      return 0;
    }
  if (source_list (s, src) < 0 || source_start (s, s->list[0]) < 0)
    return -1;
  s->at = 1;
  /* The first file starts at frame 0, sample 0.  */
  s->cut = 1;
  pthread_create (&s->vth, NULL, video_reader, s);
  pthread_create (&s->ath, NULL, audio_reader, s);
  return 0;
}

/* Wait for a picture and AUDIO_S seconds of sound.  -1 if no picture.  */
static int
source_prime (struct source *s, double audio_s)
{
  if (s->bars)
    return 0;
  struct timespec until;
  clock_gettime (CLOCK_REALTIME, &until);
  until.tv_sec += 15;
  pthread_mutex_lock (&s->mu);
  while (!g_stop && !s->vend
	 && (s->vhead < 1
	     || (!s->aeof && s->ahead < (uint64_t) (audio_s * NICAM_RATE))))
    if (pthread_cond_timedwait (&s->cv, &s->mu, &until) == ETIMEDOUT)
      break;
  int ok = s->vhead >= 1;
  pthread_mutex_unlock (&s->mu);
  return ok ? 0 : -1;
}

/* The frame to show: with TAKE, the next from ffmpeg or the last again;
   *ENDED set when there will be no more.  */
static const struct frame *
source_frame (struct source *s, int take, int *ended)
{
  if (s->bars)
    return s->slot[0];
  pthread_mutex_lock (&s->mu);
  /* A new file's first picture waits until the old file's sound is out.  */
  int wait = s->cut && s->vtail == s->vcut && s->atail < s->acut;
  if (take && s->vtail < s->vhead && !wait)
    {
      if (s->vtail++ == s->vcut)
	s->cut = 0;
      pthread_cond_broadcast (&s->cv);
    }
  else if (take)
    {
      s->repeats++;
      if (s->vend && !wait)
	*ended = 1;
    }
  const struct frame *f = s->slot[(s->vtail ? s->vtail - 1 : 0) % VID_SLOTS];
  pthread_mutex_unlock (&s->mu);
  return f;
}

/* Next N stereo samples, -1..1, into LR, padded with silence.  */
static void
source_audio (struct source *s, float *lr, int n)
{
  if (s->bars)
    {
      static const double hz[2] = { 1000.0, 400.0 };
      double amp = pow (10.0, -12.0 / 20.0);
      for (int i = 0; i < n; i++)
	for (int c = 0; c < 2; c++)
	  {
	    lr[2 * i + c] = (float) (amp * sin (s->tone_ph[c]));
	    s->tone_ph[c] += 2.0 * M_PI * hz[c] / NICAM_RATE;
	    if (s->tone_ph[c] > 2.0 * M_PI)
	      s->tone_ph[c] -= 2.0 * M_PI;
	  }
      return;
    }
  pthread_mutex_lock (&s->mu);
  for (int i = 0; i < n; i++)
    /* A file's sound waits for its first picture.  */
    if (s->atail < s->ahead && !(s->cut && s->atail == s->acut))
      {
	size_t at = (size_t) (s->atail++ % AUD_RING);
	lr[2 * i] = s->aring[2 * at] / 32768.0f;
	lr[2 * i + 1] = s->aring[2 * at + 1] / 32768.0f;
      }
    else
      {
	lr[2 * i] = lr[2 * i + 1] = 0.0f;
	s->pads++;
      }
  pthread_cond_broadcast (&s->cv);
  pthread_mutex_unlock (&s->mu);
}

/* Stop ffmpeg and the readers.  */
static void
source_stop (struct source *s)
{
  /* Stop under the lock, so source_next starts nothing more.  */
  pthread_mutex_lock (&s->mu);
  g_stop = 1;
  pid_t pid = s->pid;
  pthread_cond_broadcast (&s->cv);
  pthread_mutex_unlock (&s->mu);
  if (s->bars)
    return;
  if (pid > 0)
    {
      /* SIGKILL ffmpeg if SIGTERM fails: it may be stuck writing a pipe.  */
      kill (pid, SIGTERM);
      for (int i = 0; i < 50 && waitpid (pid, NULL, WNOHANG) == 0; i++)
	usleep (10000);
      if (waitpid (pid, NULL, WNOHANG) == 0)
	{
	  kill (pid, SIGKILL);
	  waitpid (pid, NULL, 0);
	}
    }
  pthread_join (s->vth, NULL);
  pthread_join (s->ath, NULL);
  if (s->vfd >= 0)
    {
      close (s->vfd);
      close (s->afd);
    }
}

/* State of a VGA line.  */
struct meta
{
  uint64_t n;			/* VGA line, counted from the start */
  int pal;			/* PAL line, 1..625 */
  int8_t sv;			/* V axis switch */
  struct pal_line info;
  const float *y, *u, *v;	/* source row, or NULL */
  uint32_t fm[BB_LINE];		/* FM carrier phase, 2^32 a turn */
  int ttx_on;			/* a teletext data line */
  uint8_t ttx[BB_LINE];		/* its waveform, TTX_BLANK..TTX_WHITE */
};

#define AGC_TARGET  0.1		/* -20 dBFS rms */
#define AGC_MIN     0.316	/* -10 dB */
#define AGC_MAX     5.62	/* +15 dB */
#define AGC_GATE    5.6e-3	/* -45 dBFS */
#define AGC_CEIL    0.89	/* -1 dBFS: the limiter's ceiling */
#define AGC_HOLD    (NICAM_RATE / 50)	/* the limiter's hold, 20 ms */

/* Automatic audio gain: a level steers the gain toward
   -20 dBFS rms, then a peak limiter.  */
struct agc
{
  double ms, fast;		/* levels over 0.3 s and 30 ms */
  double gain, lim;
  int hold;
};

/* WANT within the gain's range.  */
static double
agc_clamp (double want)
{
  return want < AGC_MIN ? AGC_MIN : want > AGC_MAX ? AGC_MAX : want;
}

/* Sample LR through the gain control A.  */
static void
agc_run (struct agc *a, float lr[2])
{
  static const double k_lvl = 1.0 / (0.3 * NICAM_RATE);
  static const double k_fast = 1.0 / (0.03 * NICAM_RATE);
  static const double k_down = 1.0 / (0.1 * NICAM_RATE);
  static const double k_up = 1.0 / (5.0 * NICAM_RATE);
  static const double k_rel = 1.0 / (0.1 * NICAM_RATE);
  static const double gate = AGC_GATE * AGC_GATE;
  double m = 0.5 * ((double) lr[0] * lr[0] + (double) lr[1] * lr[1]);
  /* A burst counts at most 10 dB over the level, or over the level the
     gain is set for.  */
  double aim = AGC_TARGET * AGC_TARGET / (a->gain * a->gain);
  a->ms += (fmin (m, fmax (10.0 * a->ms, fmax (gate, aim))) - a->ms) * k_lvl;
  a->fast += (m - a->fast) * k_fast;
  if (a->ms > gate)
    {
      double want = agc_clamp (AGC_TARGET / sqrt (a->ms));
      if (want < a->gain)
	a->gain += (want - a->gain) * k_down;
      /* Up only while there is sound now, toward the louder level.  */
      else if (a->fast > gate && a->fast > 0.1 * a->ms)
	{
	  double up = agc_clamp (AGC_TARGET / sqrt (fmax (a->ms, a->fast)));
	  if (up > a->gain)
	    a->gain += (up - a->gain) * k_up;
	}
    }
  double l = lr[0] * a->gain, r = lr[1] * a->gain;
  double pk = fmax (fabs (l), fabs (r));
  if (pk * a->lim > AGC_CEIL)
    {
      a->lim = AGC_CEIL / pk;
      a->hold = AGC_HOLD;
    }
  else if (a->hold)
    a->hold--;
  else
    a->lim += (1.0 - a->lim) * k_rel;
  lr[0] = (float) (l * a->lim);
  lr[1] = (float) (r * a->lim);
}

/* The signal generator: set-up and state.  */
struct gen
{
  struct plan pl;
  struct ttx tt;		/* teletext, when on */
  int ramp;			/* taper either side of the blank, pixels */
  float *rampw;			/* taper weights */
  float floor;			/* the DAC in the blank, from its middle */
  double t_start_us;		/* VGA line start, us from 0H */
  int fix;			/* line blank correction on */
  int fix_ng, fix_pre, fix_post;	/* pixels: gap, before it, after */
  float *fix_m;			/* fix_pre + fix_post rows of fix_ng */
  double nic_off;		/* NICAM symbol delay, baseband samples */
  int colour, nicam;
  double fm_amp, nic_amp, scale;
  int shaping;
  int half, shift;		/* levels a side of the middle; byte shift */
  float ns_b[7], ns_a[7];	/* noise shaping, B - A and A */

  struct shapes sh;
  float vsb_re[VSB_TAPS], vsb_im[VSB_TAPS];
  float *ip;			/* resampler taps, IP_TAPS a pixel */
  int32_t *ip_base;		/* first input sample for each pixel */
  float rot_re[CENTRE_PER], rot_im[CENTRE_PER];	/* shift by -BB_CENTRE */
  float nic_pulse[2 * NIC_SPAN * NIC_PH + 1];
  float sym_re[4], sym_im[4];	/* QPSK constellation */

  uint64_t sc_step, nic_step, if_step;	/* per baseband / DAC sample */
  uint32_t fm_base;		/* FM rest frequency, per baseband sample */
  double fm_dev;		/* Hz of deviation per full scale input */
  double fm_step_hz;		/* phase step per Hz */
  double sym_bb;		/* baseband samples a NICAM symbol */

  struct meta *meta;		/* META_RING lines */
  uint8_t *sym;			/* SYM_RING symbols */
  uint64_t nsym;		/* symbols made */
  float *dev;			/* DEV_RING deviation samples, Hz */
  uint64_t ndev;
  uint32_t fm_ph;

  float *aud;			/* AUD_RING stereo, for both coders */
  uint64_t naud;		/* samples taken from the source */
  uint64_t aud_fm, aud_nic;	/* next sample each coder uses */
  struct nicam nc;
  double fm_x1, fm_y1, fm_b0, fm_b1, fm_a1;	/* pre-emphasis */
  float fm_hist[16];		/* interpolator input */
  float up[4][16];		/* x4 interpolator */
  double gain;			/* audio gain */
  int agc_on;			/* AUDIO_GAIN_DB=auto */
  struct agc agc;
  uint64_t fm_clips;
  FILE *ref;			/* -T: the audio that went in */

  struct source *src;
  const struct frame *cur;
  int ended;
  uint64_t lines;		/* meta made */
};

#define FM_ALIGN_HZ 17000.0	/* deviation at the alignment level */
#define ALIGN_DBFS  (-9.0)	/* alignment level of the input */
#define FM_MAX_HZ   60000.0	/* deviation limit */

/* Set up the FM pre-emphasis, deviation and x4 interpolator.  */
static void
fm_init (struct gen *g)
{
  /* Pre-emphasis of 50 us, flat above 20 kHz, bilinear.  */
  double k = 2.0 * NICAM_RATE, t1 = 50e-6, t2 = 1.0 / (2.0 * M_PI * 20e3);
  double d = 1.0 + k * t2;
  g->fm_b0 = (1.0 + k * t1) / d;
  g->fm_b1 = (1.0 - k * t1) / d;
  g->fm_a1 = (1.0 - k * t2) / d;
  double w = 2.0 * M_PI * 400.0;
  double h400 = sqrt ((1.0 + w * w * t1 * t1) / (1.0 + w * w * t2 * t2));
  g->fm_dev = FM_ALIGN_HZ / (pow (10.0, ALIGN_DBFS / 20.0) * h400);

  /* Interpolate x4 to 128 kHz: 64 taps as 4 phases of 16.  */
  float h[64];
  design_lowpass (h, 64, 15.5e3 / (4.0 * NICAM_RATE), 7.0);
  for (int p = 0; p < 4; p++)
    for (int t = 0; t < 16; t++)
      g->up[p][t] = 4.0f * h[4 * t + p];
}

/* Audio sample I into LR, taken from the source when first wanted.  */
static void
aud_at (struct gen *g, uint64_t i, float lr[2])
{
  while (g->naud <= i)
    {
      float s[2];
      source_audio (g->src, s, 1);
      if (g->agc_on)
	agc_run (&g->agc, s);
      else
	{
	  s[0] *= (float) g->gain;
	  s[1] *= (float) g->gain;
	}
      size_t at = (size_t) (g->naud % AUD_RING);
      g->aud[2 * at] = s[0];
      g->aud[2 * at + 1] = s[1];
      if (g->ref)
	{
	  int16_t o[2];
	  for (int c = 0; c < 2; c++)
	    {
	      float v = s[c] * 32767.0f;
	      o[c] = (int16_t) (v > 32767.0f ? 32767 : v < -32768.0f
				? -32768 : lrintf (v));
	    }
	  fwrite (o, sizeof (o), 1, g->ref);
	}
      g->naud++;
    }
  size_t at = (size_t) (i % AUD_RING);
  lr[0] = g->aud[2 * at];
  lr[1] = g->aud[2 * at + 1];
}

/* Make FM deviation samples, at 128 kHz, up to index N.  */
static void
fm_more (struct gen *g, uint64_t n)
{
  while (g->ndev < n)
    {
      float lr[2];
      aud_at (g, g->aud_fm++, lr);
      double x = 0.5 * (lr[0] + lr[1]);
      double y = g->fm_b0 * x + g->fm_b1 * g->fm_x1 - g->fm_a1 * g->fm_y1;
      g->fm_x1 = x;
      g->fm_y1 = y;
      memmove (g->fm_hist + 1, g->fm_hist, sizeof (float) * 15);
      g->fm_hist[0] = (float) (y * g->fm_dev);
      for (int p = 0; p < 4; p++)
	{
	  float acc = 0.0f;
	  for (int t = 0; t < 16; t++)
	    acc += g->up[p][t] * g->fm_hist[t];
	  if (acc > FM_MAX_HZ || acc < -FM_MAX_HZ)
	    {
	      g->fm_clips++;
	      acc = acc > 0 ? (float) FM_MAX_HZ : (float) -FM_MAX_HZ;
	    }
	  g->dev[g->ndev++ % DEV_RING] = acc;
	}
    }
}

/* Make NICAM symbols, a frame at a time, up to index N.  */
static void
nicam_more (struct gen *g, uint64_t n)
{
  while (g->nsym < n)
    {
      float pcm[2 * NICAM_SAMPLES];
      for (int i = 0; i < NICAM_SAMPLES; i++)
	aud_at (g, g->aud_nic++, pcm + 2 * i);
      uint8_t bits[NICAM_FRAME_BITS], sym[NICAM_FRAME_BITS / 2];
      nicam_frame (&g->nc, pcm, bits);
      nicam_symbols (&g->nc, bits, sym);
      for (int i = 0; i < NICAM_FRAME_BITS / 2; i++)
	g->sym[g->nsym++ % SYM_RING] = sym[i];
    }
}

/* Make the state of the next VGA line.  */
static void
meta_next (struct gen *g)
{
  uint64_t n = g->lines++;
  struct meta *m = &g->meta[n % META_RING];
  /* Number the lines so the ring's vertical blank falls on VBL_LINE.  */
  uint64_t p0 = (uint64_t) ((VBL_LINE - 1 + 2 * PAL_LINES
			     - (int) g->pl.vact % PAL_LINES) % PAL_LINES);
  uint64_t pn = n + p0;
  m->n = n;
  m->pal = (int) (pn % PAL_LINES) + 1;
  m->sv = (pn & 1) ? -1 : 1;
  m->info = pal_line_info (m->pal);
  /* A new picture at the top of each PAL frame.  */
  if (m->pal == 1 || !g->cur)
    g->cur = source_frame (g->src, m->pal == 1, &g->ended);
  int slot;
  m->ttx_on = 0;
  if (g->tt.on && ttx_line (m->pal, &slot))
    {
      uint8_t pkt[42];
      ttx_next (&g->tt, slot, time (NULL), pkt);
      m->ttx_on = ttx_render (&g->tt, m->pal, pkt, m->ttx) == 0;
    }
  int row = pal_row (m->pal);
  m->y = row >= 0 ? g->cur->y[row] : NULL;
  m->u = row >= 0 ? g->cur->u[row] : NULL;
  m->v = row >= 0 ? g->cur->v[row] : NULL;

  /* FM phase along the line, the deviation interpolated linearly.  */
  const double per = BB_HZ / (4.0 * NICAM_RATE);
  uint64_t m0 = n * BB_LINE;
  fm_more (g, (uint64_t) ((m0 + BB_LINE) / per) + 3);
  for (int i = 0; i < BB_LINE; i++)
    {
      double t = (double) (m0 + (uint64_t) i) / per;
      uint64_t k = (uint64_t) t;
      double f = t - (double) k;
      double d = g->dev[k % DEV_RING] * (1.0 - f)
	+ g->dev[(k + 1) % DEV_RING] * f;
      m->fm[i] = g->fm_ph;
      g->fm_ph += g->fm_base + (uint32_t) (int32_t) lrint (d * g->fm_step_hz);
    }
  if (g->nicam)
    nicam_more (g, (uint64_t) ((double) (m0 + 2 * BB_LINE) / g->sym_bb)
		+ NIC_SPAN + 2);
}

/* Gain making up the DAC's sinc loss F Hz from vision, at most 10 dB.  */
static double
tilt (const struct plan *pl, double f)
{
  double x0 = M_PI * pl->rf / pl->fs, x = M_PI * (pl->rf + f) / pl->fs;
  double g = fabs (sin (x0) / x0) / fmax (fabs (sin (x) / x), 1e-9);
  return g > 3.16 ? 3.16 : g;
}

#define FIX_RAMP_MAX 64		/* pixels of taper at most */
#define FIX_NG_MAX   512	/* pixels of blank and tapers at most */
#define FIX_PRE_US   1.5	/* correction before the blank */
#define FIX_POST_US  0.8	/* and after it */

/* Raised cosine pulse, 100 % roll-off, at X symbols.  */
static double
fix_rc (double x)
{
  double d = 1.0 - 4.0 * x * x;
  if (fabs (d) < 1e-8)
    return 0.5;
  return sinc (x) * cos (M_PI * x) / d;
}

/* Work out G->fix_m, the correction either side of a line blank that puts
   back in the NICAM band what the blank removes.  -1 on failure.  */
static int
fix_init (struct gen *g)
{
  const struct plan *pl = &g->pl;
  const char *e;
  double pre_us = (e = getenv ("PAL_FIX_PRE_US")) ? atof (e) : FIX_PRE_US;
  double post_us = (e = getenv ("PAL_FIX_POST_US")) ? atof (e) : FIX_POST_US;
  double lambda = (e = getenv ("PAL_FIX_LAMBDA")) ? atof (e) : 0.03;
  int R = g->ramp, hb = (int) (pl->htot - pl->hact);
  int ng = hb + 2 * R;
  int pre = (int) lrint (pre_us * 1e-6 * pl->fs);
  int post = (int) lrint (post_us * 1e-6 * pl->fs);
  int no = pre + post;
  double mu = (e = getenv ("PAL_FIX_VIDEO")) ? atof (e) : 1.0;
  /* What the correction reads of the line before must be within PRE.  */
  double back = fabs (g->t_start_us) * 13.5
    + (double) (hb + R) * BB_LINE / pl->htot + IP_TAPS;
  if (ng > FIX_NG_MAX || back > PRE - 2
      || pre + R + post + R >= (int) pl->hact)
    {
      fprintf (stderr, "line blank correction: off, the blank is too long"
	       " (%d pixels with its tapers)\n", ng);
      g->fix = 0;
      return 0;
    }
  /* NICAM carrier in the DAC output, and pixels a symbol.  */
  double fn = pl->inverted ? pl->if_vision - 6.552e6 : pl->if_vision + 6.552e6;
  double sym = pl->fs / 364000.0;
  double *a = malloc (sizeof (double) * (size_t) no * (size_t) no);
  double *b = malloc (sizeof (double) * (size_t) no * (size_t) ng);
  int *po = malloc (sizeof (int) * (size_t) no);
  g->fix_m = malloc (sizeof (float) * (size_t) no * (size_t) ng);
  if (!a || !b || !po || !g->fix_m)
    return -1;
  /* Positions of the corrected pixels, from the first tapered one.  */
  for (int o = 0; o < no; o++)
    po[o] = o < pre ? o - pre : ng + (o - pre);
  /* Keep the correction out of the video, -1.25..+5.5 MHz.  */
  double fv = pl->inverted ? pl->if_vision - 2.125e6 : pl->if_vision + 2.125e6;
#define FIX_K(d) (fix_rc ((d) / sym) * cos (2.0 * M_PI * fn * (d) / pl->fs))
#define FIX_V(d) (sinc (6.75e6 * (d) / pl->fs) \
		  * cos (2.0 * M_PI * fv * (d) / pl->fs))
  /* Set up (K + mu V + lambda I) M = -K; K the NICAM band, V the video.  */
  for (int i = 0; i < no; i++)
    {
      for (int j = 0; j < no; j++)
	a[i * no + j] = FIX_K ((double) (po[i] - po[j]))
	  + mu * FIX_V ((double) (po[i] - po[j])) + (i == j ? lambda : 0.0);
      for (int j = 0; j < ng; j++)
	b[i * ng + j] = -FIX_K ((double) (po[i] - j));
    }
#undef FIX_K
#undef FIX_V
  /* Cholesky, a = l l'; then a x = b for every column of b.  */
  for (int j = 0; j < no; j++)
    {
      for (int k = 0; k < j; k++)
	for (int i = j; i < no; i++)
	  a[i * no + j] -= a[i * no + k] * a[j * no + k];
      if (!(a[j * no + j] > 0.0))
	{
	  fprintf (stderr, "line blank correction: no solution\n");
	  return -1;
	}
      double d = sqrt (a[j * no + j]);
      for (int i = j; i < no; i++)
	a[i * no + j] /= d;
    }
  for (int c = 0; c < ng; c++)
    {
      for (int i = 0; i < no; i++)
	{
	  double v = b[i * ng + c];
	  for (int k = 0; k < i; k++)
	    v -= a[i * no + k] * b[k * ng + c];
	  b[i * ng + c] = v / a[i * no + i];
	}
      for (int i = no - 1; i >= 0; i--)
	{
	  double v = b[i * ng + c];
	  for (int k = i + 1; k < no; k++)
	    v -= a[k * no + i] * b[k * ng + c];
	  b[i * ng + c] = v / a[i * no + i];
	}
    }
  /* What is missing at gap pixel c is (taper - 1) (x - floor).  */
  for (int c = 0; c < ng; c++)
    {
      double w = c < R ? g->rampw[R - 1 - c] : c < R + hb ? 0.0
	: g->rampw[c - R - hb];
      for (int i = 0; i < no; i++)
	g->fix_m[i * ng + c] = (float) (b[i * ng + c] * (w - 1.0));
    }
  free (a);
  free (b);
  free (po);
  g->fix_ng = ng;
  g->fix_pre = pre;
  g->fix_post = post;
  return 0;
}

/* Set up G for plan PL and source SRC from config C and the options.  */
static int
gen_init (struct gen *g, const struct conf *c, const struct plan *pl,
	  struct source *src, double tx_gain, const char *colour,
	  int nicam, int dac8, int fix, int agc, double audio_db)
{
  memset (g, 0, sizeof (*g));
  g->pl = *pl;
  g->src = src;
  g->colour = strcmp (colour, "pal") == 0;
  g->nicam = nicam;
  g->fm_amp = pow (10.0, strtod (conf_get (c, "FM_LEVEL_DB"), NULL) / 20.0);
  g->nic_amp = nicam
    ? pow (10.0, strtod (conf_get (c, "NICAM_LEVEL_DB"), NULL) / 20.0) : 0.0;
  g->agc_on = agc;
  g->gain = pow (10.0, audio_db / 20.0);
  g->agc.gain = 1.0;
  g->agc.lim = 1.0;
  g->shaping = atoi (conf_get (c, "NOISE_SHAPING"));
  g->half = dac8 ? 128 : 32;
  g->shift = dac8 ? 0 : 2;
  g->fm_amp *= tilt (pl, 6.0e6);
  g->nic_amp *= tilt (pl, 6.552e6);
  /* Full scale: sync tip (1) + FM carrier + twice the NICAM rms.  */
  g->scale = tx_gain * (g->half - 1) / (1.0 + g->fm_amp + 2.0 * g->nic_amp);

  g->meta = calloc (META_RING, sizeof (struct meta));
  g->sym = calloc (SYM_RING, 1);
  g->dev = calloc (DEV_RING, sizeof (float));
  g->aud = calloc (AUD_RING * 2, sizeof (float));
  g->ip = malloc (sizeof (float) * (pl->htot + FIX_RAMP_MAX) * IP_TAPS);
  g->ip_base = malloc (sizeof (int32_t) * (pl->htot + FIX_RAMP_MAX));
  if (!g->meta || !g->sym || !g->dev || !g->aud || !g->ip || !g->ip_base)
    return -1;
  shapes_init (&g->sh);

  /* Rates follow the DAC clock as it really is.  */
  double bb = BB_HZ * pl->fs / pl->fs_nom;
  double centre = BB_CENTRE * pl->fs / pl->fs_nom;
  g->sc_step = step64 (4433618.75 / bb);
  g->nic_step = step64 ((6.552e6 - centre) / bb);
  g->fm_base = (uint32_t) (step64 ((6.0e6 - centre) / bb) >> 32);
  g->fm_step_hz = 4294967296.0 / bb;
  double ifc = pl->inverted ? pl->k * pl->fs - (pl->rf + centre)
    : pl->rf + centre - pl->k * pl->fs;
  g->if_step = step64 (ifc / pl->fs);
  g->sym_bb = BB_HZ / 364000.0;
  for (int i = 0; i < CENTRE_PER; i++)
    {
      double a = -2.0 * M_PI * BB_CENTRE / BB_HZ * i;
      g->rot_re[i] = (float) cos (a);
      g->rot_im[i] = (float) sin (a);
    }

  /* Noise shaping B/A: notches 0.3, 2.2 and 4.2 MHz above vision.  */
  {
    static const double at[3] = { 0.3e6, 2.2e6, 4.2e6 };
    const double r = 0.6;
    double b[7] = { 1 }, a[7] = { 1 };
    for (int i = 0; i < 3; i++)
      {
	double f0 =
	  pl->inverted ? pl->if_vision - at[i] : pl->if_vision + at[i];
	double c = 2.0 * cos (2.0 * M_PI * f0 / pl->fs);
	double bs[3] = { 1, -c, 1 }, as[3] = { 1, -r * c, r * r };
	double nb[7] = { 0 }, na[7] = { 0 };
	for (int j = 0; j <= 2 * i; j++)
	  for (int k = 0; k < 3; k++)
	    {
	      nb[j + k] += b[j] * bs[k];
	      na[j + k] += a[j] * as[k];
	    }
	memcpy (b, nb, sizeof (b));
	memcpy (a, na, sizeof (a));
      }
    for (int k = 0; k < 7; k++)
      {
	g->ns_b[k] = (float) (b[k] - a[k]);
	g->ns_a[k] = (float) a[k];
      }
  }

  /* VSB filter, by frequency sampling, with the sinc loss made up.  */
  {
    const int nf = 8192;
    const double d = 0.5 * (VSB_TAPS - 1);
    double re[VSB_TAPS] = { 0 }, im[VSB_TAPS] = { 0 }, sum = 0.0;
    for (int i = 0; i < nf; i++)
      {
	double f = (i + 0.5) / nf * BB_HZ - 0.5 * BB_HZ, h;
	if (f < -2.25e6 || f > 6.6e6)
	  h = 0.0;
	else if (f < -1.25e6)
	  h = 0.5 - 0.5 * cos (M_PI * (f + 2.25e6) / 1e6);
	else if (f > 5.6e6)
	  h = 0.5 + 0.5 * cos (M_PI * (f - 5.6e6) / 1e6);
	else
	  h = 1.0;
	h *= tilt (pl, f);
	for (int k = 0; k < VSB_TAPS; k++)
	  {
	    double a = 2.0 * M_PI * f / BB_HZ * (k - d);
	    re[k] += h * cos (a) / nf;
	    im[k] += h * sin (a) / nf;
	  }
      }
    for (int k = 0; k < VSB_TAPS; k++)
      {
	double w = kaiser ((k - d) / (d + 1.0), 5.0);
	re[k] *= w;
	im[k] *= w;
	sum += re[k];
      }
    for (int k = 0; k < VSB_TAPS; k++)
      {
	g->vsb_re[k] = (float) (re[k] / sum);
	g->vsb_im[k] = (float) (im[k] / sum);
      }
  }

  /* Taper either side of the blank: 10 pixels, or 0.16 us over a link.  */
  {
    const char *e = getenv ("PAL_RAMP_US");
    double us = e ? atof (e) : g_link_mode ? 0.16 : 0.0;
    g->ramp = us > 0.0 ? (int) lrint (us * 1e-6 * pl->fs) : 10;
    if (g->ramp < 4)
      g->ramp = 4;
    if (g->ramp > FIX_RAMP_MAX)
      g->ramp = FIX_RAMP_MAX;
    g->rampw = malloc (sizeof (float) * (size_t) g->ramp);
    if (!g->rampw)
      return -1;
    for (int i = 0; i < g->ramp; i++)
      g->rampw[i] = (float) (0.5 - 0.5 * cos (M_PI * (i + 0.5) / g->ramp));
    g->floor = (float) ((int) pl->blank_level - g->half);
    g->fix = fix && nicam;
    g->t_start_us = T_START_US;
    if (g->fix && fix_init (g) < 0)
      return -1;
    if ((e = getenv ("PAL_T_START_US")))
      g->t_start_us = atof (e);
    /* Delay NICAM so the vertical blank starts 8.5 symbols into a frame.  */
    double ms = (pl->vact - 1.0) * BB_LINE + g->t_start_us * 13.5
      + (double) pl->hact * BB_LINE / pl->htot - 8.5 * BB_HZ / 364000.0;
    if ((e = getenv ("PAL_NIC_SHIFT_SYM")))
      ms += atof (e) * BB_HZ / 364000.0;
    g->nic_off = fmod (ms, 364.0 * BB_HZ / 364000.0);
  }

  /* Resampler: windowed sinc taps at each pixel's baseband position.  */
  for (uint32_t j = 0; j < pl->htot + FIX_RAMP_MAX; j++)
    {
      double mu = g->t_start_us * 13.5 + (double) j * BB_LINE / pl->htot;
      int b = (int) floor (mu) - (IP_TAPS / 2 - 1);
      double sum = 0.0, t[IP_TAPS];
      for (int k = 0; k < IP_TAPS; k++)
	{
	  double x = mu - (b + k);
	  t[k] = sinc (x) * kaiser (x / (IP_TAPS / 2.0), 6.0);
	  sum += t[k];
	}
      for (int k = 0; k < IP_TAPS; k++)
	g->ip[j * IP_TAPS + k] = (float) (t[k] / sum);
      g->ip_base[j] = b;
    }

  /* NICAM pulse, H(f) = cos (pi f ts / 2) to 1 / ts, unit rms.  */
  {
    double pw = 0.0;
    for (int i = 0; i <= 2 * NIC_SPAN * NIC_PH; i++)
      {
	double tau = (double) i / NIC_PH - NIC_SPAN;
	double a = M_PI / 2.0, b = 2.0 * M_PI * tau;
	double p = sinc ((a - b) / M_PI) + sinc ((a + b) / M_PI);
	p *= kaiser (tau / NIC_SPAN, 2.0);
	g->nic_pulse[i] = (float) p;
	pw += p * p / NIC_PH;
      }
    for (int i = 0; i <= 2 * NIC_SPAN * NIC_PH; i++)
      g->nic_pulse[i] /= (float) sqrt (pw);
    for (int q = 0; q < 4; q++)
      {
	g->sym_re[q] = (float) cos (M_PI / 4.0 + q * M_PI / 2.0);
	g->sym_im[q] = (float) sin (M_PI / 4.0 + q * M_PI / 2.0);
      }
  }

  /* NICAM gain: 400 Hz at the alignment level is -24.3 dBFS after J.17.  */
  {
    double w = 2.0 * M_PI * 400.0;
    double h = sqrt ((9e6 + w * w) / (75.0 * 9e6 + w * w));
    nicam_init (&g->nc, pow (10.0, (-24.3 - ALIGN_DBFS) / 20.0) / h);
  }
  fm_init (g);
  return 0;
}

/* State of VGA line LINE, or NULL if none.  */
static inline const struct meta *
meta_of (const struct gen *g, int64_t line)
{
  if (line < 0 || (uint64_t) line >= g->lines)
    return NULL;
  return &g->meta[(uint64_t) line % META_RING];
}

/* Composite video at baseband sample M, in volts: sync -0.3, white 0.7.  */
static inline float
composite (const struct gen *g, int64_t m)
{
  int64_t line = m >= 0 ? m / BB_LINE : -1;
  const struct meta *mt = meta_of (g, line);
  if (!mt)
    return 0.0f;
  int pos = (int) (m - line * BB_LINE);
  const struct shapes *s = &g->sh;
  float sync = s->next_edge[pos];
  if (mt->info.first)
    sync += s->sync[mt->info.first][0][pos];
  if (mt->info.second)
    sync += s->sync[mt->info.second][1][pos];
  float v = -0.3f * sync, cu = 0.0f, cv = 0.0f;
  int px = pos - SRC_X0;
  if (mt->y && px >= 0 && px < SRC_W)
    {
      float w = s->win[mt->info.act][pos];
      v += w * mt->y[px];
      cu = w * mt->u[px];
      cv = w * mt->v[px];
    }
  if (mt->ttx_on)
    v += (float) ((int) mt->ttx[pos] - TTX_BLANK)
      * (0.7f / (TTX_WHITE - TTX_BLANK));
  if (!g->colour)
    return v;
  if (mt->info.burst)
    {
      /* Burst at +-135 degrees, 0.3 V peak to peak.  */
      float b = s->burst[pos] * 0.10607f;
      cu -= b;
      cv += b;
    }
  uint64_t ph = g->sc_step * (uint64_t) m;
  unsigned i = (unsigned) (ph >> (64 - LUT_BITS));
  return v + cu * lut_sin[i] + (float) mt->sv * cv * lut_cos[i];
}

/* CHUNK_LINES VGA lines of DAC samples.  */
struct chunk
{
  uint64_t l0;			/* first VGA line */
  uint8_t *out;			/* DAC bytes, active pixels only */
  uint32_t nout;
  uint64_t clips, overmod;	/* DAC clips, picture overshoots */
  int state;			/* 0 free, 1 ready, 2 busy, 3 done */
};

/* A worker's buffers.  */
struct scratch
{
  float *a, *zr, *zi, *x;	/* envelope, baseband, one line's pixels */
};

#define HALFV (VSB_TAPS / 2)
#define ZLEN  (CHUNK_LINES * BB_LINE + PRE + POST)

/* Allocate S for lines of HACT pixels.  -1 if out of memory.  */
static int
scratch_init (struct scratch *s, uint32_t hact)
{
  s->x = malloc (sizeof (float) * hact);
  s->a = malloc (sizeof (float) * (ZLEN + 2 * HALFV));
  s->zr = malloc (sizeof (float) * ZLEN);
  s->zi = malloc (sizeof (float) * ZLEN);
  return s->a && s->zr && s->zi && s->x ? 0 : -1;
}

/* Pixel J of the line at BASE in the chunk's baseband, mixed up at IF
   phase PH and scaled; J may run on past the line's end.  */
static inline float
pixel (const struct gen *g, const struct scratch *sc, int64_t base,
       uint32_t j, uint64_t ph)
{
  const float *h = g->ip + j * IP_TAPS;
  const float *zr = sc->zr + base + g->ip_base[j];
  const float *zi = sc->zi + base + g->ip_base[j];
  float wr = 0.0f, wi = 0.0f;
  for (int k = 0; k < IP_TAPS; k++)
    {
      wr += h[k] * zr[k];
      wi += h[k] * zi[k];
    }
  unsigned u = (unsigned) (ph >> (64 - LUT_BITS));
  return (wr * lut_cos[u] - wi * lut_sin[u]) * (float) g->scale;
}

/* Make the DAC samples of chunk CH, using the buffers SC.  */
static void
make_chunk (const struct gen *g, struct chunk *ch, struct scratch *sc)
{
  const struct plan *pl = &g->pl;
  int64_t mz0 = (int64_t) ch->l0 * BB_LINE - PRE;
  int64_t ma0 = mz0 - HALFV;
  int na = ZLEN + 2 * HALFV;
  uint64_t overmod = 0, clips = 0;

  /* Negative AM: sync tip 100 %, white 20 %, never below 3 %.  */
  for (int i = 0; i < na; i++)
    {
      float a = 1.0f - 0.8f * (composite (g, ma0 + i) + 0.3f);
      if (a < 0.03f)
	{
	  a = 0.03f;
	  overmod++;
	}
      sc->a[i] = a;
    }

  /* Complex baseband: VSB vision, FM and NICAM.  */
  for (int i = 0; i < ZLEN; i++)
    {
      int64_t m = mz0 + i;
      if (m < 0)
	{
	  sc->zr[i] = sc->zi[i] = 0.0f;
	  continue;
	}
      const float *a = sc->a + i;
      float vr = 0.0f, vi = 0.0f;
      for (int k = 0; k < VSB_TAPS; k++)
	{
	  vr += g->vsb_re[k] * a[VSB_TAPS - 1 - k];
	  vi += g->vsb_im[k] * a[VSB_TAPS - 1 - k];
	}
      int r = (int) ((uint64_t) m % CENTRE_PER);
      float zr = vr * g->rot_re[r] - vi * g->rot_im[r];
      float zi = vr * g->rot_im[r] + vi * g->rot_re[r];

      const struct meta *mt = meta_of (g, m / BB_LINE);
      if (mt)
	{
	  unsigned p = mt->fm[m % BB_LINE] >> (32 - LUT_BITS);
	  zr += (float) g->fm_amp * lut_cos[p];
	  zi += (float) g->fm_amp * lut_sin[p];
	}
      if (g->nicam)
	{
	  double t = ((double) m - g->nic_off) / g->sym_bb;
	  int64_t ic = (int64_t) floor (t);
	  float br = 0.0f, bi = 0.0f;
	  for (int64_t s = ic - NIC_SPAN + 1; s <= ic + NIC_SPAN; s++)
	    {
	      if (s < 0)
		continue;
	      long at = lrint ((t - (double) s + NIC_SPAN) * NIC_PH);
	      if (at < 0 || at > 2 * NIC_SPAN * NIC_PH)
		continue;
	      float p = g->nic_pulse[at];
	      unsigned q = g->sym[(uint64_t) s % SYM_RING];
	      br += p * g->sym_re[q];
	      bi += p * g->sym_im[q];
	    }
	  uint64_t ph = g->nic_step * (uint64_t) m;
	  unsigned u = (unsigned) (ph >> (64 - LUT_BITS));
	  float c = (float) g->nic_amp * lut_cos[u];
	  float s = (float) g->nic_amp * lut_sin[u];
	  zr += br * c - bi * s;
	  zi += br * s + bi * c;
	}
      sc->zr[i] = zr;
      sc->zi[i] = pl->inverted ? -zi : zi;
    }

  /* Each VGA line out of the vertical blank: resample, mix up, quantise.  */
  uint32_t nout = 0;
  /* Taper the output to the blank's level over RAMP pixels each side.  */
  const int RAMP = g->ramp;
  const float *ramp = g->rampw;
  for (int l = 0; l < CHUNK_LINES; l++)
    {
      uint64_t n = ch->l0 + (uint64_t) l;
      if (n % pl->vtot >= pl->vact)
	continue;
      uint8_t *o = ch->out + nout;
      int64_t base = (int64_t) n * BB_LINE - mz0;
      uint64_t ph0 = g->if_step * (n * pl->htot);
      /* Noise shaping: past errors and feedback.  */
      float eh[7] = { 0 }, uh[7] = { 0 };
      float *xl = sc->x;
      const float fl = g->floor;
      for (uint32_t j = 0; j < pl->hact; j++)
	xl[j] = pixel (g, sc, base, j, ph0 + g->if_step * j);
      if (g->fix)
	{
	  const int ng = g->fix_ng, hb = (int) (pl->htot - pl->hact);
	  float e[FIX_NG_MAX];
	  /* The gap after this line: correct the pixels before it.  */
	  if ((n + 1) % pl->vtot < pl->vact)
	    {
	      uint32_t j0 = pl->hact - (uint32_t) RAMP;
	      for (int i = 0; i < ng; i++)
		e[i] = (i < RAMP ? xl[j0 + (uint32_t) i]
			: pixel (g, sc, base, j0 + (uint32_t) i,
				 ph0 + g->if_step * (j0 + (uint32_t) i))) - fl;
	      float *d = xl + j0 - g->fix_pre;
	      const float *m = g->fix_m;
	      for (int k = 0; k < g->fix_pre; k++, m += ng)
		{
		  float c = 0.0f;
		  for (int i = 0; i < ng; i++)
		    c += m[i] * e[i];
		  d[k] += c;
		}
	    }
	  /* The gap before this line: correct the pixels after it.  */
	  if (n % pl->vtot != 0)
	    {
	      uint32_t j0 = pl->hact - (uint32_t) RAMP;
	      for (int i = 0; i < ng; i++)
		e[i] = (i >= RAMP + hb ? xl[i - RAMP - hb]
			: pixel (g, sc, base - BB_LINE, j0 + (uint32_t) i,
				 ph0 - g->if_step
				 * (pl->htot - j0 - (uint32_t) i))) - fl;
	      float *d = xl + RAMP;
	      const float *m = g->fix_m + (size_t) g->fix_pre * (size_t) ng;
	      for (int k = 0; k < g->fix_post; k++, m += ng)
		{
		  float c = 0.0f;
		  for (int i = 0; i < ng; i++)
		    c += m[i] * e[i];
		  d[k] += c;
		}
	    }
	}
      for (uint32_t j = 0; j < pl->hact; j++)
	{
	  float x = xl[j];
	  if (j < (uint32_t) RAMP)
	    x = ramp[j] * (x - fl) + fl;
	  else if (j >= pl->hact - (uint32_t) RAMP)
	    x = ramp[pl->hact - 1 - j] * (x - fl) + fl;
	  /* Feed back fb = ((B - A) / A) e, so q = x + (B/A) e.  */
	  float fb = 0.0f;
	  if (g->shaping)
	    {
	      for (int k = 1; k < 7; k++)
		fb += g->ns_b[k] * eh[k] - g->ns_a[k] * uh[k];
	      if (fb > 8.0f)
		fb = 8.0f;
	      if (fb < -8.0f)
		fb = -8.0f;
	    }
	  float v = x + fb;
	  int q = (int) lrintf (v);
	  if (q < -g->half || q > g->half - 1)
	    {
	      clips++;
	      q = q < -g->half ? -g->half : g->half - 1;
	    }
	  float e = (float) q - v;
	  if (e > 1.0f)
	    e = 1.0f;
	  if (e < -1.0f)
	    e = -1.0f;
	  for (int k = 6; k > 1; k--)
	    {
	      eh[k] = eh[k - 1];
	      uh[k] = uh[k - 1];
	    }
	  eh[1] = e;
	  uh[1] = fb;
	  o[j] = (uint8_t) ((q + g->half) << g->shift);
	}
      nout += pl->hact;
    }
  ch->nout = nout;
  ch->clips = clips;
  ch->overmod = overmod;
}

/* Chunk slots and the workers that fill them.  */
struct pool
{
  const struct gen *g;
  struct chunk slot[NSLOTS];
  pthread_mutex_t mu;
  pthread_cond_t work, done;	/* a chunk to make, a chunk made */
  int quit;
};

/* Worker thread: make the oldest ready chunk, until told to quit.  */
static void *
worker (void *arg)
{
  struct pool *p = arg;
  struct scratch sc;
  if (scratch_init (&sc, p->g->pl.hact) < 0)
    return NULL;
  pthread_mutex_lock (&p->mu);
  while (!p->quit)
    {
      struct chunk *c = NULL;
      for (int i = 0; i < NSLOTS; i++)
	if (p->slot[i].state == 1 && (!c || p->slot[i].l0 < c->l0))
	  c = &p->slot[i];
      if (!c)
	{
	  pthread_cond_wait (&p->work, &p->mu);
	  continue;
	}
      c->state = 2;
      pthread_mutex_unlock (&p->mu);
      make_chunk (p->g, c, &sc);
      pthread_mutex_lock (&p->mu);
      c->state = 3;
      pthread_cond_broadcast (&p->done);
    }
  pthread_mutex_unlock (&p->mu);
  free (sc.a);
  free (sc.zr);
  free (sc.zi);
  return NULL;
}

/* Print usage for PROG.  */
static void
usage (const char *prog)
{
  fprintf (stderr,
	   "Usage: %s [-C CONFIG] [options]\n"
	   "  PAL system I transmitter.  Settings come from CONFIG"
	   " (tv/pal.conf in the\n"
	   "  top directory if not given), the options override them.\n"
	   "  -C FILE   config file\n"
	   "  -c CHAN   UHF 21..69, E2..E12 or e.g. 199.25MHz (CHANNEL)\n"
	   "  -g GAIN   level into the DAC, 1 = full scale (TX_GAIN)\n"
	   "  -a DB     audio gain in dB, -40 to 40, or auto to keep the sound"
	   " at an\n"
	   "            even level (AUDIO_GAIN_DB)\n"
	   "  -p PPM    crystal error, + = adapter clock fast"
	   " (CRYSTAL_PPM)\n"
	   "  -s SRC    bars, screen, file:PATH, url:URL or list:FILE"
	   " (SOURCE)\n"
	   "  -P MODE   pal or mono (COLOUR)\n"
	   "  -N 0|1    NICAM stereo off or on (NICAM)\n"
	   "  -B 0|1|link  put back what the line blank takes out of the"
	   " NICAM band\n"
	   "            (LINE_BLANK_FIX)\n"
	   "  -L MS     write-ahead of the scan in ms (TX_LEAD_MS)\n"
	   "  -d IDX    adapter index (TX_DEVICE)\n"
	   "  -R PRIO   SCHED_FIFO priority, 0 = normal (RT_PRIO_TX)\n"
	   "  -H HTOT   use this line length in pixels (a multiple of 8)\n"
	   "  -j N      worker threads (default 3)\n"
	   "  -8        load the palette with 8-bit values over MMIO and use"
	   " all\n"
	   "            256 DAC levels (falls back to 64 if that doesn't"
	   " take)\n"
	   "  -l ADDR   studio only: send the signal to the transmitter at"
	   " tcp:HOST:PORT,\n"
	   "            planned for the raster and clock that one has\n"
	   "  -x        teletext on whatever TELETEXT says: lines 7-22 and"
	   " 320-335,\n"
	   "            a placeholder page 100 with a running clock, and date"
	   " and time\n"
	   "            in packet 8/30\n"
	   "  -k        print the frequency plan and stop\n"
	   "  -T FILE   offline: DAC samples to FILE (blanking as 0), with"
	   " FILE.json\n"
	   "            and FILE.ref.s16 (the 32 kHz audio that went in)\n"
	   "  -t SEC    seconds of signal with -T (default 2)\n", prog);
}

/* Option OPT if given, else KEY from config C.  */
static const char *
setting (const struct conf *c, const char *opt, const char *key)
{
  return opt ? opt : conf_get (c, key);
}

/* Write the plan and settings of an offline run to PATH.json.  */
static void
write_json (const char *path, const struct plan *pl, const char *chan,
	    const char *colour, int nicam, const char *src, int shaping,
	    const char *ref, int dac8, const char *audio)
{
  char p[4200];
  snprintf (p, sizeof (p), "%s.json", path);
  FILE *f = fopen (p, "w");
  if (!f)
    return;
  fprintf (f, "{\n  \"fs_hz\": %.6f,\n  \"fs_nominal_hz\": %.1f,\n"
	   "  \"htot\": %u,\n  \"hact\": %u,\n  \"vtot\": %u,\n"
	   "  \"vact\": %u,\n  \"vision_if_hz\": %.3f,\n"
	   "  \"inverted\": %s,\n  \"image_k\": %d,\n"
	   "  \"rf_vision_hz\": %.1f,\n  \"channel\": \"%s\",\n"
	   "  \"colour\": \"%s\",\n  \"nicam\": %s,\n  \"video\": \"%s\",\n"
	   "  \"noise_shaping\": %s,\n  \"dac_levels\": %d,\n"
	   "  \"blank_level\": %u,\n"
	   "  \"ref_audio\": \"%s\",\n  \"audio_gain_db\": \"%s\"\n}\n",
	   pl->fs, pl->fs_nom, pl->htot, pl->hact, pl->vtot, pl->vact,
	   pl->if_vision, pl->inverted ? "true" : "false", pl->k, pl->rf,
	   chan, colour, nicam ? "true" : "false", src,
	   shaping ? "true" : "false", dac8 ? 256 : 64, pl->blank_level,
	   ref, audio);
  fclose (f);
}

/* Plan the channel from the options and config, then transmit.  */
int
main (int argc, char **argv)
{
  static struct conf conf;
  static struct gen gen;
  static struct source src;
  static struct pool pool;
  const char *conf_file = NULL, *opt_c = NULL, *opt_g = NULL, *opt_a = NULL;
  const char *opt_p = NULL, *opt_s = NULL, *opt_P = NULL, *opt_N = NULL;
  const char *opt_B = NULL;
  const char *opt_L = NULL, *opt_d = NULL, *opt_R = NULL;
  const char *sim_out = NULL, *opt_l = NULL;
  int link_fd = -1, teletext = 0;
  uint64_t link_bytes = 0;
  double sim_s = 2.0;
  int htot_force = 0, nworkers = 3, check = 0, dac8 = 0, opt;

  while ((opt =
	  getopt (argc, argv, "C:c:g:a:p:s:P:N:L:d:R:H:j:k8T:t:l:B:xh")) != -1)
    switch (opt)
      {
      case 'C':
	conf_file = optarg;
	break;
      case 'l':
	opt_l = optarg;
	break;
      case 'x':
	teletext = 1;
	break;
      case 'c':
	opt_c = optarg;
	break;
      case 'g':
	opt_g = optarg;
	break;
      case 'a':
	opt_a = optarg;
	break;
      case 'p':
	opt_p = optarg;
	break;
      case 's':
	opt_s = optarg;
	break;
      case 'P':
	opt_P = optarg;
	break;
      case 'N':
	opt_N = optarg;
	break;
      case 'B':
	opt_B = optarg;
	break;
      case 'L':
	opt_L = optarg;
	break;
      case 'd':
	opt_d = optarg;
	break;
      case 'R':
	opt_R = optarg;
	break;
      case 'H':
	htot_force = atoi (optarg);
	break;
      case 'j':
	nworkers = atoi (optarg);
	break;
      case 'k':
	check = 1;
	break;
      case '8':
	dac8 = 1;
	break;
      case 'T':
	sim_out = optarg;
	break;
      case 't':
	sim_s = strtod (optarg, NULL);
	break;
      default:
	usage (argv[0]);
	return opt == 'h' ? 0 : 2;
      }
  if (optind < argc || nworkers < 1 || nworkers > 16 || sim_s <= 0.0)
    {
      usage (argv[0]);
      return 2;
    }
  if (pal_conf_load (&conf, conf_file) < 0)
    return 2;

  const char *chan = setting (&conf, opt_c, "CHANNEL");
  const char *colour = setting (&conf, opt_P, "COLOUR");
  const char *srcname = setting (&conf, opt_s, "SOURCE");
  int nicam = atoi (setting (&conf, opt_N, "NICAM"));
  const char *fixs = setting (&conf, opt_B, "LINE_BLANK_FIX");
  int fix = strcmp (fixs, "link") == 0 ? opt_l != NULL : atoi (fixs);
  if (atoi (conf_get (&conf, "TELETEXT")))
    teletext = 1;
  double rf = pal_channel_hz (chan);
  double gain = strtod (setting (&conf, opt_g, "TX_GAIN"), NULL);
  double ppm = strtod (setting (&conf, opt_p, "CRYSTAL_PPM"), NULL);
  double lead_s = strtod (setting (&conf, opt_L, "TX_LEAD_MS"), NULL) * 1e-3;
  uint32_t dev_idx = (uint32_t) atoi (setting (&conf, opt_d, "TX_DEVICE"));
  int rt_prio = atoi (setting (&conf, opt_R, "RT_PRIO_TX"));
  if (!rf || (strcmp (colour, "pal") && strcmp (colour, "mono"))
      || (nicam != 0 && nicam != 1) || !(gain > 0.0)
      || !pal_source_ok (srcname))
    {
      fprintf (stderr, "bad -c, -P, -N, -g or -s\n");
      return 2;
    }
  const char *audio = setting (&conf, opt_a, "AUDIO_GAIN_DB");
  if (!pal_audio_ok (audio))
    {
      fprintf (stderr, "bad -a: auto, or a gain of -40 to 40 dB\n");
      return 2;
    }
  /* The bars' tones stay at their line-up level.  */
  int auto_on = strcmp (audio, "auto") == 0;
  int agc = auto_on && strcmp (srcname, "bars") != 0;
  double audio_db = auto_on ? 0.0 : strtod (audio, NULL);
  char audio_desc[32], sound[96];
  if (agc)
    {
      strcpy (audio_desc, "auto");
      snprintf (sound, sizeof (sound), "automatic gain to -20 dBFS rms"
		" (-10 to +15 dB), limiter at -1 dBFS");
    }
  else
    {
      snprintf (audio_desc, sizeof (audio_desc), "%+.1f", audio_db);
      snprintf (sound, sizeof (sound), "%+.1f dB%s", audio_db,
		auto_on ? ": the bars' line-up tones" : "");
    }

  struct plan pl;
  g_link_mode = opt_l != NULL;
  if (opt_l ? plan_link_open (opt_l, rf, &pl, &link_fd, &dac8) < 0
      : plan_channel (rf, ppm, htot_force, &pl) < 0)
    {
      fprintf (stderr, "No line length puts %s (%.2f MHz) in one Nyquist"
	       " zone clear of the edges\n", chan, rf / 1e6);
      return 1;
    }
  fprintf (stderr,
	   "=== BigUSBDAC PAL system I ===\n"
	   "  Config  : %s\n"
	   "  Channel : %s, vision %.4f MHz, sound %.4f, NICAM %.4f%s\n",
	   conf.path, chan, rf / 1e6, (rf + 6e6) / 1e6, (rf + 6.552e6) / 1e6,
	   nicam ? "" : " (off)");
  if (opt_l)
    fprintf (stderr, "  DAC     : %.6f MHz, the transmitter's (%+.1f ppm from"
	     " %u x 15625 Hz)\n", pl.fs / 1e6,
	     (pl.fs / pl.fs_nom - 1.0) * 1e6, pl.htot);
  else
    fprintf (stderr, "  DAC     : %.6f MHz (PLL %+.1f ppm from %u x 15625 Hz,"
	     " crystal %+.1f ppm)\n", pl.fs / 1e6,
	     (pl.pll.pixel_hz / pl.fs_nom - 1.0) * 1e6, pl.htot, ppm);
  fprintf (stderr,
	   "  Raster  : %ux%u active of %ux%u, one VGA line per PAL line\n"
	   "  Image   : %s%d x fs %s IF, vision at %.4f MHz in the DAC"
	   " output\n"
	   "            sinc %.1f dB, %.2f MHz clear of k fs, %.2f of"
	   " fs/2\n"
	   "  Picture : %s, %s\n"
	   "  Sound   : %s\n",
	   pl.hact, pl.vact, pl.htot, pl.vtot, "", pl.k,
	   pl.inverted ? "-" : "+", pl.if_vision / 1e6, pl.level_db,
	   pl.margin_dc / 1e6, pl.margin_half / 1e6,
	   strcmp (colour, "pal") == 0 ? "PAL colour" : "black and white",
	   srcname, sound);
  if (check)
    return 0;

  signal (SIGINT, on_sig);
  signal (SIGTERM, on_sig);
  signal (SIGPIPE, SIG_IGN);
  lut_init ();
  design_lowpass (yf, YF_TAPS, 5.5e6 / BB_HZ, 6.0);
  design_lowpass (cf, CF_TAPS, 1.25e6 / BB_HZ, 6.0);

  if (link_fd >= 0 && rt_prio > 0)
    {
      /* In studio mode the source's readers get the priority too.  */
      struct sched_param sp = { .sched_priority = rt_prio };
      if (sched_setscheduler (0, SCHED_FIFO, &sp) != 0)
	fprintf (stderr, "warning: SCHED_FIFO %d unavailable\n", rt_prio);
    }
  int started = source_init (&src, srcname,
			     atoi (conf_get (&conf, "SOURCE_LOOP"))) == 0;
  if (!started || source_prime (&src, 0.3) < 0)
    {
      fprintf (stderr, "No picture from %s\n", srcname);
      if (started)
	source_stop (&src);
      return 1;
    }

  FILE *sim_fp = NULL;
  char refpath[4200] = "";
  bigusbdac_dev_t *dev = NULL;
  if (sim_out)
    {
      snprintf (refpath, sizeof (refpath), "%s.ref.s16", sim_out);
      sim_fp = fopen (sim_out, "wb");
      if (!sim_fp)
	{
	  perror ("fopen");
	  source_stop (&src);
	  return 1;
	}
      write_json (sim_out, &pl, chan, colour, nicam, srcname,
		  atoi (conf_get (&conf, "NOISE_SHAPING")), refpath, dac8,
		  audio_desc);
    }
  else
    {
      /* Over a link the transmitter has the DAC.  */
      if (link_fd >= 0)
	goto link_ready;
      if (bigusbdac_open_index (&dev, dev_idx) < 0)
	{
	  fprintf (stderr, "Failed to open BigUSBDAC %u\n", dev_idx);
	  source_stop (&src);
	  return 1;
	}
      int rc = bigusbdac_ring_configure (dev, BIGUSBDAC_MODE_STREAM_8BPP,
					 pl.pll.pixel_hz, pl.hact, pl.vact,
					 RING_VBL, RING_HBL, 0);
      struct bigusbdac_hw_info hi;
      bigusbdac_get_info (dev, &hi);
      if (rc < 0 || hi.hactive != pl.hact || hi.htotal != pl.htot
	  || hi.vactive != pl.vact || hi.vtotal != pl.vtot)
	{
	  fprintf (stderr, "Ring not as planned: %ux%u of %ux%u (%s)\n",
		   hi.hactive, hi.vactive, hi.htotal, hi.vtotal,
		   rc < 0 ? strerror (-rc) : "geometry");
	  bigusbdac_stop (dev);
	  bigusbdac_close (dev);
	  source_stop (&src);
	  return 1;
	}
      if (dac8)
	{
	  uint8_t id[256];
	  for (int i = 0; i < 256; i++)
	    id[i] = (uint8_t) i;
	  int pr = bigusbdac_set_clut_rgb8 (dev, id, id, id);
	  if (pr < 0)
	    {
	      fprintf (stderr, "8-bit palette didn't take (%s), staying with"
		       " 64 levels\n", strerror (-pr));
	      dac8 = 0;
	      bigusbdac_set_clut_linear (dev, 1.0, 1.0, 1.0);
	    }
	  else
	    fprintf (stderr, "8-bit palette loaded over MMIO, 256 levels\n");
	}
      if (rt_prio > 0)
	{
	  struct sched_param sp = { .sched_priority = rt_prio };
	  if (sched_setscheduler (0, SCHED_FIFO, &sp) != 0)
	    fprintf (stderr, "warning: SCHED_FIFO %d unavailable\n", rt_prio);
	}
    }

link_ready:
  if (gen_init (&gen, &conf, &pl, &src, gain, colour, nicam, dac8, fix,
		agc, audio_db) < 0)
    {
      fprintf (stderr, "out of memory\n");
      return 1;
    }
  if (teletext)
    ttx_init (&gen.tt);
  if (sim_fp)
    gen.ref = fopen (refpath, "wb");

  pool.g = &gen;
  pthread_mutex_init (&pool.mu, NULL);
  pthread_cond_init (&pool.work, NULL);
  pthread_cond_init (&pool.done, NULL);
  for (int i = 0; i < NSLOTS; i++)
    if (!(pool.slot[i].out = malloc ((size_t) pl.hact * CHUNK_LINES)))
      return 1;
  pthread_t th[16];
  for (int i = 0; i < nworkers; i++)
    pthread_create (&th[i], NULL, worker, &pool);

  uint64_t sim_lines = (uint64_t) llround (sim_s * LINE_HZ);
  uint64_t fill = 0, wr = 0, clips = 0, overmod = 0, written = 0;
  uint8_t *zeros = malloc (pl.htot);
  if (zeros)
    memset (zeros, (int) pl.blank_level, pl.htot);
  struct timespec cpu0, t0, tlast;
  clock_gettime (CLOCK_PROCESS_CPUTIME_ID, &cpu0);
  clock_gettime (CLOCK_MONOTONIC, &t0);
  tlast = t0;
  int err = 0;
  fprintf (stderr, "%s\n", sim_fp ? "Offline run" : "On air");

  while (!g_stop && !err)
    {
      /* Fill free slots; line state is made here, in order, a line ahead.  */
      while (fill - wr < NSLOTS && (!sim_fp || fill * CHUNK_LINES < sim_lines))
	{
	  while (gen.lines <= (fill + 1) * CHUNK_LINES)
	    meta_next (&gen);
	  pthread_mutex_lock (&pool.mu);
	  struct chunk *c = &pool.slot[fill % NSLOTS];
	  c->l0 = fill * CHUNK_LINES;
	  c->state = 1;
	  pthread_cond_broadcast (&pool.work);
	  pthread_mutex_unlock (&pool.mu);
	  fill++;
	}
      if (wr == fill)
	break;
      /* Wait for the oldest chunk and send it on.  */
      struct chunk *c = &pool.slot[wr % NSLOTS];
      pthread_mutex_lock (&pool.mu);
      while (c->state != 3)
	pthread_cond_wait (&pool.done, &pool.mu);
      pthread_mutex_unlock (&pool.mu);
      clips += c->clips;
      overmod += c->overmod;

      if (sim_fp)
	{
	  uint32_t at = 0;
	  for (int l = 0; l < CHUNK_LINES; l++)
	    {
	      uint64_t n = c->l0 + (uint64_t) l;
	      if (n % pl.vtot >= pl.vact)
		fwrite (zeros, 1, pl.htot, sim_fp);
	      else
		{
		  fwrite (c->out + at, 1, pl.hact, sim_fp);
		  fwrite (zeros, 1, pl.htot - pl.hact, sim_fp);
		  at += pl.hact;
		}
	    }
	}
      else if (link_fd >= 0)
	{
	  int gone;
	  if (c->nout && link_send (link_fd, c->out, c->nout, &gone) < 0
	      && gone)
	    {
	      fprintf (stderr, "\nThe transmitter has closed the link or"
		       " taken nothing for %d s\n", LINK_IDLE_S);
	      err = 1;
	    }
	  link_bytes += c->nout;
	}
      else if (c->nout)
	{
	  double lead_now = 0.0;
	  int rc = bigusbdac_ring_write (dev, c->out, c->nout, lead_s,
					 &lead_now);
	  if (rc < 0)
	    {
	      fprintf (stderr, "\nring write error: %s\n", strerror (-rc));
	      err = 1;
	    }
	}
      written += c->nout;
      pthread_mutex_lock (&pool.mu);
      c->state = 0;
      pthread_mutex_unlock (&pool.mu);
      wr++;
      if (gen.ended)
	{
	  fprintf (stderr, "\nSource ended\n");
	  break;
	}

      /* A status line once a second.  */
      struct timespec now;
      clock_gettime (CLOCK_MONOTONIC, &now);
      if (!sim_fp && link_fd >= 0 && now.tv_sec != tlast.tv_sec)
	{
	  double dt = (double) (now.tv_sec - tlast.tv_sec);
	  tlast = now;
	  fprintf (stderr, "\r[PAL %s %.3f MHz -> %s] %.0f s  %.1f MB/s"
		   "  frames_repeated=%" PRIu64 "  audio_pads=%" PRIu64
		   "  clips=%" PRIu64 "  audio=%+.1f dB%s   ", chan, rf / 1e6,
		   opt_l, (double) (now.tv_sec - t0.tv_sec),
		   link_bytes / dt / 1e6, src.repeats, src.pads, clips,
		   20.0 * log10 (gen.agc_on ? gen.agc.gain : gen.gain),
		   gen.agc_on ? " auto" : "");
	  fflush (stderr);
	  link_bytes = 0;
	}
      else if (!sim_fp && now.tv_sec != tlast.tv_sec)
	{
	  tlast = now;
	  double min_lead = 0, per = 0;
	  uint64_t rs = 0;
	  bigusbdac_ring_stats (dev, &min_lead, &rs, &per);
	  fprintf (stderr, "\r[PAL %s %.3f MHz] %.0f s  lead_min=%+.1f ms"
		   "  resyncs=%" PRIu64 "  underflows=%u  frames_repeated=%"
		   PRIu64 "  audio_pads=%" PRIu64 "  clips=%" PRIu64
		   "  audio=%+.1f dB%s   ",
		   chan, rf / 1e6, (double) (now.tv_sec - t0.tv_sec),
		   min_lead * 1e3, rs, bigusbdac_get_underflows (dev),
		   src.repeats, src.pads, clips,
		   20.0 * log10 (gen.agc_on ? gen.agc.gain : gen.gain),
		   gen.agc_on ? " auto" : "");
	  fflush (stderr);
	}
    }

  pthread_mutex_lock (&pool.mu);
  pool.quit = 1;
  pthread_cond_broadcast (&pool.work);
  pthread_mutex_unlock (&pool.mu);
  for (int i = 0; i < nworkers; i++)
    pthread_join (th[i], NULL);
  g_stop = 1;
  source_stop (&src);

  double px = (double) pl.hact * (double) wr * CHUNK_LINES;
  fprintf (stderr, "\nDAC samples clipped: %.4f %%, picture overshoots"
	   " limited: %" PRIu64 ", FM deviation clipped: %" PRIu64
	   ", NICAM samples clipped: %" PRIu64 "\n",
	   px > 0 ? 100.0 * (double) clips / px : 0.0, overmod,
	   gen.fm_clips, gen.nc.clipped);
  if (sim_fp)
    {
      fclose (sim_fp);
      if (gen.ref)
	fclose (gen.ref);
      struct timespec cpu1;
      clock_gettime (CLOCK_PROCESS_CPUTIME_ID, &cpu1);
      double cpu = (double) (cpu1.tv_sec - cpu0.tv_sec)
	+ 1e-9 * (double) (cpu1.tv_nsec - cpu0.tv_nsec);
      double sig = (double) wr * CHUNK_LINES / LINE_HZ;
      fprintf (stderr, "Offline: %.2f s of signal in %.2f s CPU = %.0f %%"
	       " of one core (%d workers)\n", sig, cpu, 100.0 * cpu / sig,
	       nworkers);
    }
  else
    {
      fprintf (stderr, "Stopping PAL transmitter...\n");
      if (link_fd >= 0)
	{
	  close (link_fd);
	  return err;
	}
      bigusbdac_stop (dev);
      bigusbdac_close (dev);
    }
  (void) written;
  return err;
}
