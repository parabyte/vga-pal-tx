/* sstv_encode.c -- a picture as SSTV tones for bin/sstv_tx.  */

#define _GNU_SOURCE
#include <ctype.h>
#include <errno.h>
#include <getopt.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/wait.h>
#include <unistd.h>

#define FREQ_VIS_BIT1   1100.0
#define FREQ_SYNC       1200.0
#define FREQ_VIS_BIT0   1300.0
#define FREQ_BLACK      1500.0
#define FREQ_VIS_START  1900.0
#define FREQ_WHITE      2300.0
#define FREQ_RANGE      (FREQ_WHITE - FREQ_BLACK)
#define FREQ_FSKID_BIT1 1900.0
#define FREQ_FSKID_BIT0 2100.0

#define MSEC_VIS_START  300.0
#define MSEC_VIS_SYNC   10.0
#define MSEC_VIS_BIT    30.0
#define MSEC_FSKID_BIT  22.0

#define WAV_RATE        48000

enum mode_kind
{
  KIND_GRAY,
  KIND_MARTIN,
  KIND_PASOKON,
  KIND_SCOTTIE,
  KIND_WRAASE180,
  KIND_WRAASE120,
  KIND_ROBOT36,
  KIND_PD
};

struct sstv_mode
{
  const char *name;
  enum mode_kind kind;
  int vis;
  int width;
  int height;
  double sync;			/* sync pulse, ms */
  double scan;			/* channel scan (or PD pixel), ms */
  double gap;			/* porch or inter-channel gap, ms */
};

/* Modes ordered by 7-bit VIS code.  */
static const struct sstv_mode modes[] = {
  {"Robot8BW", KIND_GRAY, 0x02, 160, 120, 7.0, 59.90, 0.0},
  {"Robot36", KIND_ROBOT36, 0x08, 320, 240, 9.0, 88.0, 44.0},
  {"Robot24BW", KIND_GRAY, 0x0a, 320, 240, 7.0, 93.0, 0.0},
  {"MartinM2", KIND_MARTIN, 0x28, 160, 256, 4.862, 73.216, 0.572},
  {"MartinM1", KIND_MARTIN, 0x2c, 320, 256, 4.862, 146.432, 0.572},
  {"WraaseSC2180", KIND_WRAASE180, 0x37, 320, 256, 5.5225, 235.0, 0.5},
  {"ScottieS2", KIND_SCOTTIE, 0x38, 320, 256, 9.0, 88.064 - 1.5, 1.5},
  {"ScottieS1", KIND_SCOTTIE, 0x3c, 320, 256, 9.0, 138.24 - 1.5, 1.5},
  {"WraaseSC2120", KIND_WRAASE120, 0x3f, 320, 256, 5.5225, 156.0, 0.5},
  {"ScottieDX", KIND_SCOTTIE, 0x4c, 320, 256, 9.0, 345.6 - 1.5, 1.5},
  {"PD290", KIND_PD, 0x5e, 800, 616, 20.0, 0.286, 2.08},
  {"PD120", KIND_PD, 0x5f, 640, 496, 20.0, 0.190, 2.08},
  {"PD180", KIND_PD, 0x60, 640, 496, 20.0, 0.286, 2.08},
  {"PD240", KIND_PD, 0x61, 640, 496, 20.0, 0.382, 2.08},
  {"PD160", KIND_PD, 0x62, 512, 400, 20.0, 0.382, 2.08},
  {"PD90", KIND_PD, 0x63, 320, 256, 20.0, 0.532, 2.08},
  {"PasokonP3", KIND_PASOKON, 0x71, 640, 496,
   25.0 * (1000.0 / 4800.0), 640.0 * (1000.0 / 4800.0),
   5.0 * (1000.0 / 4800.0)},
  {"PasokonP5", KIND_PASOKON, 0x72, 640, 496,
   25.0 * (1000.0 / 3200.0), 640.0 * (1000.0 / 3200.0),
   5.0 * (1000.0 / 3200.0)},
  {"PasokonP7", KIND_PASOKON, 0x73, 640, 496,
   25.0 * (1000.0 / 2400.0), 640.0 * (1000.0 / 2400.0),
   5.0 * (1000.0 / 2400.0)}
};

#define N_MODES (sizeof (modes) / sizeof (modes[0]))

struct tones
{
  double *v;			/* (Hz, ms) pairs */
  size_t n;			/* pair count */
  size_t cap;			/* pair capacity */
};

/* Append one (HZ, MS) tone pair to T; 0 or -1 on out-of-memory.  */
static int
tone_put (struct tones *t, double hz, double ms)
{
  if (t->n == t->cap)
    {
      size_t cap = t->cap ? 2 * t->cap : (1U << 16);
      double *w = realloc (t->v, 2 * cap * sizeof (*w));

      if (!w)
	return -1;
      t->v = w;
      t->cap = cap;
    }
  t->v[2 * t->n] = hz;
  t->v[2 * t->n + 1] = ms;
  t->n++;
  return 0;
}

/* Tone frequency in Hz for pixel level V in 0..255.  */
static double
byte_to_freq (double v)
{
  return FREQ_BLACK + FREQ_RANGE * v / 255.0;
}

/* Clamp X to 0..255.  */
static uint8_t
clamp_u8 (int x)
{
  return x < 0 ? 0 : x > 255 ? 255 : (uint8_t) x;
}

/* Portable arithmetic right shift of X by 16 bits.  */
static int
asr16 (int x)
{
  return ((x + (1 << 24)) >> 16) - 256;
}

/* BT.601 luma of RGB pixel P.  */
static uint8_t
rgb_gray (const uint8_t *p)
{
  return clamp_u8 (asr16 (19595 * p[0] + 38470 * p[1] + 7471 * p[2]
			  + 0x8000));
}

/* Full-range BT.601 YCbCr of RGB pixel P.  */
static void
rgb_ycbcr (const uint8_t *p, uint8_t *y, uint8_t *cb, uint8_t *cr)
{
  int r = p[0], g = p[1], b = p[2];

  *y = clamp_u8 (asr16 (19595 * r + 38470 * g + 7471 * b));
  *cb = clamp_u8 (asr16 (-11056 * r - 21712 * g + 32768 * b) + 128);
  *cr = clamp_u8 (asr16 (32768 * r - 27440 * g - 5328 * b) + 128);
}

/* Find mode NAME (case-insensitive), or NULL.  */
static const struct sstv_mode *
find_mode (const char *name)
{
  for (size_t i = 0; i < N_MODES; i++)
    if (strcasecmp (modes[i].name, name) == 0)
      return &modes[i];
  return NULL;
}

/* Append W pixels of channel CH (0..2) from RGB row ROW to T.  */
static int
put_rgb_row (struct tones *t, const uint8_t *row, int w, int ch, double px_ms)
{
  for (int x = 0; x < w; x++)
    if (tone_put (t, byte_to_freq (row[3 * x + ch]), px_ms) < 0)
      return -1;
  return 0;
}

/* Encode W x H RGB24 image RGB in mode M, with optional VOX and FSK ID
   CALL, into T.  0 or -1.  */
static int
encode_mode (const struct sstv_mode *m, const uint8_t *rgb, int vox,
	     const char *call, struct tones *t)
{
  static const double vox_hz[8] = {
    1900.0, 1500.0, 1900.0, 1500.0, 2300.0, 1500.0, 2300.0, 1500.0
  };
  static const int gbr[3] = { 1, 2, 0 };
  static const int rgb_ord[3] = { 0, 1, 2 };
  int w = m->width, h = m->height;

  if (vox)
    for (int i = 0; i < 8; i++)
      if (tone_put (t, vox_hz[i], 100.0) < 0)
	return -1;

  /* Calibration header and 7-bit VIS code with even parity.  */
  if (tone_put (t, FREQ_VIS_START, MSEC_VIS_START) < 0
      || tone_put (t, FREQ_SYNC, MSEC_VIS_SYNC) < 0
      || tone_put (t, FREQ_VIS_START, MSEC_VIS_START) < 0
      || tone_put (t, FREQ_SYNC, MSEC_VIS_BIT) < 0)
    return -1;

  int vis = m->vis & 0x7f, ones = 0;
  for (int b = 0; b < 7; b++)
    {
      int bit = (vis >> b) & 1;

      ones += bit;
      if (tone_put (t, bit ? FREQ_VIS_BIT1 : FREQ_VIS_BIT0, MSEC_VIS_BIT) < 0)
	return -1;
    }
  if (tone_put (t, (ones & 1) ? FREQ_VIS_BIT1 : FREQ_VIS_BIT0,
		MSEC_VIS_BIT) < 0
      || tone_put (t, FREQ_SYNC, MSEC_VIS_BIT) < 0)
    return -1;

  /* Scanlines.  */
  if (m->kind == KIND_GRAY)
    {
      double px = m->scan / w;

      for (int y = 0; y < h; y++)
	{
	  const uint8_t *row = rgb + (size_t) y * w * 3;

	  if (tone_put (t, FREQ_SYNC, m->sync) < 0)
	    return -1;
	  for (int x = 0; x < w; x++)
	    if (tone_put (t, byte_to_freq (rgb_gray (row + 3 * x)), px) < 0)
	      return -1;
	}
    }
  else if (m->kind == KIND_MARTIN || m->kind == KIND_PASOKON)
    {
      const int *ord = m->kind == KIND_MARTIN ? gbr : rgb_ord;
      double px = m->scan / w;

      for (int y = 0; y < h; y++)
	{
	  const uint8_t *row = rgb + (size_t) y * w * 3;

	  if (tone_put (t, FREQ_SYNC, m->sync) < 0
	      || tone_put (t, FREQ_BLACK, m->gap) < 0)
	    return -1;
	  for (int c = 0; c < 3; c++)
	    if (put_rgb_row (t, row, w, ord[c], px) < 0
		|| tone_put (t, FREQ_BLACK, m->gap) < 0)
	      return -1;
	}
    }
  else if (m->kind == KIND_SCOTTIE)
    {
      double px = m->scan / w;

      for (int y = 0; y < h; y++)
	{
	  const uint8_t *row = rgb + (size_t) y * w * 3;

	  for (int c = 0; c < 3; c++)
	    {
	      if (c == 2 && tone_put (t, FREQ_SYNC, m->sync) < 0)
		return -1;
	      if (tone_put (t, FREQ_BLACK, m->gap) < 0
		  || put_rgb_row (t, row, w, gbr[c], px) < 0
		  || tone_put (t, FREQ_BLACK, m->gap) < 0)
		return -1;
	    }
	}
    }
  else if (m->kind == KIND_WRAASE180 || m->kind == KIND_WRAASE120)
    {
      double px = m->scan / w;

      for (int y = 0; y < h; y++)
	{
	  const uint8_t *row = rgb + (size_t) y * w * 3;

	  if (tone_put (t, FREQ_SYNC, m->sync) < 0
	      || tone_put (t, FREQ_BLACK, m->gap) < 0)
	    return -1;
	  for (int c = 0; c < 3; c++)
	    {
	      if (m->kind == KIND_WRAASE120
		  && tone_put (t, FREQ_BLACK, m->gap) < 0)
		return -1;
	      if (put_rgb_row (t, row, w, rgb_ord[c], px) < 0)
		return -1;
	    }
	}
    }
  else if (m->kind == KIND_ROBOT36)
    {
      double y_px = m->scan / w, c_px = m->gap / w;

      for (int y = 0; y < h; y++)
	{
	  const uint8_t *row = rgb + (size_t) y * w * 3;
	  int odd = y & 1;

	  if (tone_put (t, FREQ_SYNC, m->sync) < 0
	      || tone_put (t, FREQ_BLACK, 3.0) < 0)
	    return -1;
	  for (int x = 0; x < w; x++)
	    {
	      uint8_t yv, cb, cr;

	      rgb_ycbcr (row + 3 * x, &yv, &cb, &cr);
	      if (tone_put (t, byte_to_freq (yv), y_px) < 0)
		return -1;
	    }
	  if (tone_put (t, odd ? FREQ_WHITE : FREQ_BLACK, 4.5) < 0
	      || tone_put (t, FREQ_VIS_START, 1.5) < 0)
	    return -1;
	  for (int x = 0; x < w; x++)
	    {
	      uint8_t yv, cb, cr;

	      rgb_ycbcr (row + 3 * x, &yv, &cb, &cr);
	      if (tone_put (t, byte_to_freq (odd ? cb : cr), c_px) < 0)
		return -1;
	    }
	}
    }
  else if (m->kind == KIND_PD)
    {
      double px = m->scan;

      for (int y = 0; y + 1 < h; y += 2)
	{
	  const uint8_t *r0 = rgb + (size_t) y * w * 3;
	  const uint8_t *r1 = r0 + (size_t) w * 3;

	  if (tone_put (t, FREQ_SYNC, m->sync) < 0
	      || tone_put (t, FREQ_BLACK, m->gap) < 0)
	    return -1;
	  for (int x = 0; x < w; x++)
	    {
	      uint8_t y0, cb0, cr0;

	      rgb_ycbcr (r0 + 3 * x, &y0, &cb0, &cr0);
	      if (tone_put (t, byte_to_freq (y0), px) < 0)
		return -1;
	    }
	  for (int x = 0; x < w; x++)
	    {
	      uint8_t y0, cb0, cr0, y1, cb1, cr1;

	      rgb_ycbcr (r0 + 3 * x, &y0, &cb0, &cr0);
	      rgb_ycbcr (r1 + 3 * x, &y1, &cb1, &cr1);
	      if (tone_put (t, byte_to_freq (0.5 * (cr0 + cr1)), px) < 0)
		return -1;
	    }
	  for (int x = 0; x < w; x++)
	    {
	      uint8_t y0, cb0, cr0, y1, cb1, cr1;

	      rgb_ycbcr (r0 + 3 * x, &y0, &cb0, &cr0);
	      rgb_ycbcr (r1 + 3 * x, &y1, &cb1, &cr1);
	      if (tone_put (t, byte_to_freq (0.5 * (cb0 + cb1)), px) < 0)
		return -1;
	    }
	  for (int x = 0; x < w; x++)
	    {
	      uint8_t y1, cb1, cr1;

	      rgb_ycbcr (r1 + 3 * x, &y1, &cb1, &cr1);
	      if (tone_put (t, byte_to_freq (y1), px) < 0)
		return -1;
	    }
	}
    }

  /* Optional 6-bit FSK callsign ID.  */
  if (call && *call)
    {
      size_t len = strlen (call);
      uint8_t *fsk = malloc (len + 3);

      if (!fsk)
	return -1;
      fsk[0] = 0x20;
      fsk[1] = 0x2a;
      for (size_t i = 0; i < len; i++)
	{
	  int c = toupper ((unsigned char) call[i]);

	  if (c < 0x20 || c > 0x5f)
	    {
	      fprintf (stderr, "sstv_encode: unsupported FSK ID character"
		       " '%c'\n", call[i]);
	      free (fsk);
	      return -1;
	    }
	  fsk[2 + i] = (uint8_t) (c - 0x20);
	}
      fsk[2 + len] = 0x01;
      for (size_t i = 0; i < len + 3; i++)
	for (int b = 0; b < 6; b++)
	  {
	    int bit = (fsk[i] >> b) & 1;

	    if (tone_put (t, bit ? FREQ_FSKID_BIT1 : FREQ_FSKID_BIT0,
			  MSEC_FSKID_BIT) < 0)
	      {
		free (fsk);
		return -1;
	      }
	  }
      free (fsk);
    }
  return 0;
}

/* Load PATH with ffmpeg, scaled and centre-cropped to W x H RGB24.  */
static int
load_rgb (const char *path, int w, int h, uint8_t *rgb)
{
  char vf[160];
  char *safe = NULL;
  const char *in_arg = path;
  int from_stdin = strcmp (path, "-") == 0;

  if (from_stdin)
    in_arg = "pipe:0";
  else if (path[0] == '-')
    {
      if (asprintf (&safe, "./%s", path) < 0)
	return -1;
      in_arg = safe;
    }

  snprintf (vf, sizeof (vf),
	    "scale=%d:%d:force_original_aspect_ratio=increase"
	    ":flags=lanczos,crop=%d:%d,format=rgb24", w, h, w, h);

  int pfd[2];
  if (pipe (pfd) < 0)
    {
      perror ("pipe");
      free (safe);
      return -1;
    }

  pid_t pid = fork ();
  if (pid < 0)
    {
      perror ("fork");
      close (pfd[0]);
      close (pfd[1]);
      free (safe);
      return -1;
    }
  if (pid == 0)
    {
      const char *argv[16];
      int a = 0;

      close (pfd[0]);
      if (dup2 (pfd[1], STDOUT_FILENO) < 0)
	_exit (127);
      if (pfd[1] != STDOUT_FILENO)
	close (pfd[1]);

      argv[a++] = "ffmpeg";
      argv[a++] = "-hide_banner";
      argv[a++] = "-loglevel";
      argv[a++] = "error";
      if (!from_stdin)
	argv[a++] = "-nostdin";
      argv[a++] = "-i";
      argv[a++] = in_arg;
      argv[a++] = "-vf";
      argv[a++] = vf;
      argv[a++] = "-frames:v";
      argv[a++] = "1";
      argv[a++] = "-f";
      argv[a++] = "rawvideo";
      argv[a++] = "pipe:1";
      argv[a] = NULL;
      execvp ("ffmpeg", (char *const *) argv);
      _exit (127);
    }

  close (pfd[1]);
  free (safe);

  size_t need = (size_t) w * h * 3, got = 0;
  while (got < need)
    {
      ssize_t r = read (pfd[0], rgb + got, need - got);

      if (r < 0 && errno == EINTR)
	continue;
      if (r <= 0)
	break;
      got += (size_t) r;
    }
  close (pfd[0]);

  int status = 0;
  while (waitpid (pid, &status, 0) < 0 && errno == EINTR)
    ;
  if (got != need || !WIFEXITED (status) || WEXITSTATUS (status) != 0)
    {
      fprintf (stderr, "sstv_encode: could not read picture '%s'\n", path);
      return -1;
    }
  return 0;
}

/* Store 16-bit and 32-bit little-endian integers at P.  */
static void
put_le16 (uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t) v;
  p[1] = (uint8_t) (v >> 8);
}

static void
put_le32 (uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t) v;
  p[1] = (uint8_t) (v >> 8);
  p[2] = (uint8_t) (v >> 16);
  p[3] = (uint8_t) (v >> 24);
}

/* Write tone list T as a 48 kHz 16-bit mono WAV file to PATH.  */
static int
write_wav (const char *path, const struct tones *t)
{
  double rem = 0.0;
  uint64_t total = 0;

  for (size_t i = 0; i < t->n; i++)
    {
      rem += (WAV_RATE / 1000.0) * t->v[2 * i + 1];
      uint64_t tx = (uint64_t) rem;

      total += tx;
      rem -= (double) tx;
    }
  if (total * 2 > 0xffffffffULL - 36)
    {
      fprintf (stderr, "sstv_encode: WAV output too large\n");
      return -1;
    }

  FILE *f = fopen (path, "wb");
  if (!f)
    {
      perror (path);
      return -1;
    }

  uint32_t data_bytes = (uint32_t) (total * 2);
  uint8_t hdr[44];
  memcpy (hdr, "RIFF", 4);
  put_le32 (hdr + 4, 36 + data_bytes);
  memcpy (hdr + 8, "WAVEfmt ", 8);
  put_le32 (hdr + 16, 16);
  put_le16 (hdr + 20, 1);
  put_le16 (hdr + 22, 1);
  put_le32 (hdr + 24, WAV_RATE);
  put_le32 (hdr + 28, WAV_RATE * 2);
  put_le16 (hdr + 32, 2);
  put_le16 (hdr + 34, 16);
  memcpy (hdr + 36, "data", 4);
  put_le32 (hdr + 40, data_bytes);
  if (fwrite (hdr, 1, sizeof (hdr), f) != sizeof (hdr))
    {
      perror (path);
      fclose (f);
      return -1;
    }

  uint8_t buf[8192];
  size_t fill = 0;
  double phase = 0.0;
  rem = 0.0;
  for (size_t i = 0; i < t->n; i++)
    {
      double hz = t->v[2 * i];
      double step = 2.0 * M_PI * hz / WAV_RATE;

      rem += (WAV_RATE / 1000.0) * t->v[2 * i + 1];
      uint64_t tx = (uint64_t) rem;
      rem -= (double) tx;
      for (uint64_t k = 0; k < tx; k++)
	{
	  long s = lround (32767.0 * sin (phase + (double) k * step));

	  if (s < -32768)
	    s = -32768;
	  else if (s > 32767)
	    s = 32767;
	  put_le16 (buf + fill, (uint16_t) (int16_t) s);
	  fill += 2;
	  if (fill == sizeof (buf))
	    {
	      if (fwrite (buf, 1, fill, f) != fill)
		{
		  perror (path);
		  fclose (f);
		  return -1;
		}
	      fill = 0;
	    }
	}
      phase = fmod (phase + (double) tx * step, 2.0 * M_PI);
    }
  if ((fill && fwrite (buf, 1, fill, f) != fill) || fclose (f) != 0)
    {
      perror (path);
      return -1;
    }
  return 0;
}

/* Sum of durations in T, in ms.  */
static double
tones_ms (const struct tones *t)
{
  double sum = 0.0;

  for (size_t i = 0; i < t->n; i++)
    sum += t->v[2 * i + 1];
  return sum;
}

/* Print the mode table with each mode's duration.  */
static int
list_modes (void)
{
  struct tones t = { 0 };
  uint8_t *blank = calloc (800 * 616, 3);

  if (!blank)
    return 1;
  for (size_t i = 0; i < N_MODES; i++)
    {
      const struct sstv_mode *m = &modes[i];

      t.n = 0;
      if (encode_mode (m, blank, 0, NULL, &t) < 0)
	{
	  free (t.v);
	  free (blank);
	  return 1;
	}
      printf ("%-13s %3dx%-3d  VIS %3d  %5.1f s\n",
	      m->name, m->width, m->height, m->vis, tones_ms (&t) / 1e3);
    }
  free (t.v);
  free (blank);
  return 0;
}

static void
usage (const char *prog)
{
  fprintf (stderr,
	   "Usage: %s [options] PICTURE [OUT]\n"
	   "  Encode a picture as SSTV tones: (Hz, ms) pairs of doubles, as\n"
	   "  bin/sstv_tx reads them.  OUT defaults to - (stdout).\n"
	   "  -m, --mode MODE   SSTV mode (default MartinM1)\n"
	   "  -i, --id CALL     callsign sent as FSK ID at the end\n"
	   "  -v, --vox         VOX tones first\n"
	   "  -w, --wav FILE    also write 48 kHz 16-bit audio to WAV\n"
	   "  -l, --list        list the modes\n", prog);
}

int
main (int argc, char **argv)
{
  static const struct option longopts[] = {
    {"mode", required_argument, NULL, 'm'},
    {"id", required_argument, NULL, 'i'},
    {"vox", no_argument, NULL, 'v'},
    {"wav", required_argument, NULL, 'w'},
    {"list", no_argument, NULL, 'l'},
    {"help", no_argument, NULL, 'h'},
    {NULL, 0, NULL, 0}
  };
  const char *mode_name = "MartinM1", *call = NULL, *wav = NULL;
  int vox = 0, do_list = 0, opt;

  while ((opt = getopt_long (argc, argv, "m:i:vw:lh", longopts, NULL)) != -1)
    switch (opt)
      {
      case 'm':
	mode_name = optarg;
	break;
      case 'i':
	call = optarg;
	break;
      case 'v':
	vox = 1;
	break;
      case 'w':
	wav = optarg;
	break;
      case 'l':
	do_list = 1;
	break;
      default:
	usage (argv[0]);
	return opt == 'h' ? 0 : 2;
      }

  if (do_list)
    return list_modes ();

  if (optind >= argc || optind + 2 < argc)
    {
      usage (argv[0]);
      return 2;
    }
  const struct sstv_mode *m = find_mode (mode_name);
  if (!m)
    {
      fprintf (stderr, "sstv_encode: unknown mode '%s' (see --list)\n",
	       mode_name);
      return 2;
    }

  const char *pic_path = argv[optind];
  const char *out_path = optind + 1 < argc ? argv[optind + 1] : "-";
  uint8_t *rgb = malloc ((size_t) m->width * m->height * 3);
  if (!rgb)
    return 1;
  if (load_rgb (pic_path, m->width, m->height, rgb) < 0)
    {
      free (rgb);
      return 1;
    }

  struct tones t = { 0 };
  if (encode_mode (m, rgb, vox, call, &t) < 0)
    {
      free (t.v);
      free (rgb);
      return 1;
    }
  free (rgb);

  if (wav && write_wav (wav, &t) < 0)
    {
      free (t.v);
      return 1;
    }

  fprintf (stderr, "%s: %.1f s\n", m->name, tones_ms (&t) / 1e3);

  FILE *out = strcmp (out_path, "-") == 0 ? stdout : fopen (out_path, "wb");
  if (!out)
    {
      perror (out_path);
      free (t.v);
      return 1;
    }
  size_t bytes = 2 * t.n * sizeof (*t.v);
  int bad = fwrite (t.v, 1, bytes, out) != bytes || fflush (out) != 0;
  if (out != stdout && fclose (out) != 0)
    bad = 1;
  if (bad)
    perror (out_path);
  free (t.v);
  return bad ? 1 : 0;
}
