/* pal_teletext.h -- teletext (system B) for the PAL transmitter: a test
   page with a clock, and packet 8/30 with date and time.  */

#ifndef PAL_TELETEXT_H
#define PAL_TELETEXT_H

#include <libzvbi.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define TTX_FIELD_LINES 16	/* data lines a field */
#define TTX_BLANK 16		/* 8-bit levels for libzvbi */
#define TTX_WHITE 235

struct ttx
{
  int on;
  uint64_t fields;		/* fields started */
  int phase, slot;		/* field of the cycle, packet in it */
  time_t sec_sent;		/* second of the last 8/30 */
  int pending_830;
  vbi_sampling_par sp;
};

/* Page 100, row by row; NULL rows are not sent.  */
static const char *const ttx_rows[24] = {
  NULL,
  "                                        ",
  "  \x0d PAL system I test transmission      ",
  "                                        ",
  "  This page is a placeholder.           ",
  "                                        ",
  "  The clock in the top row runs from    ",
  "  the transmitter's system time, and    ",
  "  packet 8/30 carries date and time     ",
  "  so a TV can set its own clock.        ",
  "                                        ",
  "  Vision   AM, vestigial sideband       ",
  "  Sound    FM +6.0 MHz                  ",
  "           NICAM 728 +6.552 MHz         ",
  "  Colour   PAL 4.43361875 MHz           ",
  "                                        ",
  NULL, NULL, NULL, NULL, NULL, NULL, NULL,
  "  \x03 100  Index                          ",
};

/* 1 if PAL line L carries data, with its index in the field in SLOT.  */
static inline int
ttx_line (int l, int *slot)
{
  if (l >= 7 && l <= 22)
    *slot = l - 7;
  else if (l >= 320 && l <= 335)
    *slot = l - 320;
  else
    return 0;
  return 1;
}

/* Magazine and row address of MAG, ROW into P.  */
static inline void
ttx_mrag (uint8_t *p, int mag, int row)
{
  p[0] = vbi_ham8 ((unsigned) ((mag & 7) | ((row & 1) << 3)));
  p[1] = vbi_ham8 ((unsigned) (row >> 1));
}

/* N characters of S, space padded, with odd parity into P.  */
static inline void
ttx_text (uint8_t *p, const char *s, int n)
{
  for (int i = 0; i < n; i++)
    {
      unsigned c = s && *s ? (unsigned char) *s++ : ' ';
      p[i] = vbi_par8 (c & 0x7f);
    }
}

/* Header of page TENS UNITS, magazine MAG (8 as 0), into P: subcode 0,
   TITLE in 24 characters, and NOW's clock in the last eight.  */
static inline void
ttx_header (uint8_t *p, int mag, int tens, int units, const char *title,
	    time_t now)
{
  char clock[16];
  struct tm tm;
  localtime_r (&now, &tm);
  snprintf (clock, sizeof (clock), "%02d:%02d/%02d", tm.tm_hour, tm.tm_min,
	    tm.tm_sec);
  ttx_mrag (p, mag, 0);
  p[2] = vbi_ham8 ((unsigned) units);
  p[3] = vbi_ham8 ((unsigned) tens);
  p[4] = p[5] = p[6] = p[7] = p[8] = p[9] = vbi_ham8 (0);
  ttx_text (p + 10, title, 24);
  ttx_text (p + 34, clock, 8);
}

/* Packet 8/30 format 1 into P: initial page 100, the local time offset,
   and NOW as MJD and UTC, each digit plus one.  */
static inline void
ttx_830 (uint8_t *p, time_t now)
{
  struct tm utc, loc;
  gmtime_r (&now, &utc);
  localtime_r (&now, &loc);
  long east = loc.tm_gmtoff;
  int half = (int) ((east < 0 ? -east : east) / 1800);
  long mjd = (long) (now / 86400) + 40587;
  ttx_mrag (p, 0, 30);
  /* Format 1; initial page 100, subcode 3F7F; no network ID.  */
  p[2] = vbi_ham8 (0);
  p[3] = vbi_ham8 (0);
  p[4] = vbi_ham8 (0);
  p[5] = vbi_ham8 (0xf);
  p[6] = vbi_ham8 (0x7 | 0x8);
  p[7] = vbi_ham8 (0xf);
  p[8] = vbi_ham8 (0x3);
  p[9] = p[10] = 0;
  p[11] = (uint8_t) (0x81 | (half << 1) | (east < 0 ? 0x40 : 0));
  p[12] = (uint8_t) ((mjd / 10000) % 10 + 1);
  p[13] = (uint8_t) ((((mjd / 1000) % 10 + 1) << 4) | ((mjd / 100) % 10 + 1));
  p[14] = (uint8_t) ((((mjd / 10) % 10 + 1) << 4) | (mjd % 10 + 1));
  p[15] = (uint8_t) (((utc.tm_hour / 10 + 1) << 4) | (utc.tm_hour % 10 + 1));
  p[16] = (uint8_t) (((utc.tm_min / 10 + 1) << 4) | (utc.tm_min % 10 + 1));
  p[17] = (uint8_t) (((utc.tm_sec / 10 + 1) << 4) | (utc.tm_sec % 10 + 1));
  p[18] = p[19] = p[20] = p[21] = 0;
  ttx_text (p + 22, "PAL-TX test", 20);
}

/* Set up T: on, no 8/30 sent yet.  */
static inline void
ttx_init (struct ttx *t)
{
  memset (t, 0, sizeof (*t));
  t->on = 1;
  t->sec_sent = (time_t) -1;
  /* One line at a time, sampled as the transmitter samples video.  */
  t->sp.scanning = 625;
  t->sp.sampling_format = VBI_PIXFMT_YUV420;
  t->sp.sampling_rate = 13500000;
  t->sp.bytes_per_line = 864;
  t->sp.offset = 0;
  t->sp.interlaced = 0;
  t->sp.synchronous = 1;
}

/* Packet P for data line SLOT of a field starting NOW.  Fields carry in
   turn [8/30,] header / rows 1-15 / rows 16-23, then filling headers.  */
static inline void
ttx_next (struct ttx *t, int slot, time_t now, uint8_t p[42])
{
  if (slot == 0)
    {
      t->phase = (int) (t->fields++ % 3);
      t->slot = 0;
      if (t->phase == 0 && now != t->sec_sent)
	t->pending_830 = 1;
    }
  int s = t->slot++;
  if (t->phase == 0)
    {
      if (t->pending_830)
	{
	  t->pending_830 = 0;
	  t->sec_sent = now;
	  ttx_830 (p, now);
	  /* The header comes next.  */
	  t->slot = 0;
	  return;
	}
      if (s == 0)
	{
	  ttx_header (p, 1, 0, 0, " PAL-TX  100  Test page ", now);
	  return;
	}
    }
  else
    {
      int row = t->phase == 1 ? 1 + s : 16 + s;
      if (row <= 23 && (t->phase == 1 ? s < 15 : 1) && ttx_rows[row])
	{
	  ttx_mrag (p, 1, row);
	  ttx_text (p + 2, ttx_rows[row], 40);
	  return;
	}
    }
  ttx_header (p, 0, 0xf, 0xf, " PAL-TX                 ", now);
}

/* Render packet P as PAL line LINE into OUT, 864 samples.  0 or -1.  */
static inline int
ttx_render (struct ttx *t, int line, const uint8_t p[42], uint8_t out[864])
{
  vbi_sliced s;
  memset (&s, 0, sizeof (s));
  s.id = VBI_SLICED_TELETEXT_B;
  s.line = (uint32_t) line;
  memcpy (s.data, p, 42);
  t->sp.start[0] = line < 313 ? line : 0;
  t->sp.count[0] = line < 313 ? 1 : 0;
  t->sp.start[1] = line < 313 ? 0 : line;
  t->sp.count[1] = line < 313 ? 0 : 1;
  return vbi_raw_vbi_image (out, 864, &t->sp, TTX_BLANK, TTX_WHITE, 0, &s, 1)
    ? 0 : -1;
}

#endif /* PAL_TELETEXT_H */
