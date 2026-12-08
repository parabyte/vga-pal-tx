/* pal_nicam.h -- NICAM 728 stereo coder (EN 300 163).  */

#ifndef PAL_NICAM_H
#define PAL_NICAM_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#define NICAM_FRAME_BITS 728
#define NICAM_SAMPLES    32	/* per channel per frame */
#define NICAM_RATE       32000

struct nicam
{
  uint32_t frame;		/* frames sent, for C0 */
  double b0, b1, a1, gain;	/* J.17 filter, input gain */
  double x1[2], y1[2];
  int phase;			/* carrier phase, 0..3 x 90 degrees */
  uint64_t clipped;		/* samples clipped to 14 bits */
};

/* Set up N: J.17, H(s) = (s + 3000) / (s + 3000 sqrt 75), and GAIN, the
   part of 14 bits a full scale sample takes at high frequencies.  */
static inline void
nicam_init (struct nicam *n, double gain)
{
  memset (n, 0, sizeof (*n));
  double k = 2.0 * NICAM_RATE, a = 3000.0, b = 3000.0 * sqrt (75.0);
  n->b0 = (k + a) / (k + b);
  n->b1 = (a - k) / (k + b);
  n->a1 = (b - k) / (k + b);
  n->gain = gain;
}

/* Compand block V to 10 bit words W; return its scale factor.  */
static inline unsigned
nicam_compand (const int v[NICAM_SAMPLES], uint16_t w[NICAM_SAMPLES])
{
  int lo = 0, hi = 0;
  for (int i = 0; i < NICAM_SAMPLES; i++)
    {
      if (v[i] < lo)
	lo = v[i];
      if (v[i] > hi)
	hi = v[i];
    }
  /* The least shift that fits every sample in 10 bits.  */
  int shift = 0;
  while (shift < 4 && (lo < -(512 << shift) || hi > (512 << shift) - 1))
    shift++;
  for (int i = 0; i < NICAM_SAMPLES; i++)
    w[i] = (uint16_t) ((v[i] >> shift) & 0x3ff);

  /* Scale factor R2 R1 R0: by shift, else protection range 7, 6 or 5.  */
  static const unsigned code[5] = { 0, 3, 5, 6, 7 };
  if (shift)
    return code[shift];
  if (lo >= -128 && hi <= 127)
    return 1;
  if (lo >= -256 && hi <= 255)
    return 2;
  return 4;
}

/* Code PCM, 32 stereo samples (L, R interleaved, -1.0 .. 1.0), as OUT,
   728 bits one a byte in the order they are sent.  */
static inline void
nicam_frame (struct nicam *n, const float pcm[2 * NICAM_SAMPLES],
	     uint8_t out[NICAM_FRAME_BITS])
{
  int v[2][NICAM_SAMPLES];
  for (int ch = 0; ch < 2; ch++)
    for (int i = 0; i < NICAM_SAMPLES; i++)
      {
	double x = pcm[2 * i + ch];
	double y = n->b0 * x + n->b1 * n->x1[ch] - n->a1 * n->y1[ch];
	n->x1[ch] = x;
	n->y1[ch] = y;
	long q = lrint (y * n->gain * 8192.0);
	if (q > 8191 || q < -8192)
	  {
	    n->clipped++;
	    q = q > 0 ? 8191 : -8192;
	  }
	v[ch][i] = (int) q;
      }

  uint16_t w[2][NICAM_SAMPLES];
  unsigned sf[2] = { nicam_compand (v[0], w[0]), nicam_compand (v[1], w[1]) };

  /* The frame, bit 1 first: FAW, C0 (1 in frames 1-8 of 16), C1-C3
     stereo, C4 (FM has the same programme), AD0-AD10.  */
  uint8_t f[NICAM_FRAME_BITS];
  static const uint8_t faw[8] = { 0, 1, 0, 0, 1, 1, 1, 0 };
  memcpy (f, faw, 8);
  f[8] = (n->frame % 16U) < 8U;
  f[9] = f[10] = f[11] = 0;
  f[12] = 1;
  memset (f + 13, 0, 11);
  /* D1..D64 = A1 B1 A2 B2 ...: 10 bits LSB first, parity of the top 6.  */
  for (int d = 0; d < 64; d++)
    {
      int ch = d & 1;
      unsigned word = w[ch][d >> 1];
      unsigned par = 0;
      for (int b = 4; b < 10; b++)
	par ^= (word >> b) & 1U;
      /* Parity of D1..D54 also carries R2A R2B R1A R1B R0A R0B, repeated.  */
      if (d < 54)
	{
	  int k = d % 6;
	  par ^= (sf[k & 1] >> (2 - k / 2)) & 1U;
	}
      uint8_t *s = f + 24 + 11 * d;
      for (int b = 0; b < 10; b++)
	s[b] = (word >> b) & 1U;
      s[10] = (uint8_t) par;
    }

  /* Interleave the sound bits 44 x 16, then scramble all after the FAW.  */
  memcpy (out, f, 24);
  for (int r = 0; r < 44; r++)
    for (int c = 0; c < 16; c++)
      out[24 + 16 * r + c] = f[24 + r + 44 * c];
  unsigned prbs = 0x1ff;
  for (int i = 8; i < NICAM_FRAME_BITS; i++)
    {
      unsigned fb = ((prbs >> 4) ^ (prbs >> 8)) & 1U;
      prbs = ((prbs << 1) | fb) & 0x1ffU;
      out[i] ^= (uint8_t) fb;
    }
  n->frame++;
}

/* BITS as SYM, 364 DQPSK carrier phases of 0..3 x 90 degrees.  */
static inline void
nicam_symbols (struct nicam *n, const uint8_t bits[NICAM_FRAME_BITS],
	       uint8_t sym[NICAM_FRAME_BITS / 2])
{
  for (int i = 0; i < NICAM_FRAME_BITS / 2; i++)
    {
      unsigned ab = (unsigned) (bits[2 * i] << 1 | bits[2 * i + 1]);
      static const int turn[4] = { 0, -1, -3, -2 };
      n->phase = (n->phase + turn[ab] + 4) & 3;
      sym[i] = (uint8_t) n->phase;
    }
}

#endif
