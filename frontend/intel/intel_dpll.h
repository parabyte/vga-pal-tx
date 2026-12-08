/* intel_dpll.h -- the VGA DAC's dot clocks on Ironlake to Ivy Bridge,
   worked out as i915 does.  */

#ifndef INTEL_DPLL_H
#define INTEL_DPLL_H

#include <stdint.h>
#include <stdlib.h>

#define ILK_REFCLK_KHZ   120000
#define ILK_DOT_MIN_KHZ  25000
#define ILK_DOT_MAX_KHZ  350000	/* i915's CRT limit */
#define ILK_FDI_LANES    4
#define ILK_FDI_LINK_KHZ 270000
/* The highest dot clock the FDI lanes carry at 24 bpp.  */
#define ILK_FDI_MAX_KHZ \
  ((int) ((int64_t) ILK_FDI_LANES * ILK_FDI_LINK_KHZ * 8 * 20 / (21 * 24)))

struct ilk_dpll
{
  int n, m1, m2, p1, p2;	/* dividers */
  int m, p, vco, dot;		/* vco and dot in kHz */
};

/* X divided by D, rounded.  */
static inline int
ilk_div_round (int64_t x, int64_t d)
{
  return (int) ((x + d / 2) / d);
}

/* Work out C's m, p, vco and dot from its dividers.  */
static inline void
ilk_dpll_calc (struct ilk_dpll *c)
{
  c->m = 5 * (c->m1 + 2) + (c->m2 + 2);
  c->p = c->p1 * c->p2;
  c->vco = ilk_div_round ((int64_t) ILK_REFCLK_KHZ * c->m, c->n + 2);
  c->dot = ilk_div_round (c->vco, c->p);
}

/* Is C within i915's limits for the DAC (ilk_limits_dac)?  */
static inline int
ilk_dpll_valid (const struct ilk_dpll *c)
{
  return c->n >= 1 && c->n <= 5 && c->p1 >= 1 && c->p1 <= 8
    && c->m2 >= 5 && c->m2 <= 9 && c->m1 >= 12 && c->m1 <= 22
    && c->m1 > c->m2 && c->p >= 5 && c->p <= 80 && c->m >= 79
    && c->m <= 127 && c->vco >= 1760000 && c->vco <= 3510000
    && c->dot >= ILK_DOT_MIN_KHZ && c->dot <= ILK_DOT_MAX_KHZ;
}

/* Put i915's dividers for TARGET kHz in BEST; -1 if it has none.  */
static inline int
ilk_dpll_find (int target, struct ilk_dpll *best)
{
  struct ilk_dpll c;
  int err_most = (target >> 8) + (target >> 9);
  int max_n = 5, found = 0;

  c.p2 = target < 225000 ? 10 : 5;
  for (c.n = 1; c.n <= max_n; c.n++)
    for (c.m1 = 22; c.m1 >= 12; c.m1--)
      for (c.m2 = 9; c.m2 >= 5; c.m2--)
	for (c.p1 = 8; c.p1 >= 1; c.p1--)
	  {
	    ilk_dpll_calc (&c);
	    if (!ilk_dpll_valid (&c))
	      continue;
	    int e = abs (c.dot - target);
	    if (e < err_most)
	      {
		*best = c;
		err_most = e;
		max_n = c.n;
		found = 1;
	      }
	  }
  return found ? 0 : -1;
}

/* The clock C really makes, in Hz, not rounded to kHz.  */
static inline double
ilk_dpll_hz (const struct ilk_dpll *c)
{
  return (double) ILK_REFCLK_KHZ * 1e3 * (double) c->m
    / ((double) (c->n + 2) * (double) c->p);
}

/* Do the dividers i915 picks for KHZ make it exactly?  */
static inline int
ilk_dpll_exact (int khz)
{
  struct ilk_dpll d;
  return ilk_dpll_find (khz, &d) == 0 && d.dot == khz
    && (int64_t) ILK_REFCLK_KHZ * d.m == (int64_t) khz * (d.n + 2) * d.p;
}

/* Put up to MAX exact clocks in LO..HI kHz in OUT; return how many.  */
static inline int
ilk_dpll_list (int lo, int hi, int *out, int max)
{
  int n = 0;
  for (int k = lo; k <= hi && n < max; k++)
    {
      /* Quick test: k (n + 2) p must be a multiple of the reference.  */
      int p2 = k < 225000 ? 10 : 5, hit = 0;
      for (int d = 3; d <= 7 && !hit; d++)
	for (int p1 = 1; p1 <= 8 && !hit; p1++)
	  {
	    int64_t num = (int64_t) k * d * p1 * p2;
	    if (num % ILK_REFCLK_KHZ == 0)
	      hit = 1;
	  }
      if (hit && ilk_dpll_exact (k))
	out[n++] = k;
    }
  return n;
}

#endif /* INTEL_DPLL_H */
