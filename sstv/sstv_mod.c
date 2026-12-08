/* sstv_mod.c -- SSTV tones on a carrier from a DAC.  */

#include "sstv_mod.h"

#include <math.h>
#include <string.h>

/* Phase step of HZ at FS, modulo one turn.  */
static uint64_t
step_of (double hz, double fs)
{
  double x = hz / fs;

  x -= floor (x);
  return (uint64_t) (x * 0x1p64);
}

/* Fill P for a carrier at RF from a DAC clocked at FS.  */
void
sstv_plan (double rf, double fs, struct sstv_plan *p)
{
  const double half = fs / 2;
  const long zone = (long) floor (rf / half);
  const double x = M_PI * rf / fs;

  p->rf = rf;
  p->fs = fs;
  p->inverted = (int) (zone & 1);
  p->k = (int) ((zone + 1) / 2);
  p->f_dac = p->inverted ? p->k * fs - rf : rf - p->k * fs;
  p->level_db = 20 * log10 (fabs (sin (x) / x));
  p->margin = fmin (p->f_dac, half - p->f_dac);
}

/* Set M up for plan P: KIND, FM deviation DEV in Hz, GAIN of the DAC's
   LEVELS codes.  */
void
sstv_mod_init (struct sstv_mod *m, const struct sstv_plan *p,
	       enum sstv_kind kind, double dev, double gain, unsigned levels)
{
  const double mid = (levels - 1) / 2.0, amp = mid * gain;
  const double sign = p->inverted ? -1.0 : 1.0;
  const int n = 1 << SSTV_LUT_BITS;

  memset (m, 0, sizeof (*m));
  m->kind = kind;
  m->fs = p->fs;
  m->carrier = step_of (p->f_dac, p->fs);
  m->sideband = (kind == SSTV_LSB ? -1 : 1) * (int) sign;
  m->rest = (uint8_t) lround (mid);
  for (int i = 0; i < n; i++)
    {
      double s = sin (2 * M_PI * i / n);

      m->code[i] = (uint8_t) lround (mid + amp * s);
      m->fm[i] = (int64_t) llround (sign * dev * s / p->fs * 0x1p64);
    }
  sstv_mod_tone (m, 0);
}

/* Send tone HZ from now on; 0 for none.  */
void
sstv_mod_tone (struct sstv_mod *m, double hz)
{
  m->on = hz > 0;
  if (m->kind == SSTV_FM)
    m->tone_step = step_of (hz, m->fs);
  else
    m->step = m->carrier + step_of (m->sideband * hz, m->fs);
}

/* Write N samples to OUT.  */
void
sstv_mod_run (struct sstv_mod *m, uint8_t *out, size_t n)
{
  const int shift = 64 - SSTV_LUT_BITS;

  if (m->kind == SSTV_FM && m->on)
    for (size_t i = 0; i < n; i++)
      {
	out[i] = m->code[m->phase >> shift];
	m->phase += m->carrier + (uint64_t) m->fm[m->tone_phase >> shift];
	m->tone_phase += m->tone_step;
      }
  else if (m->kind == SSTV_FM)
    for (size_t i = 0; i < n; i++)
      {
	out[i] = m->code[m->phase >> shift];
	m->phase += m->carrier;
      }
  else if (m->on)
    for (size_t i = 0; i < n; i++)
      {
	out[i] = m->code[m->phase >> shift];
	m->phase += m->step;
      }
  else
    memset (out, m->rest, n);
}
