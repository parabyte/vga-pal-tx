/* sstv_mod.h -- SSTV tones on a carrier from a DAC.  */

#ifndef SSTV_MOD_H
#define SSTV_MOD_H

#include <stddef.h>
#include <stdint.h>

#define SSTV_LUT_BITS 12

enum sstv_kind
{
  SSTV_USB,
  SSTV_LSB,
  SSTV_FM
};

/* The carrier as one of the DAC's images.  */
struct sstv_plan
{
  double rf;			/* carrier, Hz */
  double fs;			/* DAC clock, Hz */
  double f_dac;			/* the carrier in the first zone */
  int k;			/* rf = k fs + f_dac, or k fs - f_dac */
  int inverted;			/* the second form: sidebands swap */
  double level_db;		/* the DAC's sinc at rf */
  double margin;		/* from f_dac to 0 or fs/2, Hz */
};

struct sstv_mod
{
  enum sstv_kind kind;
  double fs;
  uint64_t carrier;		/* phase step of the carrier */
  uint64_t step;		/* SSB: phase step of this tone */
  uint64_t tone_step;		/* FM: phase step of the tone */
  uint64_t phase, tone_phase;
  int on;			/* a tone, not rest */
  int sideband;			/* SSB: +1 above the carrier, -1 below */
  uint8_t rest;			/* DAC code without a signal */
  uint8_t code[1 << SSTV_LUT_BITS];	/* sine as DAC codes */
  int64_t fm[1 << SSTV_LUT_BITS];	/* FM: phase step offsets */
};

void sstv_plan (double rf, double fs, struct sstv_plan *p);
void sstv_mod_init (struct sstv_mod *m, const struct sstv_plan *p,
		    enum sstv_kind kind, double dev, double gain,
		    unsigned levels);
void sstv_mod_tone (struct sstv_mod *m, double hz);
void sstv_mod_run (struct sstv_mod *m, uint8_t *out, size_t n);

#endif /* SSTV_MOD_H */
