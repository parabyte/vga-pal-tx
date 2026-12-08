/* radeon.h -- Radeon X300 VGA DAC: pixel clock, raster, beam.  */

#ifndef RADEON_H
#define RADEON_H

#include <stdint.h>

#define RADEON_VENDOR 0x1002

struct radeon
{
  int fd;
  volatile uint32_t *m;		/* mapped registers */
  int saved;			/* fields below hold the driver's PLL */
  uint32_t ppll_cntl, ppll_ref_div, ppll_div3, vclk_ecp_cntl, div_sel;
};

int radeon_has_dac (unsigned device);
int radeon_clock_ok (int khz);
int radeon_open (struct radeon *r, int card);
int radeon_set_clock (struct radeon *r, int khz);
void radeon_restore (struct radeon *r);
void radeon_raster (const struct radeon *r, uint32_t *hact, uint32_t *htot,
		    uint32_t *vact, uint32_t *vtot);
void radeon_beam (const void *ctx, uint32_t vtot, uint32_t *frame,
		  uint32_t *line);
void radeon_close (struct radeon *r);

#endif /* RADEON_H */
