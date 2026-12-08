/* radeon.c -- Radeon X300 VGA DAC registers: PLL, raster, beam.  */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "radeon.h"

#define REF_KHZ      27000	/* PLL crystal */
#define REF_DIV      27		/* 1 MHz into the phase detector */
#define VCO_MIN_KHZ  200000
#define CLOCK_MIN_KHZ 25000
#define CLOCK_MAX_KHZ 700000

#define REGS_LEN     0x10000U
#define CLOCK_CNTL_INDEX 0x0008	/* PLL register index */
#define CLOCK_CNTL_DATA  0x000c
#define PLL_WR_EN        (1U << 7)
#define PLL_DIV_SEL      (3U << 8)	/* divider set the CRTC uses */
#define CRTC_H_TOTAL_DISP 0x0200	/* characters: total - 1, shown - 1 */
#define CRTC_V_TOTAL_DISP 0x0208	/* lines: total - 1, shown - 1 */
#define CRTC_VLINE_CRNT_VLINE 0x0210	/* beam line in bits 16-27 */
#define CRTC_CRNT_FRAME  0x0214	/* frame count, steps at vblank */

/* PLL registers.  */
#define PPLL_CNTL        0x02
#define PPLL_RESET       (1U << 0)
#define PPLL_SLEEP       (1U << 1)
#define PPLL_PVG_SHIFT   11
#define PPLL_PVG_MASK    (7U << 11)
#define PPLL_ATOMIC_UPDATE_EN (1U << 16)
#define PPLL_VGA_ATOMIC_UPDATE_EN (1U << 17)
#define PPLL_REF_DIV     0x03
#define PPLL_REF_SHIFT   18	/* R300 reference divider */
#define PPLL_REF_MASK    (0x3ffU << 18)
#define PPLL_ATOMIC_UPDATE (1U << 15)
#define PPLL_DIV_3       0x07
#define PPLL_FB_MASK     0x7ffU
#define PPLL_POST_SHIFT  16
#define PPLL_POST_MASK   (7U << 16)
#define VCLK_ECP_CNTL    0x08
#define VCLK_SRC_MASK    3U
#define VCLK_SRC_CPUCLK  0U
#define VCLK_SRC_PPLLCLK 3U
#define HTOTAL_CNTL      0x09

/* Post divider of each PPLL_DIV_3 code.  */
static const int post_div[8] = { 1, 2, 4, 8, 3, 16, 6, 12 };

/* Whether DEVICE is an RV370 or RV380 card (X300 to X600).  */
int
radeon_has_dac (unsigned device)
{
  static const unsigned ids[] = {
    0x5b60, 0x5b62, 0x5b63, 0x5b64, 0x5b65,
    0x3e50, 0x3e54
  };
  for (size_t i = 0; i < sizeof (ids) / sizeof (ids[0]); i++)
    if (device == ids[i])
      return 1;
  return 0;
}

/* REF, FB and POST_CODE for exactly KHZ, a whole MHz, with 1 MHz into the
   phase detector and the VCO at 200 MHz or more.  0, or -1 if none.
   Keep REF_DIV: 27 MHz into the phase detector hung the machine.  */
static int
dividers (int khz, int *ref, int *fb, int *post_code)
{
  /* Post divider codes, smallest divider first.  */
  static const int by_size[8] = { 0, 1, 4, 2, 6, 3, 7, 5 };
  if (khz < CLOCK_MIN_KHZ || khz > CLOCK_MAX_KHZ || khz % 1000)
    return -1;
  for (int i = 0; i < 8; i++)
    {
      int pc = by_size[i];
      if (khz * post_div[pc] >= VCO_MIN_KHZ)
	{
	  *ref = REF_DIV;
	  *fb = khz * post_div[pc] / 1000;
	  *post_code = pc;
	  return 0;
	}
    }
  return -1;
}

/* Whether the PLL makes exactly KHZ.  */
int
radeon_clock_ok (int khz)
{
  int r, f, p;
  return dividers (khz, &r, &f, &p) == 0;
}

/* Register REG.  */
static uint32_t
rd (const struct radeon *r, uint32_t reg)
{
  return r->m[reg / 4];
}

/* Set register REG to V.  */
static void
wr (struct radeon *r, uint32_t reg, uint32_t v)
{
  r->m[reg / 4] = v;
}

/* PLL register IDX.  */
static uint32_t
pll_rd (struct radeon *r, uint32_t idx)
{
  wr (r, CLOCK_CNTL_INDEX, (rd (r, CLOCK_CNTL_INDEX) & ~0xbfU) | (idx & 0x3f));
  return rd (r, CLOCK_CNTL_DATA);
}

/* Set PLL register IDX to V.  */
static void
pll_wr (struct radeon *r, uint32_t idx, uint32_t v)
{
  uint32_t i = rd (r, CLOCK_CNTL_INDEX) & ~0xbfU;
  wr (r, CLOCK_CNTL_INDEX, i | (idx & 0x3f) | PLL_WR_EN);
  wr (r, CLOCK_CNTL_DATA, v);
  wr (r, CLOCK_CNTL_INDEX, i | (idx & 0x3f));
}

/* Set the MASK bits of PLL register IDX to those of SET.  */
static void
pll_set (struct radeon *r, uint32_t idx, uint32_t set, uint32_t mask)
{
  pll_wr (r, idx, (pll_rd (r, idx) & ~mask) | (set & mask));
}

/* Make the PLL take its new dividers: an atomic update, waited out.  */
static void
pll_update (struct radeon *r)
{
  for (int i = 0; i < 10000 && (pll_rd (r, PPLL_REF_DIV) & PPLL_ATOMIC_UPDATE);
       i++)
    ;
  pll_set (r, PPLL_REF_DIV, PPLL_ATOMIC_UPDATE, PPLL_ATOMIC_UPDATE);
  for (int i = 0; i < 10000 && (pll_rd (r, PPLL_REF_DIV) & PPLL_ATOMIC_UPDATE);
       i++)
    ;
}

/* Program the pixel PLL: raw REF_DIV and DIV3 values and GAIN, with the
   pixel clock off the PLL until it has locked.  */
static void
pll_program (struct radeon *r, uint32_t ref_div, uint32_t div3, uint32_t gain)
{
  pll_set (r, VCLK_ECP_CNTL, VCLK_SRC_CPUCLK, VCLK_SRC_MASK);
  pll_set (r, PPLL_CNTL,
	   PPLL_RESET | PPLL_ATOMIC_UPDATE_EN | PPLL_VGA_ATOMIC_UPDATE_EN
	   | gain << PPLL_PVG_SHIFT,
	   PPLL_RESET | PPLL_ATOMIC_UPDATE_EN | PPLL_VGA_ATOMIC_UPDATE_EN
	   | PPLL_PVG_MASK);
  wr (r, CLOCK_CNTL_INDEX, rd (r, CLOCK_CNTL_INDEX) | PLL_DIV_SEL);
  pll_set (r, PPLL_REF_DIV, ref_div, PPLL_REF_MASK);
  pll_set (r, PPLL_DIV_3, div3, PPLL_FB_MASK | PPLL_POST_MASK);
  pll_update (r);
  pll_wr (r, HTOTAL_CNTL, 0);
  pll_set (r, PPLL_CNTL, 0,
	   PPLL_RESET | PPLL_SLEEP | PPLL_ATOMIC_UPDATE_EN
	   | PPLL_VGA_ATOMIC_UPDATE_EN);
  /* Wait for the lock.  */
  nanosleep (&(struct timespec) { 0, 50000000 }, NULL);
  pll_set (r, VCLK_ECP_CNTL, VCLK_SRC_PPLLCLK, VCLK_SRC_MASK);
}

/* Map the registers of card CARD.  0, or -errno.  */
int
radeon_open (struct radeon *r, int card)
{
  char path[96];
  r->saved = 0;
  r->m = NULL;
  snprintf (path, sizeof (path), "/sys/class/drm/card%d/device/resource2",
	    card);
  r->fd = open (path, O_RDWR | O_SYNC | O_CLOEXEC);
  if (r->fd < 0)
    return -errno;
  void *p = mmap (NULL, REGS_LEN, PROT_READ | PROT_WRITE, MAP_SHARED, r->fd,
		  0);
  if (p == MAP_FAILED)
    {
      int e = errno;
      close (r->fd);
      r->fd = -1;
      return -e;
    }
  r->m = p;
  return 0;
}

/* Set the pixel clock to exactly KHZ, saving the driver's PLL settings;
   call after each mode set.  0, or -1 if the PLL can't make KHZ.  */
int
radeon_set_clock (struct radeon *r, int khz)
{
  int ref, fb, pc;
  if (dividers (khz, &ref, &fb, &pc) < 0)
    return -1;
  if (!r->saved)
    {
      r->ppll_cntl = pll_rd (r, PPLL_CNTL);
      r->ppll_ref_div = pll_rd (r, PPLL_REF_DIV);
      r->ppll_div3 = pll_rd (r, PPLL_DIV_3);
      r->vclk_ecp_cntl = pll_rd (r, VCLK_ECP_CNTL);
      r->div_sel = rd (r, CLOCK_CNTL_INDEX) & PLL_DIV_SEL;
      r->saved = 1;
    }
  /* PLL gain for the VCO frequency.  */
  int vco = REF_KHZ / ref * fb;
  uint32_t gain = vco >= 300000 ? 7 : vco >= 180000 ? 4 : 1;
  pll_program (r, (uint32_t) ref << PPLL_REF_SHIFT,
	       (uint32_t) fb | (uint32_t) pc << PPLL_POST_SHIFT, gain);
  return 0;
}

/* Restore the driver's PLL settings, if saved.  */
void
radeon_restore (struct radeon *r)
{
  if (!r->m || !r->saved)
    return;
  uint32_t gain = (r->ppll_cntl & PPLL_PVG_MASK) >> PPLL_PVG_SHIFT;
  pll_program (r, r->ppll_ref_div & PPLL_REF_MASK,
	       r->ppll_div3 & (PPLL_FB_MASK | PPLL_POST_MASK), gain);
  pll_set (r, VCLK_ECP_CNTL, r->vclk_ecp_cntl, VCLK_SRC_MASK);
  wr (r, CLOCK_CNTL_INDEX,
      (rd (r, CLOCK_CNTL_INDEX) & ~PLL_DIV_SEL) | r->div_sel);
  r->saved = 0;
}

/* The CRTC's raster, HACT x VACT shown of HTOT x VTOT.  */
void
radeon_raster (const struct radeon *r, uint32_t *hact, uint32_t *htot,
	       uint32_t *vact, uint32_t *vtot)
{
  uint32_t h = rd (r, CRTC_H_TOTAL_DISP), v = rd (r, CRTC_V_TOTAL_DISP);
  *htot = ((h & 0x3ff) + 1) * 8;
  *hact = (((h >> 16) & 0x1ff) + 1) * 8;
  *vtot = (v & 0xfff) + 1;
  *vact = ((v >> 16) & 0xfff) + 1;
}

/* Frame count and beam line, for ikms.beam.  */
void
radeon_beam (const void *ctx, uint32_t vtot, uint32_t *frame, uint32_t *line)
{
  const struct radeon *r = ctx;
  uint32_t f, l;
  do
    {
      f = rd (r, CRTC_CRNT_FRAME);
      l = (rd (r, CRTC_VLINE_CRNT_VLINE) >> 16) & 0xfff;
    }
  while (f != rd (r, CRTC_CRNT_FRAME));
  *frame = f;
  *line = l % vtot;
}

/* Restore the PLL if need be, unmap and close.  */
void
radeon_close (struct radeon *r)
{
  radeon_restore (r);
  if (r->m)
    munmap ((void *) r->m, REGS_LEN);
  if (r->fd >= 0)
    close (r->fd);
  r->m = NULL;
  r->fd = -1;
}
