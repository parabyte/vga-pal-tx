/* nvidia.h -- GeForce 7300 GS VGA DAC: direct PCI BAR0/BAR1 hardware.  */

#ifndef NVIDIA_H
#define NVIDIA_H

#include <stddef.h>
#include <stdint.h>

#define NVIDIA_VENDOR   0x10de
#define NVIDIA_HTOT_MAX 4088	/* longest line with no blank */
#define NVIDIA_VTOT_MAX 4095	/* tallest frame with no blank */
#define NVIDIA_HBORDER  16	/* border pixels ending each line */
#define NVIDIA_VBORDER  1	/* border lines ending each frame */

/* DAC output current, DACCLK bits 16-19.  On the scope, a 7 MHz tone at
   full scale: 296 mV peak at 0, 337 at 3 (what this card's BIOS sets),
   406 at 8, 502 at 15 (+4.6 dB on 0), all with the harmonics 42-53 dB
   down; the DC level scales the same way.  */
#define NVIDIA_CURRENT_MAX 15

#define NVIDIA_OUT_BOTH 0
#define NVIDIA_OUT_DVI  1	/* DAC A: DVI-I analog pins */
#define NVIDIA_OUT_VGA  2	/* DAC B: HD15 VGA connector */

struct nvidia
{
  int reg_fd;
  int fb_fd;
  char slot[32];
  unsigned device;
  volatile uint8_t *m;		/* BAR0 register block */
  uint8_t *map;			/* BAR1 8-bit scanout frame */
  uint32_t pitch;
  size_t size;
  int lit;
  uint32_t last_line;		/* for nvidia_beam's frame count */
  uint32_t frames;
  uint8_t cr1f, cr44, misc;
  uint8_t sr[5], gr[9], ar[21], cr_save[64], pal_save[768];
  uint8_t cr1f_b, sr_b[2], cr_b[4];
  uint32_t mmio_save[64];
  uint32_t tile_save[15][3];
  char fb_dev[64];		/* boot framebuffer taken off the card */
};

int nvidia_has_dac (unsigned device);
int nvidia_clock_ok (int khz);
int nvidia_clock_pfd (int khz);
int nvidia_open (struct nvidia *n, int card, uint32_t hact, uint32_t vact);
int nvidia_on (struct nvidia *n, int khz, uint32_t hact, uint32_t htot,
	       uint32_t vact, uint32_t vtot, uint8_t level, int out,
	       int current);
void nvidia_off (struct nvidia *n);
void nvidia_raster (struct nvidia *n, uint32_t *hact, uint32_t *htot,
		    uint32_t *vact, uint32_t *vtot);
void nvidia_beam (const void *ctx, uint32_t vtot, uint32_t *frame,
		  uint32_t *line);
void nvidia_close (struct nvidia *n);

#endif /* NVIDIA_H */
