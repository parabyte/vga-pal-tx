/* intel_mmio.h -- display registers read through PCI BAR 0: the beam
   and the raster.  Needs root.  */

#ifndef INTEL_MMIO_H
#define INTEL_MMIO_H

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>

#define IMMIO_LEN       0x100000U	/* bytes mapped */
#define IMMIO_PIPE      0x1000U	/* stride between pipes */
#define IMMIO_HTOTAL    0x60000U	/* active - 1, total - 1 << 16 */
#define IMMIO_HBLANK    0x60004U	/* start - 1, end - 1 << 16 */
#define IMMIO_VTOTAL    0x6000cU
#define IMMIO_VBLANK    0x60010U
#define IMMIO_PIPEDSL   0x70000U	/* line the pipe is on */
#define IMMIO_PIPEFRAME 0x70040U	/* frames, counted at vblank start */

struct immio
{
  int fd;
  const volatile uint32_t *m;
  uint32_t pipe;		/* register offset of the pipe */
};

struct immio_raster
{
  uint32_t hact, htot, vact, vtot, hbl_start, hbl_end, vbl_start, vbl_end;
};

/* Map CARD's registers for pipe PIPE.  0 or -errno.  */
static inline int
immio_open (struct immio *io, int card, unsigned pipe)
{
  char path[96];
  snprintf (path, sizeof (path), "/sys/class/drm/card%d/device/resource0",
	    card);
  io->fd = open (path, O_RDONLY);
  if (io->fd < 0)
    return -errno;
  void *p = mmap (NULL, IMMIO_LEN, PROT_READ, MAP_SHARED, io->fd, 0);
  if (p == MAP_FAILED)
    {
      int e = errno;
      close (io->fd);
      io->fd = -1;
      return -e;
    }
  io->m = p;
  io->pipe = pipe * IMMIO_PIPE;
  return 0;
}

/* Read pipe register REG.  */
static inline uint32_t
immio_rd (const struct immio *io, uint32_t reg)
{
  return io->m[(reg + io->pipe) / 4];
}

/* Read the raster the pipe's timing generator is set to into R.  */
static inline void
immio_raster (const struct immio *io, struct immio_raster *r)
{
  uint32_t h = immio_rd (io, IMMIO_HTOTAL), v = immio_rd (io, IMMIO_VTOTAL);
  uint32_t hb = immio_rd (io, IMMIO_HBLANK), vb = immio_rd (io, IMMIO_VBLANK);
  r->hact = (h & 0x1fff) + 1;
  r->htot = ((h >> 16) & 0x1fff) + 1;
  r->vact = (v & 0x1fff) + 1;
  r->vtot = ((v >> 16) & 0x1fff) + 1;
  r->hbl_start = (hb & 0x1fff) + 1;
  r->hbl_end = ((hb >> 16) & 0x1fff) + 1;
  r->vbl_start = (vb & 0x1fff) + 1;
  r->vbl_end = ((vb >> 16) & 0x1fff) + 1;
}

/* Read the frame count and the beam's line, 0 being the first active,
   as one pair.  The count steps at the start of vblank.  */
static inline void
immio_beam (const struct immio *io, uint32_t vtot, uint32_t *frame,
	    uint32_t *line)
{
  uint32_t f, l;
  do
    {
      f = immio_rd (io, IMMIO_PIPEFRAME);
      l = immio_rd (io, IMMIO_PIPEDSL) & 0x1fff;
    }
  while (f != immio_rd (io, IMMIO_PIPEFRAME));
  *frame = f;
  /* The counter runs one line behind.  */
  *line = (l + 1) % vtot;
}

#endif /* INTEL_MMIO_H */
