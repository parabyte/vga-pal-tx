/* intel_kms.h -- just enough KMS to use a VGA DAC as a DAC.  */

#ifndef INTEL_KMS_H
#define INTEL_KMS_H

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include <drm/drm.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_mode.h>

struct ikms
{
  int fd;
  /* The card's counters; NULL: vblanks.  */
  void (*beam) (const void *ctx, uint32_t vtot, uint32_t *frame,
		uint32_t *line);
  const void *beam_ctx;
  int card;
  char driver[32];
  unsigned pci_id;		/* PCI device id */
  uint32_t conn_id, enc_id, crtc_id, crtc_idx;
  char conn_name[32];		/* e.g. VGA-1 */
  int conn_connected;		/* a monitor or a load seen */
  uint32_t gamma_size;
  uint32_t fb_id, handle, pitch, w, h;
  uint64_t size;
  uint8_t *map;
  int on;
  struct drm_mode_modeinfo mode;
};

/* Call ioctl, retrying on EINTR and EAGAIN.  */
static inline int
ikms_ioctl (int fd, unsigned long req, void *arg)
{
  int r;
  do
    r = ioctl (fd, req, arg);
  while (r == -1 && (errno == EINTR || errno == EAGAIN));
  return r;
}

/* Seconds on the monotonic clock.  */
static inline double
ikms_now (void)
{
  struct timespec ts;
  clock_gettime (CLOCK_MONOTONIC, &ts);
  return (double) ts.tv_sec + 1e-9 * (double) ts.tv_nsec;
}

/* Sleep until monotonic time T.  */
static inline void
ikms_sleep_until (double t)
{
  if (t <= ikms_now ())
    return;
  struct timespec ts;
  ts.tv_sec = (time_t) t;
  ts.tv_nsec = (long) ((t - (double) ts.tv_sec) * 1e9);
  if (ts.tv_nsec >= 1000000000L)
    {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000L;
    }
  while (clock_nanosleep (CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR)
    ;
}

/* Return 1 if DEV has its VGA DAC in the PCH (Ironlake to Ivy Bridge).  */
static inline int
ikms_pch_dac_gpu (unsigned dev)
{
  static const unsigned ids[] = {
    0x0042, 0x0046,		/* Ironlake */
    0x0102, 0x0106, 0x010a, 0x0112, 0x0116, 0x0122, 0x0126,	/* SNB */
    0x0152, 0x0156, 0x015a, 0x0162, 0x0166, 0x016a	/* Ivy Bridge */
  };
  for (size_t i = 0; i < sizeof (ids) / sizeof (ids[0]); i++)
    if (dev == ids[i])
      return 1;
  return 0;
}

/* Name of the GPU with PCI device id DEV.  */
static inline const char *
ikms_gpu_name (unsigned dev)
{
  if (dev == 0x0042 || dev == 0x0046)
    return "Ironlake";
  if (dev >= 0x0102 && dev <= 0x0126)
    return "Sandy Bridge";
  if (dev >= 0x0152 && dev <= 0x016a)
    return "Ivy Bridge";
  if (dev >= 0x5b60 && dev <= 0x5b65)
    return "Radeon X300";
  return "unknown";
}

/* The hex number in sysfs file WHAT of CARD's device, or 0.  */
static inline unsigned
ikms_sysfs_hex (int card, const char *what)
{
  char p[128];
  snprintf (p, sizeof (p), "/sys/class/drm/card%d/device/%s", card, what);
  FILE *f = fopen (p, "r");
  unsigned v = 0;
  if (f)
    {
      if (fscanf (f, "%x", &v) != 1)
	v = 0;
      fclose (f);
    }
  return v;
}

static const char *const ikms_conn_names[] = {
  "Unknown", "VGA", "DVI-I", "DVI-D", "DVI-A", "Composite", "SVIDEO",
  "LVDS", "Component", "DIN", "DP", "HDMI-A", "HDMI-B", "TV", "eDP",
  "Virtual", "DSI", "DPI", "Writeback", "SPI", "USB"
};

/* Name of connector TYPE.  */
static inline const char *
ikms_conn_name (uint32_t type)
{
  return type < sizeof (ikms_conn_names) / sizeof (ikms_conn_names[0])
    ? ikms_conn_names[type] : "?";
}

/* Open card CARD as DRM master and find the analog output NAME (NULL:
   the first VGA), its DAC encoder and a CRTC; VERBOSE lists what is
   there.  0 or -errno.  */
static inline int
ikms_open (struct ikms *k, int card, const char *name, int verbose)
{
  memset (k, 0, sizeof (*k));
  k->fd = -1;
  k->card = card;
  char path[64];
  snprintf (path, sizeof (path), "/dev/dri/card%d", card);
  k->fd = open (path, O_RDWR | O_CLOEXEC);
  if (k->fd < 0)
    {
      int e = errno;
      fprintf (stderr, "%s: %s%s\n", path, strerror (e),
	       e == EACCES ? " (add the user to group video)" : "");
      return -e;
    }

  struct drm_version v;
  memset (&v, 0, sizeof (v));
  v.name = k->driver;
  v.name_len = sizeof (k->driver) - 1;
  if (ikms_ioctl (k->fd, DRM_IOCTL_VERSION, &v) < 0)
    return -errno;
  k->pci_id = ikms_sysfs_hex (card, "device");
  if (verbose)
    fprintf (stderr, "%s: driver %s, PCI %04x:%04x (%s)\n", path, k->driver,
	     ikms_sysfs_hex (card, "vendor"), k->pci_id,
	     ikms_gpu_name (k->pci_id));

  if (ikms_ioctl (k->fd, DRM_IOCTL_SET_MASTER, NULL) < 0)
    {
      int e = errno;
      fprintf (stderr, "%s: can't become DRM master (%s): is X, Wayland or"
	       " another transmitter using it?\n", path, strerror (e));
      return -e;
    }

  struct drm_mode_card_res res;
  memset (&res, 0, sizeof (res));
  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0)
    return -errno;
  uint32_t ncrtc = res.count_crtcs, nconn = res.count_connectors;
  uint32_t *crtcs = calloc (ncrtc + 1, sizeof (uint32_t));
  uint32_t *conns = calloc (nconn + 1, sizeof (uint32_t));
  if (!crtcs || !conns)
    return -ENOMEM;
  memset (&res, 0, sizeof (res));
  res.count_crtcs = ncrtc;
  res.count_connectors = nconn;
  res.crtc_id_ptr = (uintptr_t) crtcs;
  res.connector_id_ptr = (uintptr_t) conns;
  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0)
    return -errno;

  for (uint32_t i = 0; i < nconn; i++)
    {
      struct drm_mode_modeinfo modes[1];
      uint32_t encs[16];
      struct drm_mode_get_connector c;
      memset (&c, 0, sizeof (c));
      c.connector_id = conns[i];
      /* Nonzero count_modes: no probe, so no load detect on the DAC.  */
      c.count_modes = 1;
      c.modes_ptr = (uintptr_t) modes;
      c.count_encoders = 16;
      c.encoders_ptr = (uintptr_t) encs;
      if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_GETCONNECTOR, &c) < 0)
	continue;
      if (verbose)
	fprintf (stderr, "  connector %u: %s-%u, %s\n", conns[i],
		 ikms_conn_name (c.connector_type), c.connector_type_id,
		 c.connection == 1 ? "connected"
		 : c.connection == 2 ? "disconnected (no load seen)"
		 : "unknown");
      char cname[32];
      snprintf (cname, sizeof (cname), "%s-%u",
		ikms_conn_name (c.connector_type), c.connector_type_id);
      if (k->conn_id || (name ? strcmp (cname, name) != 0
			 : c.connector_type != DRM_MODE_CONNECTOR_VGA))
	continue;
      uint32_t ne = c.count_encoders < 16 ? c.count_encoders : 16;
      for (uint32_t e = 0; e < ne && !k->conn_id; e++)
	{
	  struct drm_mode_get_encoder ge;
	  memset (&ge, 0, sizeof (ge));
	  ge.encoder_id = encs[e];
	  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_GETENCODER, &ge) < 0
	      || (ge.encoder_type != DRM_MODE_ENCODER_DAC
		  && ge.encoder_type != DRM_MODE_ENCODER_TVDAC))
	    continue;
	  for (uint32_t ci = 0; ci < ncrtc; ci++)
	    if (ge.possible_crtcs & (1U << ci))
	      {
		/* Pipe A first: it has all 4 FDI lanes.  */
		k->conn_id = conns[i];
		snprintf (k->conn_name, sizeof (k->conn_name), "%s", cname);
		k->conn_connected = c.connection == 1;
		k->enc_id = encs[e];
		k->crtc_id = crtcs[ci];
		k->crtc_idx = ci;
		break;
	      }
	}
    }
  free (crtcs);
  free (conns);
  if (!k->conn_id)
    {
      fprintf (stderr, "%s: no analog output %s with a free CRTC\n", path,
	       name ? name : "VGA");
      return -ENODEV;
    }

  struct drm_mode_crtc cr;
  memset (&cr, 0, sizeof (cr));
  cr.crtc_id = k->crtc_id;
  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_GETCRTC, &cr) < 0)
    return -errno;
  k->gamma_size = cr.gamma_size;
  if (verbose)
    fprintf (stderr, "  using connector %u, encoder %u, CRTC %u (pipe %c),"
	     " %u palette entries%s\n", k->conn_id, k->enc_id, k->crtc_id,
	     'A' + k->crtc_idx, k->gamma_size,
	     cr.mode_valid ? ", currently lit" : "");
  return 0;
}

/* Force K's connector on, analog, through sysfs, as root.  0 or
   -errno.  */
static inline int
ikms_force_on (const struct ikms *k)
{
  char path[96];
  snprintf (path, sizeof (path), "/sys/class/drm/card%d-%s/status", k->card,
	    k->conn_name);
  int fd = open (path, O_WRONLY);
  if (fd < 0)
    return -errno;
  int rc = write (fd, "on", 2) == 2 ? 0 : -errno;
  close (fd);
  return rc;
}

/* Create, zero and map a W x H framebuffer of BPP bits a pixel in
   format FOURCC.  0 or -errno.  */
static inline int
ikms_fb_make (struct ikms *k, uint32_t w, uint32_t h, uint32_t bpp,
	      uint32_t fourcc)
{
  struct drm_mode_create_dumb cd;
  memset (&cd, 0, sizeof (cd));
  cd.width = w;
  cd.height = h;
  cd.bpp = bpp;
  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_CREATE_DUMB, &cd) < 0)
    return -errno;
  k->handle = cd.handle;
  k->pitch = cd.pitch;
  k->size = cd.size;
  k->w = w;
  k->h = h;

  struct drm_mode_fb_cmd2 fb;
  memset (&fb, 0, sizeof (fb));
  fb.width = w;
  fb.height = h;
  fb.pixel_format = fourcc;
  fb.handles[0] = k->handle;
  fb.pitches[0] = k->pitch;
  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_ADDFB2, &fb) < 0)
    return -errno;
  k->fb_id = fb.fb_id;

  struct drm_mode_map_dumb md;
  memset (&md, 0, sizeof (md));
  md.handle = k->handle;
  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_MAP_DUMB, &md) < 0)
    return -errno;
  void *p = mmap (NULL, k->size, PROT_READ | PROT_WRITE, MAP_SHARED, k->fd,
		  (off_t) md.offset);
  if (p == MAP_FAILED)
    return -errno;
  k->map = p;
  memset (k->map, 0, k->size);
  return 0;
}

/* Create a W x H C8 framebuffer, a byte a pixel.  */
static inline int
ikms_fb_create (struct ikms *k, uint32_t w, uint32_t h)
{
  return ikms_fb_make (k, w, h, 8, DRM_FORMAT_C8);
}

/* Create a W x H 32-bit framebuffer, for a driver with no C8.  */
static inline int
ikms_fb_create32 (struct ikms *k, uint32_t w, uint32_t h)
{
  return ikms_fb_make (k, w, h, 32, DRM_FORMAT_XRGB8888);
}

/* Load a grey ramp into the palette, or LUT if given (256 entries).  */
static inline int
ikms_palette (struct ikms *k, const uint8_t *lut)
{
  uint32_t n = k->gamma_size ? k->gamma_size : 256;
  uint16_t *r = calloc (n, sizeof (uint16_t));
  if (!r)
    return -ENOMEM;
  for (uint32_t i = 0; i < n; i++)
    {
      uint32_t c = (uint32_t) ((uint64_t) i * 255U / (n - 1));
      if (lut && n == 256)
	c = lut[i];
      r[i] = (uint16_t) (c << 8 | c);
    }
  struct drm_mode_crtc_lut l;
  memset (&l, 0, sizeof (l));
  l.crtc_id = k->crtc_id;
  l.gamma_size = n;
  l.red = l.green = l.blue = (uintptr_t) r;
  int rc = ikms_ioctl (k->fd, DRM_IOCTL_MODE_SETGAMMA, &l) < 0 ? -errno : 0;
  free (r);
  return rc;
}

/* Fill M with a KHZ mode showing HACT x VACT of HTOT x VTOT.  */
static inline void
ikms_make_mode (struct drm_mode_modeinfo *m, int khz, uint32_t hact,
		uint32_t vact, uint32_t htot, uint32_t vtot)
{
  memset (m, 0, sizeof (*m));
  uint32_t hbl = htot - hact, vbl = vtot - vact;
  m->clock = (uint32_t) khz;
  m->hdisplay = (uint16_t) hact;
  /* The front porch must not be 0.  */
  m->hsync_start = (uint16_t) (hact + (hbl >= 16 ? hbl / 4 : 1));
  m->hsync_end = (uint16_t) (m->hsync_start + (hbl >= 16 ? hbl / 2 : 1));
  m->htotal = (uint16_t) htot;
  m->vdisplay = (uint16_t) vact;
  m->vsync_start = (uint16_t) (vact + (vbl >= 3 ? 1 : 0));
  m->vsync_end = (uint16_t) (m->vsync_start + 1);
  m->vtotal = (uint16_t) vtot;
  m->vrefresh = (uint32_t) llround (khz * 1e3 / ((double) htot * vtot));
  m->flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC;
  m->type = DRM_MODE_TYPE_USERDEF;
  snprintf (m->name, sizeof (m->name), "%ux%u-dab", hact, vact);
}

/* Light the DAC with MODE scanning the frame.  0 or -errno.  */
static inline int
ikms_on (struct ikms *k, const struct drm_mode_modeinfo *mode)
{
  struct drm_mode_crtc c;
  memset (&c, 0, sizeof (c));
  c.crtc_id = k->crtc_id;
  c.fb_id = k->fb_id;
  c.set_connectors_ptr = (uintptr_t) &k->conn_id;
  c.count_connectors = 1;
  c.mode = *mode;
  c.mode_valid = 1;
  if (ikms_ioctl (k->fd, DRM_IOCTL_MODE_SETCRTC, &c) < 0)
    return -errno;
  k->mode = *mode;
  k->on = 1;
  return 0;
}

/* Switch the CRTC off.  */
static inline void
ikms_off (struct ikms *k)
{
  if (k->fd < 0 || !k->crtc_id)
    return;
  struct drm_mode_crtc c;
  memset (&c, 0, sizeof (c));
  c.crtc_id = k->crtc_id;
  ikms_ioctl (k->fd, DRM_IOCTL_MODE_SETCRTC, &c);
  k->on = 0;
}

/* Switch off, free the framebuffer and close the card.  */
static inline void
ikms_close (struct ikms *k)
{
  if (k->fd < 0)
    return;
  ikms_off (k);
  if (k->map)
    munmap (k->map, k->size);
  if (k->fb_id)
    ikms_ioctl (k->fd, DRM_IOCTL_MODE_RMFB, &k->fb_id);
  if (k->handle)
    {
      struct drm_mode_destroy_dumb d = { .handle = k->handle };
      ikms_ioctl (k->fd, DRM_IOCTL_MODE_DESTROY_DUMB, &d);
    }
  close (k->fd);
  k->fd = -1;
}

/* Count SEQ and first-pixel time T of the latest vblank; 0 or -errno.  */
static inline int
ikms_vblank (struct ikms *k, uint64_t *seq, double *t)
{
  struct drm_crtc_get_sequence g;
  memset (&g, 0, sizeof (g));
  g.crtc_id = k->crtc_id;
  if (ikms_ioctl (k->fd, DRM_IOCTL_CRTC_GET_SEQUENCE, &g) < 0)
    return -errno;
  if (!g.active)
    return -ENODEV;
  *seq = g.sequence;
  *t = 1e-9 * (double) g.sequence_ns;
  return 0;
}

/* Wait for the next vblank; SEQ and T as ikms_vblank.  */
static inline int
ikms_wait_vblank (struct ikms *k, uint64_t *seq, double *t)
{
  struct drm_crtc_queue_sequence q;
  memset (&q, 0, sizeof (q));
  q.crtc_id = k->crtc_id;
  q.flags = DRM_CRTC_SEQUENCE_RELATIVE;
  q.sequence = 1;
  q.user_data = 1;
  if (ikms_ioctl (k->fd, DRM_IOCTL_CRTC_QUEUE_SEQUENCE, &q) < 0)
    return -errno;
  for (;;)
    {
      uint8_t buf[256];
      ssize_t n = read (k->fd, buf, sizeof (buf));
      if (n < 0 && errno == EINTR)
	continue;
      if (n < (ssize_t) sizeof (struct drm_event))
	return -EIO;
      for (ssize_t off = 0; off + (ssize_t) sizeof (struct drm_event) <= n;)
	{
	  struct drm_event *e = (struct drm_event *) (buf + off);
	  if (e->type == DRM_EVENT_CRTC_SEQUENCE)
	    {
	      struct drm_event_crtc_sequence *s =
		(struct drm_event_crtc_sequence *) e;
	      *seq = s->sequence;
	      *t = 1e-9 * (double) s->time_ns;
	      return 0;
	    }
	  off += e->length ? e->length : n;
	}
    }
}

/* As ikms_vblank, from K->beam: the frame the beam is in, or about to
   start, and when its first pixel goes out.  */
static inline int
ikms_beam_frame (const struct ikms *k, uint32_t vact, uint32_t vtot,
		 double line_s, uint64_t *seq, double *t)
{
  for (int tries = 0; tries < 50; tries++)
    {
      uint32_t f, l0, l;
      k->beam (k->beam_ctx, vtot, &f, &l0);
      double start = ikms_now (), prev = start, now;
      for (;;)
	{
	  k->beam (k->beam_ctx, vtot, &f, &l);
	  now = ikms_now ();
	  if (l != l0 || now - start > 4.0 * line_s + 1e-4)
	    break;
	  prev = now;
	}
      /* A long gap between the last two reads: pre-empted, look again.  */
      if (now - prev > 30e-6)
	continue;
      /* The pipe isn't scanning.  */
      if (l == l0)
	return -EIO;
      *seq = f;
      *t = l < vact ? now - (double) l * line_s
	: now + (double) (vtot - l) * line_s;
      return 0;
    }
  return -EAGAIN;
}

/* Beam-racing ring on the frame; positions are lines since frame 0.  */
struct iring
{
  struct ikms *k;
  uint32_t hact, vact, htot, vtot;
  double P, line_s;		/* frame and line period */
  double t0;			/* first pixel of frame 0 */
  uint64_t seq0;
  uint64_t pos;			/* next line to write */
  int started;
  double next_sync;
  double min_lead;
  uint64_t resyncs, jumps;
  uint32_t underflows;
};

/* Start R on K's running raster.  FS is the dot clock as the system
   clock sees it.  */
static inline int
iring_start (struct iring *r, struct ikms *k, double fs, uint32_t hact,
	     uint32_t vact, uint32_t htot, uint32_t vtot)
{
  memset (r, 0, sizeof (*r));
  r->k = k;
  r->hact = hact;
  r->vact = vact;
  r->htot = htot;
  r->vtot = vtot;
  r->P = (double) htot * vtot / fs;
  r->line_s = (double) htot / fs;
  r->min_lead = 1e9;
  int rc = k->beam ? ikms_beam_frame (k, vact, vtot, r->line_s, &r->seq0,
				      &r->t0)
    : ikms_wait_vblank (k, &r->seq0, &r->t0);
  if (rc < 0)
    return rc;
  r->next_sync = r->t0 + r->P;
  return 0;
}

/* Correct R's frame start and period from the latest vblank.  */
static inline void
iring_sync (struct iring *r)
{
  uint64_t seq;
  double t = 0.0;
  if ((r->k->beam ? ikms_beam_frame (r->k, r->vact, r->vtot, r->line_s,
				     &seq, &t)
       : ikms_vblank (r->k, &seq, &t)) < 0)
    return;
  double m = (t - r->t0) / r->P;
  double mi = floor (m + 0.5);
  double err = t - (r->t0 + mi * r->P);
  if (fabs (err) > 0.25 * r->P)
    {
      /* Lost: take the vblank as it is.  */
      r->t0 = t - mi * r->P;
      r->jumps++;
      return;
    }
  if (mi >= 1.0)
    {
      double newP = r->P + 0.1 * err / mi;
      if (fabs (newP - r->P) < 1e-4 * r->P)
	r->P = newP;
    }
  r->t0 += err;
  r->resyncs++;
}

/* Wait until R's next line is within LEAD seconds of the beam; return
   when the beam reaches it.  */
static inline double
iring_wait (struct iring *r, double lead)
{
  /* First call: start at the first frame LEAD or more ahead.  */
  if (!r->started)
    {
      double now = ikms_now ();
      double k0 = ceil ((now + lead - r->t0) / r->P);
      if (k0 < 1)
	k0 = 1;
      r->pos = (uint64_t) k0 * r->vact;
      r->started = 1;
    }
  for (;;)
    {
      uint64_t f = r->pos / r->vact;
      uint32_t l = (uint32_t) (r->pos % r->vact);
      double D = r->t0 + (double) f * r->P + (double) l * r->line_s;
      double now = ikms_now ();
      if (now >= r->next_sync)
	{
	  iring_sync (r);
	  r->next_sync = now + r->P;
	  continue;
	}
      if (D - now <= lead)
	{
	  if (D - now < r->min_lead)
	    r->min_lead = D - now;
	  return D;
	}
      double until = D - lead;
      if (until > r->next_sync)
	until = r->next_sync;
      ikms_sleep_until (until);
    }
}

/* Move R past N lines written, the first due at D.  */
static inline void
iring_done (struct iring *r, uint32_t n, double D)
{
  if (ikms_now () > D)
    r->underflows++;
  r->pos += n;
}

#endif /* INTEL_KMS_H */
