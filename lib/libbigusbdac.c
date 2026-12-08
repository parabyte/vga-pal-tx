/* libbigusbdac.c -- drive the SiS 315 USB-VGA adapter as a DAC.  */

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "../include/bigusbdac.h"

/* What sisusbvga's SISUSB_GET_CONFIG returns.  */
struct sisusb_kinfo
{
  uint32_t sisusb_id;
#define SISUSB_MAGIC_ID 0x53495355U	/* 'SISU' */
  uint8_t sisusb_version;
  uint8_t sisusb_revision;
  uint8_t sisusb_patchlevel;
  uint8_t sisusb_gfxinit;
  uint32_t sisusb_vrambase;
  uint32_t sisusb_mmiobase;
  uint32_t sisusb_iobase;
  uint32_t sisusb_pcibase;
  uint32_t sisusb_vramsize;
  uint32_t sisusb_minor;
  uint32_t sisusb_fbdevactive;
  uint32_t sisusb_conactive;
  uint8_t sisusb_reserved[32];
};

#define SISUSB_GET_CONFIG_SIZE_IOC _IOR(0xF3, 0x3E, uint32_t)

/* An open adapter.  */
struct bigusbdac_dev
{
  int fd;
  char devnode[64];
  uint32_t vram_bytes;
  uint32_t minor;
  enum bigusbdac_mode mode;
  struct bigusbdac_pll pll;
  uint16_t hactive;
  uint16_t htotal;
  uint16_t vactive;
  uint16_t vtotal;
  uint8_t bpp;
  uint8_t num_banks;
  uint8_t cur_bank;
  uint32_t bank_stride;
  double frame_period_s;
  double last_vsync_s;
  int stream_primed;		/* last_vsync_s is set */
  uint64_t tx_bytes;
  uint64_t tx_frames;
  uint32_t underflows;

  /* Ring mode.  */
  int ring_active;
  int ring_started;
  uint32_t ring_bpp_bytes;
  uint32_t ring_frame_samples;
  uint64_t ring_pos;		/* samples written so far */
  double ring_t_fs0;		/* start time of frame 0 */
  double ring_line_s;
  double ring_pix_s;
  double ring_vs_to_fs;		/* vsync rise to frame start */
  double ring_pulse_s;		/* vsync width */
  double ring_fall_to_fs;	/* vsync fall to frame start */
  int ring_debug;
  long long ring_last_sync_k;	/* frame of the last good resync */
  long long ring_last_try_k;	/* frame of the last attempt */
  int ring_miss_run;		/* resyncs missed in a row */
  double ring_min_lead_s;
  uint64_t ring_resyncs;
};

/* Return CLOCK_MONOTONIC in seconds.  */
static double
monotonic_sec (void)
{
  struct timespec ts;
  clock_gettime (CLOCK_MONOTONIC, &ts);
  return (double) ts.tv_sec + (double) ts.tv_nsec * 1e-9;
}

/* Write VAL to I/O port PORT_OFF.  Return 0 or -errno.  */
static inline int
io_outb (int fd, uint32_t port_off, uint8_t val)
{
  return pwrite (fd, &val, 1, (off_t) (SISUSB_PSEUDO_IOPORT_BASE + port_off))
    == 1 ? 0 : -errno;
}

/* Read I/O port PORT_OFF into *VAL.  Return 0 or -errno.  */
static inline int
io_inb (int fd, uint32_t port_off, uint8_t *val)
{
  return pread (fd, val, 1, (off_t) (SISUSB_PSEUDO_IOPORT_BASE + port_off))
    == 1 ? 0 : -errno;
}

/* Read sequencer register SR[IDX] into *VAL.  */
int
bigusbdac_read_sr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t *val)
{
  if (!dev || dev->fd < 0 || !val)
    return -EINVAL;
  int rc = io_outb (dev->fd, SIS_IO_SR, idx);
  if (rc < 0)
    return rc;
  return io_inb (dev->fd, SIS_IO_SR + 1, val);
}

/* Write VAL to SR[IDX].  */
int
bigusbdac_write_sr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t val)
{
  if (!dev || dev->fd < 0)
    return -EINVAL;
  int rc = io_outb (dev->fd, SIS_IO_SR, idx);
  if (rc < 0)
    return rc;
  return io_outb (dev->fd, SIS_IO_SR + 1, val);
}

/* Set SR[IDX] to (SR[IDX] & MASK_AND) | MASK_OR.  */
static int
sr_andor (bigusbdac_dev_t *dev, uint8_t idx, uint8_t mask_and, uint8_t mask_or)
{
  uint8_t v = 0;
  int rc = bigusbdac_read_sr (dev, idx, &v);
  if (rc < 0)
    return rc;
  v = (uint8_t) ((v & mask_and) | mask_or);
  return bigusbdac_write_sr (dev, idx, v);
}

/* Read CRTC register CR[IDX] into *VAL.  */
int
bigusbdac_read_cr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t *val)
{
  if (!dev || dev->fd < 0 || !val)
    return -EINVAL;
  int rc = io_outb (dev->fd, SIS_IO_CR, idx);
  if (rc < 0)
    return rc;
  return io_inb (dev->fd, SIS_IO_CR + 1, val);
}

/* Write VAL to CR[IDX].  */
int
bigusbdac_write_cr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t val)
{
  if (!dev || dev->fd < 0)
    return -EINVAL;
  int rc = io_outb (dev->fd, SIS_IO_CR, idx);
  if (rc < 0)
    return rc;
  return io_outb (dev->fd, SIS_IO_CR + 1, val);
}

/* Set CR[IDX] to (CR[IDX] & MASK_AND) | MASK_OR.  */
static int
cr_andor (bigusbdac_dev_t *dev, uint8_t idx, uint8_t mask_and, uint8_t mask_or)
{
  uint8_t v = 0;
  int rc = bigusbdac_read_cr (dev, idx, &v);
  if (rc < 0)
    return rc;
  v = (uint8_t) ((v & mask_and) | mask_or);
  return bigusbdac_write_cr (dev, idx, v);
}

/* Read PCI config dword REG into *VAL.  */
int
bigusbdac_read_pci32 (bigusbdac_dev_t *dev, uint8_t reg, uint32_t *val)
{
  if (!dev || dev->fd < 0 || !val || (reg & 3) || reg > 0x5c)
    return -EINVAL;
  ssize_t n =
    pread (dev->fd, val, 4, (off_t) (SISUSB_PSEUDO_PCICONF_BASE + reg));
  return (n == 4) ? 0 : -errno;
}

/* Write LEN bytes of BUF at VRAM_OFFSET.  Return the count or -errno.  */
ssize_t
bigusbdac_vram_write (bigusbdac_dev_t *dev, uint32_t vram_offset,
		      const void *buf, size_t len)
{
  if (!dev || dev->fd < 0 || (!buf && len > 0))
    return -EINVAL;
  if (vram_offset >= dev->vram_bytes)
    return -ENOSPC;
  if (len > dev->vram_bytes - vram_offset)
    len = dev->vram_bytes - vram_offset;

  const uint8_t *p = (const uint8_t *) buf;
  size_t done = 0;
  while (done < len)
    {
      size_t chunk = len - done;
      if (chunk > (4U * 1024U * 1024U))
	chunk = 4U * 1024U * 1024U;
      ssize_t n = pwrite (dev->fd, p + done, chunk,
			  (off_t) (SISUSB_PSEUDO_VRAM_BASE + vram_offset
				   + done));
      if (n < 0)
	{
	  if (errno == EINTR)
	    continue;
	  return -errno;
	}
      if (n == 0)
	break;
      done += (size_t) n;
    }
  dev->tx_bytes += done;
  return (ssize_t) done;
}

/* Read LEN bytes at VRAM_OFFSET into BUF, as above.  */
ssize_t
bigusbdac_vram_read (bigusbdac_dev_t *dev, uint32_t vram_offset,
		     void *buf, size_t len)
{
  if (!dev || dev->fd < 0 || (!buf && len > 0))
    return -EINVAL;
  if (vram_offset >= dev->vram_bytes)
    return -ENOSPC;
  if (len > dev->vram_bytes - vram_offset)
    len = dev->vram_bytes - vram_offset;

  uint8_t *p = (uint8_t *) buf;
  size_t done = 0;
  while (done < len)
    {
      ssize_t n = pread (dev->fd, p + done, len - done,
			 (off_t) (SISUSB_PSEUDO_VRAM_BASE + vram_offset
				  + done));
      if (n < 0)
	{
	  if (errno == EINTR)
	    continue;
	  return -errno;
	}
      if (n == 0)
	break;
      done += (size_t) n;
    }
  return (ssize_t) done;
}

/* Fill PATHS with up to MAX_DEVS device nodes; return how many exist.  */
int
bigusbdac_enumerate (char paths[][64], int max_devs)
{
  int count = 0;
  for (int i = 0; i < 32; i++)
    {
      char p[64];
      snprintf (p, sizeof (p), "/dev/sisusbvga%d", i);
      if (access (p, F_OK) == 0)
	{
	  if (paths && count < max_devs)
	    snprintf (paths[count], 64, "%s", p);
	  count++;
	}
    }
  return count;
}

/* USB-reset the first 0711:0900 in sysfs.  */
int
bigusbdac_usb_reset (void)
{
  DIR *dir = opendir ("/sys/bus/usb/devices");
  if (!dir)
    return -errno;

  struct dirent *ent;
  int reset_ok = -ENODEV;
  while ((ent = readdir (dir)) != NULL)
    {
      if (ent->d_name[0] == '.')
	continue;
      char vp[320], pp[320], bp[320], dp[320];
      char vid[16] = { 0 }, pid[16] = { 0 };
      char bus[16] = { 0 }, devn[16] = { 0 };
      snprintf (vp, sizeof (vp), "/sys/bus/usb/devices/%s/idVendor",
		ent->d_name);
      snprintf (pp, sizeof (pp), "/sys/bus/usb/devices/%s/idProduct",
		ent->d_name);
      snprintf (bp, sizeof (bp), "/sys/bus/usb/devices/%s/busnum",
		ent->d_name);
      snprintf (dp, sizeof (dp), "/sys/bus/usb/devices/%s/devnum",
		ent->d_name);

      FILE *fv = fopen (vp, "r");
      FILE *fp = fopen (pp, "r");
      if (!fv || !fp)
	{
	  if (fv)
	    fclose (fv);
	  if (fp)
	    fclose (fp);
	  continue;
	}
      if (!fgets (vid, sizeof (vid), fv))
	vid[0] = 0;
      if (!fgets (pid, sizeof (pid), fp))
	pid[0] = 0;
      fclose (fv);
      fclose (fp);

      if (strtoul (vid, NULL, 16) == BIGUSBDAC_USB_VID
	  && strtoul (pid, NULL, 16) == BIGUSBDAC_USB_PID)
	{
	  FILE *fb = fopen (bp, "r");
	  FILE *fdv = fopen (dp, "r");
	  if (fb && fdv && fgets (bus, sizeof (bus), fb)
	      && fgets (devn, sizeof (devn), fdv))
	    {
	      char usbfs[64];
	      snprintf (usbfs, sizeof (usbfs), "/dev/bus/usb/%03u/%03u",
			(unsigned) atoi (bus), (unsigned) atoi (devn));
	      int ufd = open (usbfs, O_WRONLY);
	      if (ufd >= 0)
		{
		  if (ioctl (ufd, USBDEVFS_RESET, 0) == 0)
		    reset_ok = 0;
		  else
		    reset_ok = -errno;
		  close (ufd);
		}
	      else
		{
		  reset_ok = -errno;
		}
	    }
	  if (fb)
	    fclose (fb);
	  if (fdv)
	    fclose (fdv);
	  break;
	}
    }
  closedir (dir);
  if (reset_ok == 0)
    usleep (400000);
  return reset_ok;
}

/* Return the frequency of a SiS PLL whose registers hold REG_A, REG_B.  */
static double
decode_sis_pll (uint8_t reg_a, uint8_t reg_b)
{
  uint32_t num = (uint32_t) (reg_a & 0x7fU) + 1U;
  uint32_t vco2 = (reg_a & 0x80U) ? 2U : 1U;
  uint32_t den = (uint32_t) (reg_b & 0x1fU) + 1U;
  uint32_t p = (uint32_t) (reg_b >> 5) & 0x03U;
  uint32_t post = (reg_b & 0x80U) ? (p * 2U + 2U) : (p + 1U);
  return (BIGUSBDAC_XTAL_HZ * (double) num * (double) vco2)
    / ((double) den * (double) post);
}

/* Open DEVPATH, or the first adapter if it is NULL or empty, into *OUT.  */
int
bigusbdac_open (bigusbdac_dev_t **out, const char *devpath)
{
  if (!out)
    return -EINVAL;

  char chosen[64];
  if (devpath && devpath[0])
    {
      snprintf (chosen, sizeof (chosen), "%s", devpath);
    }
  else
    {
      char found[4][64];
      if (bigusbdac_enumerate (found, 4) <= 0)
	return -ENODEV;
      snprintf (chosen, sizeof (chosen), "%s", found[0]);
    }

  int fd = open (chosen, O_RDWR);
  if (fd < 0)
    return -errno;

  /* Reject the device if its config has the wrong ID.  */
  uint32_t cfg_sz = sizeof (struct sisusb_kinfo);
  (void) ioctl (fd, SISUSB_GET_CONFIG_SIZE_IOC, &cfg_sz);
  if (cfg_sz > sizeof (struct sisusb_kinfo))
    cfg_sz = sizeof (struct sisusb_kinfo);

  struct sisusb_kinfo kinfo;
  memset (&kinfo, 0, sizeof (kinfo));
  unsigned long get_cfg_ioc = _IOC (_IOC_READ, 0xF3, 0x3F, cfg_sz);
  if (ioctl (fd, get_cfg_ioc, &kinfo) == 0
      && kinfo.sisusb_id != SISUSB_MAGIC_ID)
    {
      close (fd);
      return -ENODEV;
    }

  bigusbdac_dev_t *dev = calloc (1, sizeof (*dev));
  if (!dev)
    {
      close (fd);
      return -ENOMEM;
    }
  dev->fd = fd;
  dev->vram_bytes =
    kinfo.sisusb_vramsize ? kinfo.sisusb_vramsize : BIGUSBDAC_VRAM_SIZE;
  dev->minor = kinfo.sisusb_minor;
  snprintf (dev->devnode, sizeof (dev->devnode), "%s", chosen);

  /* Unlock the extended SR registers.  */
  (void) bigusbdac_write_sr (dev, 0x05, 0x86);

  *out = dev;
  return 0;
}

/* Open adapter number INDEX into *OUT.  */
int
bigusbdac_open_index (bigusbdac_dev_t **out, uint32_t index)
{
  char paths[32][64];
  int n = bigusbdac_enumerate (paths, 32);
  if (n <= 0 || (int) index >= n)
    return -ENODEV;
  return bigusbdac_open (out, paths[index]);
}

/* Close DEV and free it.  */
void
bigusbdac_close (bigusbdac_dev_t *dev)
{
  if (!dev)
    return;
  if (dev->fd >= 0)
    close (dev->fd);
  free (dev);
}

/* Return DEV's file descriptor, or -1.  */
int
bigusbdac_get_fd (bigusbdac_dev_t *dev)
{
  return dev ? dev->fd : -1;
}

/* Find the PLL setting closest to TARGET_HZ, where
   VCLK = XTAL * num * vco2 / (den * post).  */
int
bigusbdac_calc_pll (double target_hz, int allow_overdrive,
		    struct bigusbdac_pll *out)
{
  if (!out || target_hz <= 0.0)
    return -EINVAL;

  double max_dac = allow_overdrive ? (double) BIGUSBDAC_MAX_DAC_OVERDRIVE_HZ
    : (double) BIGUSBDAC_MAX_DAC_NOMINAL_HZ;
  double max_vco = allow_overdrive ? BIGUSBDAC_VCO_MAX_OVERDRIVE_HZ
    : BIGUSBDAC_VCO_MAX_NOMINAL_HZ;
  if (target_hz < (double) BIGUSBDAC_MIN_DAC_HZ)
    target_hz = (double) BIGUSBDAC_MIN_DAC_HZ;
  if (target_hz > max_dac)
    target_hz = max_dac;

  /* Post dividers and their SR2C codes.  */
  static const struct
  {
    uint8_t post;
    uint8_t code;
  } post_tbl[6] = {
    {1, 0x00}, {2, 0x20}, {3, 0x40},
    {4, 0x60}, {6, 0xC0}, {8, 0xE0}
  };

  double best_err = 1e30;
  double best_pfd = 0.0;
  struct bigusbdac_pll best;
  memset (&best, 0, sizeof (best));

  /* HalfDCLK (SR01[3]) stays off; it has no effect on the 315.  */
  int max_hd = 0;

  for (int hd = 0; hd <= max_hd; hd++)
    {
      double req_vclk = target_hz * (hd ? 2.0 : 1.0);
      if (req_vclk > max_dac)
	continue;

      for (int pi = 0; pi < 6; pi++)
	{
	  double req_vco = req_vclk * post_tbl[pi].post;
	  double min_vco = (req_vclk < 24000000.0) ? 100000000.0 : 180000000.0;
	  if (req_vclk < 13000000.0)
	    min_vco = 12000000.0;
	  if (req_vco < min_vco || req_vco > max_vco)
	    continue;

	  for (uint32_t vco2 = 1; vco2 <= 2; vco2++)
	    {
	      if (vco2 == 2 && req_vco < 200000000.0)
		continue;
	      /* SR2C[4:0] = den - 1 must not be 0.  */
	      for (uint32_t den = 2; den <= 32; den++)
		{
		  double pfd = BIGUSBDAC_XTAL_HZ / (double) den;
		  double exact_n = (req_vco * (double) den)
		    / (BIGUSBDAC_XTAL_HZ * (double) vco2);
		  int n_cand = (int) llround (exact_n);
		  if (n_cand < 4)
		    n_cand = 4;
		  if (n_cand > 128)
		    n_cand = 128;

		  double vco = BIGUSBDAC_XTAL_HZ * (double) n_cand
		    * (double) vco2 / (double) den;
		  if (vco < min_vco || vco > max_vco)
		    continue;

		  double vclk = vco / (double) post_tbl[pi].post;
		  double pix = vclk / (hd ? 2.0 : 1.0);
		  double err = fabs (pix - target_hz);

		  /* Closest wins; on a tie, the higher PFD frequency.  */
		  if (err + 0.5 < best_err
		      || (fabs (err - best_err) <= 0.5 && pfd > best_pfd))
		    {
		      best_err = err;
		      best_pfd = pfd;
		      best.sr2b =
			(uint8_t) (((n_cand - 1) & 0x7f)
				   | (vco2 == 2 ? 0x80 : 0x00));
		      best.sr2c =
			(uint8_t) (post_tbl[pi].code | ((den - 1) & 0x1f));
		      best.half_dclk = (uint8_t) hd;
		      best.vco_hz = vco;
		      best.vclk_hz = vclk;
		      best.pixel_hz = pix;
		      best.dac_speed = 0;
		    }
		}
	    }
	}
    }

  if (best.vclk_hz <= 0.0)
    return -ERANGE;

  *out = best;
  return 0;
}

/* Program PLL into the chip.  */
static int
apply_pll_hw (bigusbdac_dev_t *dev, const struct bigusbdac_pll *pll)
{
  int rc = 0;

  /* MISCW[3:2] = 11, programmable VCLK.  */
  rc |= io_outb (dev->fd, SIS_IO_MISCW, 0xef);

  /* SR07[2] = 0: no gamma LUT.  SR07[1:0]: DAC speed.  */
  rc |= sr_andor (dev, 0x07, 0xf8, pll->dac_speed & 0x03);
  /* SR32[3:2] = 11, strong DAC clock drive.  */
  rc |= sr_andor (dev, 0x32, 0xf3, 0x0c);
  rc |= sr_andor (dev, 0x1f, 0xe7, 0x00);

  rc |= sr_andor (dev, 0x01, 0xf7, pll->half_dclk ? 0x08 : 0x00);
  rc |= sr_andor (dev, 0x31, 0xcf, 0x00);
  rc |= bigusbdac_write_sr (dev, 0x2b, pll->sr2b);
  rc |= bigusbdac_write_sr (dev, 0x2c, pll->sr2c);
  rc |= bigusbdac_write_sr (dev, 0x2d, 0x01);

  dev->pll = *pll;
  if (dev->htotal && dev->vtotal)
    dev->frame_period_s =
      ((double) dev->htotal * (double) dev->vtotal) / pll->pixel_hz;
  return rc;
}

/* Set the pixel clock nearest TARGET_HZ; put it in *ACTUAL_HZ.  */
int
bigusbdac_tune_pll (bigusbdac_dev_t *dev, double target_hz,
		    int allow_overdrive, double *actual_hz)
{
  if (!dev)
    return -EINVAL;
  struct bigusbdac_pll pll;
  int rc = bigusbdac_calc_pll (target_hz, allow_overdrive, &pll);
  if (rc < 0)
    return rc;
  rc = apply_pll_hw (dev, &pll);
  if (actual_hz)
    *actual_hz = pll.pixel_hz;
  return rc;
}

/* Load the palette R, G, B, top 6 bits of each, through 3C9.  */
int
bigusbdac_set_clut_rgb (bigusbdac_dev_t *dev,
			const uint8_t r[256],
			const uint8_t g[256], const uint8_t b[256])
{
  if (!dev || !r || !g || !b)
    return -EINVAL;

  /* SR07[2] = 0 for the 8bpp palette.  */
  int rc = sr_andor (dev, 0x07, 0xfb, 0x00);
  rc |= io_outb (dev->fd, SIS_IO_PELMASK, 0xff);
  rc |= io_outb (dev->fd, SIS_IO_DAC_WADDR, 0x00);
  if (rc < 0)
    return rc;

  for (int i = 0; i < 256; i++)
    {
      if (io_outb (dev->fd, SIS_IO_DAC_DATA, (uint8_t) (r[i] >> 2)) < 0
	  || io_outb (dev->fd, SIS_IO_DAC_DATA, (uint8_t) (g[i] >> 2)) < 0
	  || io_outb (dev->fd, SIS_IO_DAC_DATA, (uint8_t) (b[i] >> 2)) < 0)
	return -EIO;
    }
  return 0;
}

/* Load the palette R, G, B at 8 bits through MMIO 0x8570.  */
int
bigusbdac_set_clut_rgb8 (bigusbdac_dev_t *dev, const uint8_t r[256],
			 const uint8_t g[256], const uint8_t b[256])
{
  if (!dev || !r || !g || !b)
    return -EINVAL;
  int rc = sr_andor (dev, 0x07, 0xfb, 0x00);
  rc |= io_outb (dev->fd, SIS_IO_PELMASK, 0xff);
  if (rc < 0)
    return rc;
  /* Pass 0 loads a reversed ramp and checks it through 3C9.  */
  for (int pass = 0; pass < 2; pass++)
    {
      for (int i = 0; i < 256; i++)
	{
	  uint32_t x = pass ? 0 : 255U - (uint32_t) i;
	  uint32_t v = (uint32_t) i << 24
	    | (uint32_t) (pass ? b[i] : x) << 16
	    | (uint32_t) (pass ? g[i] : x) << 8 | (pass ? r[i] : x);
	  if (pwrite (dev->fd, &v, 4,
		      (off_t) (SISUSB_PSEUDO_MMIO_BASE + 0x8570)) != 4)
	    return -EIO;
	}
      if (pass)
	break;
      if (io_outb (dev->fd, SIS_IO_DAC_RADDR, 0x00) < 0)
	return -EIO;
      for (int i = 0; i < 256; i++)
	for (int c = 0; c < 3; c++)
	  {
	    uint8_t v;
	    if (io_inb (dev->fd, SIS_IO_DAC_DATA, &v) < 0
		|| (v & 0x3f) != (uint8_t) ((255 - i) >> 2))
	      return -EIO;
	  }
    }
  return 0;
}

/* Load a ramp palette, each channel scaled about mid scale.  */
int
bigusbdac_set_clut_linear (bigusbdac_dev_t *dev,
			   double r_scale, double g_scale, double b_scale)
{
  uint8_t r[256], g[256], b[256];
  for (int i = 0; i < 256; i++)
    {
      double centered = (double) i - 128.0;
      int rv = (int) lrint (128.0 + centered * r_scale);
      int gv = (int) lrint (128.0 + centered * g_scale);
      int bv = (int) lrint (128.0 + centered * b_scale);
      r[i] = (uint8_t) (rv < 0 ? 0 : (rv > 255 ? 255 : rv));
      g[i] = (uint8_t) (gv < 0 ? 0 : (gv > 255 ? 255 : gv));
      b[i] = (uint8_t) (bv < 0 ? 0 : (bv > 255 ? 255 : bv));
    }
  return bigusbdac_set_clut_rgb (dev, r, g, b);
}

/* Load a 16x16 I/Q palette (I high nibble, Q low), rotated by PHASE_DEG
   and scaled by GAIN: red I, blue Q, green the envelope.  */
int
bigusbdac_set_clut_iq_cartesian (bigusbdac_dev_t *dev,
				 double phase_deg, double gain)
{
  uint8_t r[256], g[256], b[256];
  double rad = phase_deg * (M_PI / 180.0);
  double cp = cos (rad) * gain;
  double sp = sin (rad) * gain;

  for (int hi = 0; hi < 16; hi++)
    {
      double iv = ((double) hi - 7.5) / 7.5;
      for (int lo = 0; lo < 16; lo++)
	{
	  double qv = ((double) lo - 7.5) / 7.5;
	  double ir = iv * cp - qv * sp;
	  double qr = iv * sp + qv * cp;
	  double env = sqrt (iv * iv + qv * qv) / sqrt (2.0);
	  int idx = (hi << 4) | lo;
	  int rv = (int) lrint (128.0 + 125.0 * ir);
	  int bv = (int) lrint (128.0 + 125.0 * qr);
	  int gv = (int) lrint (255.0 * (env > 1.0 ? 1.0 : env));
	  r[idx] = (uint8_t) (rv < 0 ? 0 : (rv > 255 ? 255 : rv));
	  g[idx] = (uint8_t) (gv < 0 ? 0 : (gv > 255 ? 255 : gv));
	  b[idx] = (uint8_t) (bv < 0 ? 0 : (bv > 255 ? 255 : bv));
	}
    }
  return bigusbdac_set_clut_rgb (dev, r, g, b);
}

/* Set a HACTIVE x VACTIVE mode of BPP bits and unblank.  */
static int
program_crtc_and_mode (bigusbdac_dev_t *dev,
		       uint16_t hactive, uint16_t htotal,
		       uint16_t vactive, uint16_t vtotal,
		       uint16_t vrs, uint16_t vre, uint8_t bpp)
{
  int rc = 0;
  rc |= bigusbdac_write_sr (dev, 0x05, 0x86);

  /* VGA enable and the linear aperture.  */
  uint8_t vgaen = 0;
  if (io_inb (dev->fd, SIS_IO_VGAEN, &vgaen) == 0)
    (void) io_outb (dev->fd, SIS_IO_VGAEN, vgaen | 0x01);
  rc |= bigusbdac_write_sr (dev, 0x20, 0xa1);
  rc |= sr_andor (dev, 0x1e, 0xff, 0xda);

  /* Segment registers.  */
  (void) io_outb (dev->fd, 0x4bU, 0x00);
  (void) io_outb (dev->fd, 0x4dU, 0x00);
  rc |= bigusbdac_write_sr (dev, 0x1d, 0x00);

  /* Sequencer; SR01 = 0x21 blanks the screen meanwhile.  */
  rc |= bigusbdac_write_sr (dev, 0x00, 0x03);
  rc |= bigusbdac_write_sr (dev, 0x01, 0x21);
  rc |= bigusbdac_write_sr (dev, 0x02, 0x0f);
  rc |= bigusbdac_write_sr (dev, 0x03, 0x00);
  rc |= bigusbdac_write_sr (dev, 0x04, 0x0e);

  /* Attribute controller.  */
  uint8_t dummy;
  for (uint8_t i = 0; i <= 0x13; i++)
    {
      (void) io_inb (dev->fd, SIS_IO_INPSTAT1, &dummy);
      (void) io_outb (dev->fd, SIS_IO_AR, i);
      (void) io_outb (dev->fd, SIS_IO_AR,
		      (i < 16) ? i : (i == 0x10 ? 0x01 : 0x00));
    }
  (void) io_inb (dev->fd, SIS_IO_INPSTAT1, &dummy);
  (void) io_outb (dev->fd, SIS_IO_AR, 0x14);
  (void) io_outb (dev->fd, SIS_IO_AR, 0x00);
  (void) io_inb (dev->fd, SIS_IO_INPSTAT1, &dummy);
  (void) io_outb (dev->fd, SIS_IO_AR, 0x20);
  (void) io_inb (dev->fd, SIS_IO_INPSTAT1, &dummy);

  /* Graphics controller; GR05 = 0x40 (256 colour) in 8bpp only.  */
  uint8_t grc[9] = {
    0x00, 0x00, 0x00, 0x00, 0x00,
    (uint8_t) ((bpp == 8) ? 0x40 : 0x00),
    0x05, 0x0f, 0xff
  };
  for (uint8_t i = 0; i < 9; i++)
    {
      rc |= io_outb (dev->fd, SIS_IO_GR, i);
      rc |= io_outb (dev->fd, SIS_IO_GR + 1, grc[i]);
    }

  /* Clear the extended CRTC registers.  */
  for (uint8_t i = 0x0a; i <= 0x0e; i++)
    rc |= bigusbdac_write_sr (dev, i, 0x00);
  rc |= sr_andor (dev, 0x37, 0xfe, 0x00);

  uint8_t sr06_depth = (bpp == 32) ? 0x12
    : (bpp == 24) ? 0x0e : (bpp == 16) ? 0x0a : 0x02;
  rc |= sr_andor (dev, 0x06, 0xc0, sr06_depth);
  rc |= sr_andor (dev, 0x07, 0xfb, 0x00);
  rc |= sr_andor (dev, 0x31, 0xfb, 0x00);
  rc |= sr_andor (dev, 0x21, 0x1f, 0xa0);

  /* CRTC timing, in characters and lines.  */
  uint32_t ht = (htotal / 8U) - 5U;
  uint32_t hde = (hactive / 8U) - 1U;
  uint32_t hb_s = (hactive / 8U) - 1U;
  uint32_t hb_e = (htotal / 8U) - 1U;
  uint32_t hr_s = (hactive / 8U) + 1U;
  uint32_t hr_e = hr_s + 2U;
  if (hr_e > (htotal / 8U))
    hr_e = htotal / 8U;
  if (hr_s >= hr_e)
    hr_s = hactive / 8U;
  if (htotal == hactive)
    {
      /* No line blanking: blank start parked, hsync inside the line.  */
      uint32_t chars = htotal / 8U;
      hb_s = 0x1ffU;
      hb_e = 0x00U;
      hr_s = chars - 4U;
      hr_e = chars - 2U;
    }

  uint32_t vt = (uint32_t) vtotal - 2U;
  uint32_t vde = (uint32_t) vactive - 1U;
  uint32_t vb_s = (uint32_t) vactive - 1U;
  uint32_t vb_e = (uint32_t) vtotal - 2U;

  /* Unlock CR00-CR07.  */
  rc |= cr_andor (dev, 0x11, 0x7f, 0x00);
  rc |= bigusbdac_write_cr (dev, 0x00, (uint8_t) (ht & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x01, (uint8_t) (hde & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x02, (uint8_t) (hb_s & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x03, (uint8_t) (0x80U | (hb_e & 0x1fU)));
  rc |= bigusbdac_write_cr (dev, 0x04, (uint8_t) (hr_s & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x05, (uint8_t) ((((hb_e >> 5) & 1U) << 7)
						  | (hr_e & 0x1fU)));
  rc |= bigusbdac_write_cr (dev, 0x06, (uint8_t) (vt & 0xffU));

  uint8_t cr07 = (uint8_t) ((((vt >> 8) & 1U) << 0)
			    | (((vde >> 8) & 1U) << 1)
			    | (((vrs >> 8) & 1U) << 2)
			    | (((vb_s >> 8) & 1U) << 3)
			    | (1U << 4)
			    | (((vt >> 9) & 1U) << 5)
			    | (((vde >> 9) & 1U) << 6)
			    | (((vrs >> 9) & 1U) << 7));
  rc |= bigusbdac_write_cr (dev, 0x07, cr07);
  rc |= bigusbdac_write_cr (dev, 0x08, 0x00);
  rc |= bigusbdac_write_cr (dev, 0x09,
			    (uint8_t) (0x40U | (((vb_s >> 9) & 1U) << 5)));
  rc |= bigusbdac_write_cr (dev, 0x0a, 0x00);
  rc |= bigusbdac_write_cr (dev, 0x0b, 0x00);
  rc |= bigusbdac_write_cr (dev, 0x10, (uint8_t) (vrs & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x11, (uint8_t) (0x80U | (vre & 0x0fU)));
  rc |= bigusbdac_write_cr (dev, 0x12, (uint8_t) (vde & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x14, (bpp == 8) ? 0x40 : 0x4f);
  rc |= bigusbdac_write_cr (dev, 0x15, (uint8_t) (vb_s & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x16, (uint8_t) (vb_e & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x17, 0xa3);
  rc |= bigusbdac_write_cr (dev, 0x18, 0xff);
  rc |= bigusbdac_write_cr (dev, 0x19, 0x00);
  rc |= cr_andor (dev, 0x1a, 0xfc, 0x00);
  /* Line compare off.  */
  rc |= sr_andor (dev, 0x0f, 0xb7, 0x08);

  /* Overflow bits.  */
  uint8_t sr0a = (uint8_t) ((((vt >> 10) & 1U) << 0)
			    | (((vde >> 10) & 1U) << 1)
			    | (((vrs >> 10) & 1U) << 2)
			    | (((vb_s >> 10) & 1U) << 3)
			    | (((vb_e >> 8) & 1U) << 4)
			    | (((vre >> 4) & 1U) << 5));
  uint8_t sr0b = (uint8_t) ((((ht >> 8) & 1U) << 0)
			    | (((hde >> 8) & 1U) << 2)
			    | (((hb_s >> 8) & 1U) << 4)
			    | (((hr_s >> 8) & 1U) << 6));
  uint8_t sr0c = (uint8_t) ((((hb_e >> 6) & 3U) << 0)
			    | (((hr_e >> 5) & 1U) << 2));

  rc |= bigusbdac_write_sr (dev, 0x0a, sr0a);
  rc |= bigusbdac_write_sr (dev, 0x0b, sr0b);
  rc |= bigusbdac_write_sr (dev, 0x0c, sr0c);

  /* Pitch and FIFO threshold, after the SR0E clear above.  */
  uint32_t pitch = (uint32_t) hactive * (uint32_t) (bpp / 8U);
  uint32_t du = pitch / 8U;
  rc |= bigusbdac_write_cr (dev, 0x13, (uint8_t) (du & 0xffU));
  rc |= sr_andor (dev, 0x0e, 0xf0, (uint8_t) ((du >> 8) & 0x0fU));

  uint32_t du_sh = du << 5;
  uint32_t sr10 = ((du_sh >> 8) & 0xffU) + ((du_sh & 0xffU) ? 1U : 0U) + 1U;
  if (sr10 > 255U)
    sr10 = 255U;
  rc |= bigusbdac_write_sr (dev, 0x10, (uint8_t) sr10);

  rc |= sr_andor (dev, 0x3d, 0xfe, 0x00);
  rc |= bigusbdac_write_sr (dev, 0x08, 0x34);
  rc |= sr_andor (dev, 0x09, 0xf0, 0x00);
  rc |= sr_andor (dev, 0x3d, 0xff, 0x01);

  uint8_t cr31 = 0;
  (void) bigusbdac_read_cr (dev, 0x31, &cr31);
  rc |= bigusbdac_write_cr (dev, 0x52, (cr31 & 0x40) ? 0x2c : 0x6c);

  /* Start address 0.  */
  rc |= bigusbdac_write_cr (dev, 0x0c, 0x00);
  rc |= bigusbdac_write_cr (dev, 0x0d, 0x00);
  rc |= bigusbdac_write_sr (dev, 0x0d, 0x00);
  rc |= sr_andor (dev, 0x37, 0xfe, 0x00);

  /* PEL mask, DAC on, DPMS on, unblank.  */
  rc |= io_outb (dev->fd, SIS_IO_PELMASK, 0xff);
  rc |= cr_andor (dev, 0x63, 0xbf, 0x00);
  rc |= sr_andor (dev, 0x1f, 0x3f, 0x00);
  rc |= sr_andor (dev, 0x01, 0xdf, 0x00);

  dev->hactive = hactive;
  dev->htotal = htotal;
  dev->vactive = vactive;
  dev->vtotal = vtotal;
  dev->bpp = bpp;
  return rc;
}

/* Set up page-flipped streaming of FRAME_SAMPLES-sample frames in MODE.  */
int
bigusbdac_configure_stream (bigusbdac_dev_t *dev,
			    enum bigusbdac_mode mode,
			    double target_sample_rate_hz,
			    uint32_t frame_samples, int allow_overdrive)
{
  if (!dev)
    return -EINVAL;

  uint8_t bpp = 8;
  if (mode == BIGUSBDAC_MODE_STREAM_RGB16
      || mode == BIGUSBDAC_MODE_CYCLIC_RGB16)
    bpp = 16;
  else if (mode == BIGUSBDAC_MODE_STREAM_RGB24
	   || mode == BIGUSBDAC_MODE_CYCLIC_RGB24)
    bpp = 24;
  else if (mode == BIGUSBDAC_MODE_STREAM_BGRX32
	   || mode == BIGUSBDAC_MODE_CYCLIC_BGRX32)
    bpp = 32;

  if (frame_samples == 0)
    frame_samples = 1280U * 1024U;

  /* 2560 wide, height a multiple of 32, 18 blank lines.  */
  uint16_t hact = 2560U;
  uint32_t vact32 = (frame_samples + hact - 1U) / hact;
  if (vact32 < 32U)
    vact32 = 32U;
  vact32 = (vact32 + 31U) & ~31U;
  if (vact32 > 2016U)
    vact32 = 2016U;
  uint16_t vact = (uint16_t) vact32;
  uint16_t htot = (uint16_t) (hact + 32U);

  uint16_t vtot = (uint16_t) (vact + 18U);
  uint16_t vrs = (uint16_t) (vact + 1U);
  uint16_t vre = (uint16_t) (vact + 17U);

  size_t frame_bytes = (size_t) hact * (size_t) vact * (size_t) (bpp / 8U);
  if (frame_bytes <= (4U * 1024U * 1024U))
    {
      dev->num_banks = 4;
      dev->bank_stride = 4U * 1024U * 1024U;
    }
  else if (frame_bytes <= (8U * 1024U * 1024U))
    {
      dev->num_banks = 2;
      dev->bank_stride = 8U * 1024U * 1024U;
    }
  else
    {
      return -ENOSPC;
    }

  struct bigusbdac_pll pll;
  int rc = bigusbdac_calc_pll (target_sample_rate_hz, allow_overdrive, &pll);
  if (rc < 0)
    return rc;

  rc |= program_crtc_and_mode (dev, hact, htot, vact, vtot, vrs, vre, bpp);
  rc |= apply_pll_hw (dev, &pll);
  if (mode == BIGUSBDAC_MODE_STREAM_8BPP)
    rc |= bigusbdac_set_clut_linear (dev, 1.0, 1.0, 1.0);
  else if (mode == BIGUSBDAC_MODE_STREAM_IQ_CLUT)
    rc |= bigusbdac_set_clut_iq_cartesian (dev, 0.0, 1.0);

  /* Leave the SR index at 0x0d, so a flip is one write.  */
  rc |= io_outb (dev->fd, SIS_IO_SR, 0x0d);

  dev->mode = mode;
  dev->cur_bank = 0;
  dev->stream_primed = 0;
  dev->frame_period_s = ((double) htot * (double) vtot) / pll.pixel_hz;
  return rc;
}

/* Wait up to TIMEOUT_S for vsync to rise; put the time in *OUT_T.  */
static int
wait_vsync_rising (bigusbdac_dev_t *dev, double timeout_s,
		   int accept_in_pulse, double *out_t)
{
  double t_end = monotonic_sec () + timeout_s;
  uint8_t st = 0;
  int saw_low = 0;
  int first = 1;

  while (monotonic_sec () < t_end)
    {
      int rc = io_inb (dev->fd, SIS_IO_INPSTAT1, &st);
      if (rc < 0)
	return rc;
      if (!(st & 0x08))
	{
	  saw_low = 1;
	  break;
	}
      /* Already in a pulse at the first read: take that as the edge.  */
      if (first && accept_in_pulse)
	{
	  if (out_t)
	    *out_t = monotonic_sec ();
	  return 0;
	}
      first = 0;
    }
  if (!saw_low)
    return -ETIMEDOUT;

  while (monotonic_sec () < t_end)
    {
      int rc = io_inb (dev->fd, SIS_IO_INPSTAT1, &st);
      if (rc < 0)
	return rc;
      if (st & 0x08)
	{
	  if (out_t)
	    *out_t = monotonic_sec ();
	  return 0;
	}
    }
  return -ETIMEDOUT;
}

/* Wait for vsync, write FRAME_DATA to the next bank and flip to it.  */
int
bigusbdac_stream_frame (bigusbdac_dev_t *dev,
			const void *frame_data, size_t frame_bytes)
{
  if (!dev || !frame_data)
    return -EINVAL;

  size_t expected =
    (size_t) dev->hactive * (size_t) dev->vactive * (size_t) (dev->bpp / 8U);
  if (frame_bytes > expected)
    frame_bytes = expected;

  /* Wait for the vsync that shows the last flip.  */
  double now = monotonic_sec ();
  double timeout =
    dev->stream_primed ? (dev->frame_period_s * 1.5 + 0.02) : 0.25;
  /* A pulse in progress is new only if the last was long ago.  */
  int accept_in_pulse = (dev->stream_primed
			 && (now - dev->last_vsync_s)
			 > 0.5 * dev->frame_period_s);
  double vs_t = 0.0;
  int vrc = wait_vsync_rising (dev, timeout, accept_in_pulse, &vs_t);
  if (vrc == -ETIMEDOUT)
    {
      /* Missed it; carry on, the repeat is counted below.  */
      vs_t = monotonic_sec ();
    }
  else if (vrc < 0)
    {
      return vrc;
    }

  /* Count extra vsyncs since the last flip as underflows.  */
  if (dev->stream_primed && dev->frame_period_s > 0.0)
    {
      long long periods =
	llround ((vs_t - dev->last_vsync_s) / dev->frame_period_s);
      if (periods > 1)
	dev->underflows += (uint32_t) (periods - 1);
    }
  dev->last_vsync_s = vs_t;
  dev->stream_primed = 1;

  uint8_t next_bank = (uint8_t) ((dev->cur_bank + 1U) % dev->num_banks);
  uint32_t vram_off = (uint32_t) next_bank * dev->bank_stride;

  ssize_t w = bigusbdac_vram_write (dev, vram_off, frame_data, frame_bytes);
  if (w < 0)
    return (int) w;

  /* Flip: one byte to SR0D, latched at the next vsync.  */
  uint8_t sr0d_val = (uint8_t) ((vram_off >> 2) >> 16);
  int rc = io_outb (dev->fd, SIS_IO_SR + 1, sr0d_val);
  if (rc < 0)
    return rc;

  dev->cur_bank = next_bank;
  dev->tx_frames++;
  return 0;
}

/* Return the count of repeated frames or late ring writes.  */
uint32_t
bigusbdac_get_underflows (bigusbdac_dev_t *dev)
{
  return dev ? dev->underflows : 0U;
}

/* Return the active fraction of the frame.  */
double
bigusbdac_get_stream_duty (bigusbdac_dev_t *dev)
{
  if (!dev || !dev->htotal || !dev->vtotal)
    return 1.0;
  return ((double) dev->hactive * (double) dev->vactive)
    / ((double) dev->htotal * (double) dev->vtotal);
}

/* Load SAMPLES into SDRAM, repeated to fill a frame, and replay them.  */
int
bigusbdac_start_cyclic (bigusbdac_dev_t *dev,
			enum bigusbdac_mode mode,
			double target_dac_hz,
			const void *samples,
			size_t num_samples,
			int allow_overdrive,
			double *actual_dac_hz, size_t *actual_samples)
{
  if (!dev || !samples || num_samples == 0)
    return -EINVAL;

  /* Widest line per depth for 2016 lines in 16 MB.  */
  uint8_t bpp = 8;
  uint16_t max_h = 3840U;
  if (mode == BIGUSBDAC_MODE_CYCLIC_RGB16)
    {
      bpp = 16;
      max_h = 3840U;
    }
  else if (mode == BIGUSBDAC_MODE_CYCLIC_RGB24
	   || mode == BIGUSBDAC_MODE_STREAM_RGB24)
    {
      bpp = 24;
      max_h = 2560U;
    }
  else if (mode == BIGUSBDAC_MODE_CYCLIC_BGRX32
	   || mode == BIGUSBDAC_MODE_STREAM_BGRX32)
    {
      bpp = 32;
      max_h = 2048U;
    }

  size_t bytes_per_px = bpp / 8U;
  size_t max_total_px = dev->vram_bytes / bytes_per_px;
  if (max_total_px > (size_t) max_h * 2016U)
    max_total_px = (size_t) max_h * 2016U;

  /* Repeat a short waveform to at least 512k samples.  */
  size_t target_px = num_samples;
  if (target_px > max_total_px)
    target_px = max_total_px;
  if (target_px < 524288U)
    {
      size_t reps = (524288U + target_px - 1U) / target_px;
      if (target_px * reps <= max_total_px)
	target_px *= reps;
    }

  /* A small frame is about twice as wide as high.  */
  uint16_t hact = max_h;
  if (target_px < (size_t) max_h * 64U)
    {
      uint32_t h_try = (uint32_t) sqrt ((double) target_px * 2.0);
      h_try = (h_try + 31U) & ~31U;
      if (h_try < 256U)
	h_try = 256U;
      if (h_try > max_h)
	h_try = max_h;
      hact = (uint16_t) h_try;
    }
  uint32_t vact32 = (uint32_t) ((target_px + hact - 1U) / hact);
  vact32 = (vact32 + 31U) & ~31U;
  if (vact32 < 32U)
    vact32 = 32U;
  if (vact32 > 2016U)
    vact32 = 2016U;
  uint16_t vact = (uint16_t) vact32;

  /* 32 px and 32 lines of blanking, 30 lines of vsync.  */
  uint16_t htot = (uint16_t) (hact + 32U);
  uint16_t vtot = (uint16_t) (vact + 32U);
  uint16_t vrs = (uint16_t) (vact + 1U);
  uint16_t vre = (uint16_t) (vact + 31U);

  struct bigusbdac_pll pll;
  int rc = bigusbdac_calc_pll (target_dac_hz, allow_overdrive, &pll);
  if (rc < 0)
    return rc;

  size_t frame_px = (size_t) hact * (size_t) vact;
  size_t frame_bytes = frame_px * bytes_per_px;
  uint8_t *vram_img = malloc (frame_bytes);
  if (!vram_img)
    return -ENOMEM;

  /* Repeat the waveform over the whole frame.  */
  size_t src_bytes = num_samples * bytes_per_px;
  size_t copied = 0;
  while (copied < frame_bytes)
    {
      size_t chunk = frame_bytes - copied;
      if (chunk > src_bytes)
	chunk = src_bytes;
      memcpy (vram_img + copied, samples, chunk);
      copied += chunk;
    }

  rc |= program_crtc_and_mode (dev, hact, htot, vact, vtot, vrs, vre, bpp);
  rc |= apply_pll_hw (dev, &pll);
  if (bpp == 8 && mode != BIGUSBDAC_MODE_STREAM_IQ_CLUT)
    rc |= bigusbdac_set_clut_linear (dev, 1.0, 1.0, 1.0);

  rc |= io_outb (dev->fd, SIS_IO_SR, 0x0d);
  if (rc == 0)
    {
      ssize_t w = bigusbdac_vram_write (dev, 0, vram_img, frame_bytes);
      if (w < 0)
	rc = (int) w;
      /* A read flushes the queued writes.  */
      uint8_t dummy;
      (void) io_inb (dev->fd, SIS_IO_INPSTAT1, &dummy);
    }
  free (vram_img);

  dev->mode = mode;
  dev->tx_frames += 1;
  if (actual_dac_hz)
    *actual_dac_hz = pll.pixel_hz;
  if (actual_samples)
    *actual_samples = frame_px;
  return rc;
}

/* Blank the output and put the DACs in DPMS off.  */
int
bigusbdac_stop (bigusbdac_dev_t *dev)
{
  if (!dev || dev->fd < 0)
    return -EINVAL;
  int rc = 0;
  rc |= sr_andor (dev, 0x01, 0xff, 0x20);
  rc |= sr_andor (dev, 0x1f, 0xff, 0xc0);
  dev->stream_primed = 0;
  return rc;
}

/* Fill INFO from DEV and the chip's registers.  */
int
bigusbdac_get_info (bigusbdac_dev_t *dev, struct bigusbdac_hw_info *info)
{
  if (!dev || !info)
    return -EINVAL;
  memset (info, 0, sizeof (*info));
  snprintf (info->devnode, sizeof (info->devnode), "%s", dev->devnode);
  info->minor = dev->minor;
  info->vram_bytes = dev->vram_bytes;
  info->tx_bytes = dev->tx_bytes;
  info->tx_frames = dev->tx_frames;
  info->underflows = dev->underflows;

  uint32_t pci00 = 0, pci08 = 0;
  if (bigusbdac_read_pci32 (dev, 0x00, &pci00) == 0)
    {
      info->pci_vendor = (uint16_t) (pci00 & 0xffffU);
      info->pci_device = (uint16_t) (pci00 >> 16);
    }
  if (bigusbdac_read_pci32 (dev, 0x08, &pci08) == 0)
    info->pci_rev = (uint8_t) (pci08 & 0xffU);

  uint8_t sr01 = 0, sr06 = 0, sr07 = 0, sr14 = 0, sr15 = 0, sr1f = 0;
  uint8_t sr28 = 0, sr29 = 0, sr2b = 0, sr2c = 0, sr2e = 0, sr2f = 0;
  uint8_t sr0a = 0, sr0b = 0;
  uint8_t cr00 = 0, cr01 = 0, cr06 = 0, cr07 = 0, cr12 = 0;

  (void) bigusbdac_read_sr (dev, 0x01, &sr01);
  (void) bigusbdac_read_sr (dev, 0x06, &sr06);
  (void) bigusbdac_read_sr (dev, 0x07, &sr07);
  (void) bigusbdac_read_sr (dev, 0x0a, &sr0a);
  (void) bigusbdac_read_sr (dev, 0x0b, &sr0b);
  (void) bigusbdac_read_sr (dev, 0x14, &sr14);
  (void) bigusbdac_read_sr (dev, 0x15, &sr15);
  (void) bigusbdac_read_sr (dev, 0x1f, &sr1f);
  (void) bigusbdac_read_sr (dev, 0x28, &sr28);
  (void) bigusbdac_read_sr (dev, 0x29, &sr29);
  (void) bigusbdac_read_sr (dev, 0x2b, &sr2b);
  (void) bigusbdac_read_sr (dev, 0x2c, &sr2c);
  (void) bigusbdac_read_sr (dev, 0x2e, &sr2e);
  (void) bigusbdac_read_sr (dev, 0x2f, &sr2f);

  (void) bigusbdac_read_cr (dev, 0x00, &cr00);
  (void) bigusbdac_read_cr (dev, 0x01, &cr01);
  (void) bigusbdac_read_cr (dev, 0x06, &cr06);
  (void) bigusbdac_read_cr (dev, 0x07, &cr07);
  (void) bigusbdac_read_cr (dev, 0x12, &cr12);

  info->ram_bus_bits = (sr15 & 0x10) ? 32 : ((sr14 & 0x02) ? 128 : 64);
  info->mclk_hz = decode_sis_pll (sr28, sr29);
  info->eclk_hz = decode_sis_pll (sr2e, sr2f);
  double raw_vclk = decode_sis_pll (sr2b, sr2c);
  info->vclk_hz = (sr01 & 0x08) ? (raw_vclk * 0.5) : raw_vclk;

  uint32_t ht = ((uint32_t) cr00 | (((uint32_t) sr0b & 0x01U) << 8)) + 5U;
  uint32_t hde = ((uint32_t) cr01
		  | ((((uint32_t) sr0b >> 2) & 0x01U) << 8)) + 1U;
  uint32_t vt = ((uint32_t) cr06
		 | (((uint32_t) cr07 & 0x01U) << 8)
		 | ((((uint32_t) cr07 >> 5) & 0x01U) << 9)
		 | (((uint32_t) sr0a & 0x01U) << 10)) + 2U;
  uint32_t vde = ((uint32_t) cr12
		  | ((((uint32_t) cr07 >> 1) & 0x01U) << 8)
		  | ((((uint32_t) cr07 >> 6) & 0x01U) << 9)
		  | ((((uint32_t) sr0a >> 1) & 0x01U) << 10)) + 1U;

  info->htotal = (uint16_t) (ht * 8U);
  info->hactive = (uint16_t) (hde * 8U);
  info->vtotal = (uint16_t) vt;
  info->vactive = (uint16_t) vde;

  uint8_t depth_code = (sr06 >> 2) & 0x07U;
  info->bpp = (depth_code == 4) ? 32
    : (depth_code == 3) ? 24
    : (depth_code == 2) ? 16 : (depth_code == 1) ? 15 : 8;

  info->lut_8bit_enabled = (info->bpp >= 24 && (sr07 & 0x04) == 0)
    ? 1 : ((sr07 & 0x04) ? 1 : 0);
  info->dpms_active = ((sr01 & 0x20) == 0 && (sr1f & 0xc0) == 0) ? 1 : 0;

  if (info->htotal > 0 && info->vtotal > 0)
    {
      double duty = ((double) info->hactive * (double) info->vactive)
	/ ((double) info->htotal * (double) info->vtotal);
      info->duty_cycle_pct = duty * 100.0;
      info->eff_sample_rate_hz = info->vclk_hz * duty;
    }
  return 0;
}

/* Estimate vsync rate, pixel clock and duty from INPSTAT1 over WINDOW_S.  */
int
bigusbdac_measure_clocks (bigusbdac_dev_t *dev, double window_s,
			  double *vsync_hz, double *measured_vclk_hz,
			  double *active_duty_pct)
{
  if (!dev || dev->fd < 0)
    return -EINVAL;
  if (window_s < 0.05)
    window_s = 0.25;

  struct bigusbdac_hw_info info;
  if (bigusbdac_get_info (dev, &info) < 0)
    return -EIO;

  double t_start = monotonic_sec ();
  double t_end = t_start + window_s;
  double edge_t[256];
  uint32_t edges = 0, polls = 0, blank_hits = 0;
  int prev_vs = -1;

  while (monotonic_sec () < t_end)
    {
      uint8_t st = 0;
      if (io_inb (dev->fd, SIS_IO_INPSTAT1, &st) < 0)
	return -EIO;
      double now = monotonic_sec ();
      polls++;
      if (st & 0x01)
	blank_hits++;
      int cur_vs = (st & 0x08) ? 1 : 0;
      if (prev_vs == 0 && cur_vs == 1)
	{
	  if (edges < 256U)
	    edge_t[edges] = now;
	  edges++;
	}
      prev_vs = cur_vs;
    }

  double v_hz = 0.0;
  uint32_t n_rec = (edges < 256U) ? edges : 256U;
  if (n_rec >= 2)
    {
      /* Pulses can be missed, so count the span in shortest gaps.  */
      double min_dt = 1e9;
      for (uint32_t i = 1; i < n_rec; i++)
	{
	  double dt = edge_t[i] - edge_t[i - 1U];
	  if (dt > 0.001 && dt < min_dt)
	    min_dt = dt;
	}
      double span = edge_t[n_rec - 1U] - edge_t[0];
      if (min_dt < 1e8 && span > 0.0)
	{
	  long long total_cycles = llround (span / min_dt);
	  if (total_cycles < 1)
	    total_cycles = 1;
	  v_hz = (double) total_cycles / span;
	}
    }
  else if (n_rec == 1)
    {
      v_hz = 1.0 / window_s;
    }

  if (vsync_hz)
    *vsync_hz = v_hz;
  if (measured_vclk_hz)
    *measured_vclk_hz = v_hz * (double) info.htotal * (double) info.vtotal;
  if (active_duty_pct)
    *active_duty_pct =
      polls ? (100.0 * (1.0 - (double) blank_hits / (double) polls)) : 0.0;

  /* Restore the SR index for streaming.  */
  (void) io_outb (dev->fd, SIS_IO_SR, 0x0d);
  return (edges > 0) ? 0 : -ETIMEDOUT;
}

/* Ring streaming: one frame at VRAM 0, never flipped, written just ahead
   of the beam, whose place comes from the pixel clock and vsync.  */

/* Wait until T_END for vsync to fall; put the time in *T_EDGE.  */
static int
ring_wait_vsync_fall (bigusbdac_dev_t *dev, double t_end, double *t_edge)
{
  uint8_t st = 0;
  int saw_high = 0;
  while (monotonic_sec () < t_end)
    {
      int rc = io_inb (dev->fd, SIS_IO_INPSTAT1, &st);
      if (rc < 0)
	return rc;
      if (st & 0x08)
	{
	  saw_high = 1;
	}
      else if (saw_high)
	{
	  *t_edge = monotonic_sec ();
	  return 0;
	}
    }
  return -ETIMEDOUT;
}

/* Sleep until monotonic time T.  */
static void
ring_sleep_until (double t)
{
  double now = monotonic_sec ();
  if (t <= now)
    return;
  struct timespec ts;
  ts.tv_sec = (time_t) t;
  ts.tv_nsec = (long) ((t - (double) ts.tv_sec) * 1e9);
  if (ts.tv_nsec >= 1000000000L)
    {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000L;
    }
  clock_nanosleep (CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
}

/* Cut the blanking of the running raster to HTOT - HACT px and VTOT - VACT
   lines, blank start parked and hsync at the end of the line.  */
static int
ring_set_min_blanking (bigusbdac_dev_t *dev, uint32_t hact, uint32_t htot,
		       uint32_t vact, uint32_t vtot)
{
  uint32_t tchars = htot / 8U;
  uint32_t ht = tchars - 5U, hde = hact / 8U - 1U;
  uint32_t hb_s = 0x1ffU, hb_e = 0x00U;
  uint32_t hr_s = tchars - 3U, hr_e = tchars - 1U;
  uint32_t vde = vact - 1U, vb_s = 0x7ffU, vb_e = 0x000U;
  uint8_t cr11 = 0, cr07 = 0, cr09 = 0, sr0a = 0;
  int rc = bigusbdac_read_cr (dev, 0x11, &cr11);
  rc |= bigusbdac_read_cr (dev, 0x07, &cr07);
  rc |= bigusbdac_read_cr (dev, 0x09, &cr09);
  rc |= bigusbdac_read_sr (dev, 0x0a, &sr0a);
  /* Unlock CR00-CR07.  */
  rc |= bigusbdac_write_cr (dev, 0x11, (uint8_t) (cr11 & 0x7fU));

  /* Horizontal.  */
  rc |= bigusbdac_write_cr (dev, 0x00, (uint8_t) (ht & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x01, (uint8_t) (hde & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x02, (uint8_t) (hb_s & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x03, (uint8_t) (0x80U | (hb_e & 0x1fU)));
  rc |= bigusbdac_write_cr (dev, 0x04, (uint8_t) (hr_s & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x05, (uint8_t) ((((hb_e >> 5) & 1U) << 7)
						  | (hr_e & 0x1fU)));
  rc |= bigusbdac_write_sr (dev, 0x0b,
			    (uint8_t) ((((ht >> 8) & 1U) << 0)
				       | (((hde >> 8) & 1U) << 2)
				       | (((hb_s >> 8) & 1U) << 4)
				       | (((hr_s >> 8) & 1U) << 6)));
  rc |= bigusbdac_write_sr (dev, 0x0c,
			    (uint8_t) ((((hb_e >> 6) & 3U) << 0)
				       | (((hr_e >> 5) & 1U) << 2)));

  /* Vertical display end and parked blank start; total and sync stay.  */
  cr07 = (uint8_t) ((cr07 & ~((1U << 1) | (1U << 6) | (1U << 3)))
		    | (((vde >> 8) & 1U) << 1) | (((vde >> 9) & 1U) << 6)
		    | (((vb_s >> 8) & 1U) << 3));
  cr09 = (uint8_t) ((cr09 & ~(1U << 5)) | (((vb_s >> 9) & 1U) << 5));
  sr0a = (uint8_t) ((sr0a & ~((1U << 1) | (1U << 3) | (1U << 4)))
		    | (((vde >> 10) & 1U) << 1) | (((vb_s >> 10) & 1U) << 3)
		    | (((vb_e >> 8) & 1U) << 4));
  rc |= bigusbdac_write_cr (dev, 0x07, cr07);
  rc |= bigusbdac_write_cr (dev, 0x09, cr09);
  rc |= bigusbdac_write_sr (dev, 0x0a, sr0a);
  rc |= bigusbdac_write_cr (dev, 0x12, (uint8_t) (vde & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x15, (uint8_t) (vb_s & 0xffU));
  rc |= bigusbdac_write_cr (dev, 0x16, (uint8_t) (vb_e & 0xffU));
  /* Lock again.  */
  rc |= bigusbdac_write_cr (dev, 0x11, cr11);
  rc |= io_outb (dev->fd, SIS_IO_SR, 0x0d);
  dev->hactive = (uint16_t) hact;
  dev->htotal = (uint16_t) htot;
  dev->vactive = (uint16_t) vact;
  dev->vtotal = (uint16_t) vtot;
  return rc;
}

/* Set up ring streaming of HACT x VACT at RATE_HZ, locked to vsync.  */
int
bigusbdac_ring_configure (bigusbdac_dev_t *dev, enum bigusbdac_mode mode,
			  double rate_hz, uint32_t hact, uint32_t vact,
			  uint32_t vblank, uint32_t hblank,
			  int allow_overdrive)
{
  if (!dev)
    return -EINVAL;
  uint8_t bpp = (mode == BIGUSBDAC_MODE_STREAM_RGB16) ? 16
    : (mode == BIGUSBDAC_MODE_STREAM_8BPP) ? 8 : 0;
  if (!bpp)
    return -EINVAL;
  hact &= ~7U;
  /* The chip needs a blank line a frame.  */
  if (vblank < 1U)
    vblank = 1U;
  if (hact < 256U || hact + hblank > 4088U || vact < 64U
      || vact + vblank > 2049U)
    return -EINVAL;
  if ((size_t) hact * vact * (bpp / 8U) > dev->vram_bytes)
    return -ENOSPC;

  hblank &= ~7U;
  /* And a blank character a line.  */
  if (hblank < 8U)
    hblank = 8U;
  /* Below 32 px or 3 lines, start normal and shrink once locked.  */
  int minimal = (hblank < 32U || vblank < 3U);
  uint32_t vtot_final = vact + vblank;
  uint32_t htot_final = hact + hblank;
  uint16_t vact_prog =
    minimal ? (uint16_t) (vtot_final - 3U) : (uint16_t) vact;
  uint16_t htot = minimal ? (uint16_t) (hact + 32U) : (uint16_t) htot_final;
  uint16_t vtot = (uint16_t) vtot_final;
  uint16_t vrs = (uint16_t) (vact_prog + 1U);
  uint16_t vre = (uint16_t) (vtot - 1U);

  struct bigusbdac_pll pll;
  int rc = bigusbdac_calc_pll (rate_hz, allow_overdrive, &pll);
  if (rc < 0)
    return rc;
  rc |= program_crtc_and_mode (dev, (uint16_t) hact, htot, vact_prog, vtot,
			       vrs, vre, bpp);
  rc |= apply_pll_hw (dev, &pll);
  if (bpp == 8)
    rc |= bigusbdac_set_clut_linear (dev, 1.0, 1.0, 1.0);
  if (rc < 0)
    return rc;

  /* Zero the frame before going live.  */
  size_t fb = (size_t) hact * vact * (bpp / 8U);
  uint8_t *z = calloc (1, 4U * 1024U * 1024U);
  if (!z)
    return -ENOMEM;
  for (size_t off = 0; off < fb; off += 4U * 1024U * 1024U)
    {
      size_t n = fb - off < 4U * 1024U * 1024U ? fb - off : 4U * 1024U * 1024U;
      if (bigusbdac_vram_write (dev, (uint32_t) off, z, n) < 0)
	{
	  free (z);
	  return -EIO;
	}
    }
  free (z);
  (void) io_outb (dev->fd, SIS_IO_SR, 0x0d);

  dev->mode = mode;
  dev->num_banks = 1;
  dev->bank_stride = 0;
  dev->cur_bank = 0;
  dev->stream_primed = 0;
  dev->frame_period_s = ((double) htot * (double) vtot) / pll.pixel_hz;
  dev->ring_active = 1;
  dev->ring_started = 0;
  dev->ring_bpp_bytes = bpp / 8U;
  dev->ring_frame_samples = hact * vact;
  dev->ring_pos = 0;
  dev->ring_line_s = (double) htot / pll.pixel_hz;
  dev->ring_pix_s = 1.0 / pll.pixel_hz;
  dev->ring_vs_to_fs = (double) (vtot - vrs) * dev->ring_line_s;
  dev->ring_pulse_s = (double) (vre - vrs) * dev->ring_line_s;
  dev->ring_fall_to_fs = (double) (vtot - vre) * dev->ring_line_s;
  dev->ring_debug = getenv ("BIGUSBDAC_RING_DEBUG") ? 1 : 0;
  dev->ring_min_lead_s = 1e9;
  dev->ring_resyncs = 0;
  dev->underflows = 0;

  /* Anchor the timeline on a vsync fall.  */
  double te = 0.0;
  rc = ring_wait_vsync_fall (dev,
			     monotonic_sec () + 3.0 * dev->frame_period_s
			     + 0.1, &te);
  if (rc < 0)
    return rc;
  dev->ring_t_fs0 = te + dev->ring_fall_to_fs;

  if (minimal)
    {
      /* Now shrink the blanking and anchor again.  */
      rc = ring_set_min_blanking (dev, hact, htot_final, vact, vtot_final);
      if (rc < 0)
	return rc;
      htot = (uint16_t) htot_final;
      dev->ring_frame_samples = hact * vact;
      dev->frame_period_s = ((double) htot * (double) vtot) / pll.pixel_hz;
      dev->ring_line_s = (double) htot / pll.pixel_hz;
      dev->ring_vs_to_fs = (double) (vtot - vrs) * dev->ring_line_s;
      dev->ring_pulse_s = (double) (vre - vrs) * dev->ring_line_s;
      dev->ring_fall_to_fs = (double) (vtot - vre) * dev->ring_line_s;
      rc = ring_wait_vsync_fall (dev,
				 monotonic_sec () + 3.0 * dev->frame_period_s
				 + 0.1, &te);
      if (rc < 0)
	return rc;
      dev->ring_t_fs0 = te + dev->ring_fall_to_fs;
    }
  dev->ring_last_sync_k = 0;
  dev->ring_last_try_k = 0;
  dev->ring_miss_run = 0;
  return 0;
}

/* Return how far either side of the predicted vsync fall to look.  */
static double
ring_resync_window (const bigusbdac_dev_t *dev)
{
  return dev->ring_miss_run >= 4 ? 0.004 : 0.0015;
}

/* Re-anchor the timeline on the vsync fall just before frame K.  */
static void
ring_try_resync (bigusbdac_dev_t *dev, long long k)
{
  double P = dev->frame_period_s;
  double tf = dev->ring_t_fs0 + (double) k * P - dev->ring_fall_to_fs;
  double win = ring_resync_window (dev);
  dev->ring_last_try_k = k;
  ring_sleep_until (tf - win);
  double te = 0.0, t, t0 = monotonic_sec ();
  int wrc = -ETIMEDOUT, saw_high = 0, prev = -1, tl = 0;
  char tr[256];
  uint8_t st;
  tr[0] = 0;
  while ((t = monotonic_sec ()) < tf + win + 0.001)
    {
      if (io_inb (dev->fd, SIS_IO_INPSTAT1, &st) < 0)
	break;
      int v = (st >> 3) & 1;
      if (dev->ring_debug && v != prev && tl < 200)
	tl += snprintf (tr + tl, sizeof (tr) - (size_t) tl, " %d@%+.2f",
			v, (t - tf) * 1e3);
      prev = v;
      if (v)
	{
	  saw_high = 1;
	}
      else if (saw_high)
	{
	  te = t;
	  wrc = 0;
	  break;
	}
    }
  if (wrc == 0)
    {
      /* When frame K really began.  */
      double fs_new = te + dev->ring_fall_to_fs;
      double err = fs_new - (dev->ring_t_fs0 + (double) k * P);
      long long dk = k - dev->ring_last_sync_k;
      if (dk >= 1 && dk <= 16 && fabs (err) < 0.0003)
	{
	  /* Nudge the period a little.  */
	  double newP = P + 0.1 * err / (double) dk;
	  if (fabs (newP - P) < 0.0005 * P)
	    dev->frame_period_s = newP;
	}
      if (dev->ring_debug)
	fprintf (stderr,
		 "\n[ring resync k=%lld] err %+.3f ms, period %.4f ms\n", k,
		 err * 1e3, dev->frame_period_s * 1e3);
      dev->ring_t_fs0 = fs_new - (double) k * dev->frame_period_s;
      dev->ring_last_sync_k = k;
      dev->ring_miss_run = 0;
      dev->ring_resyncs++;
    }
  else
    {
      dev->ring_miss_run++;
      if (dev->ring_debug)
	fprintf (stderr,
		 "\n[ring resync k=%lld] no falling edge in +-%.1f ms window"
		 " (start %+.2f ms):%s\n", k, win * 1e3, (t0 - tf) * 1e3, tr);
    }
}

/* Write N SAMPLES at the ring position once the beam is LEAD_S away.  */
int
bigusbdac_ring_write (bigusbdac_dev_t *dev, const void *samples, uint32_t n,
		      double lead_s, double *out_lead_s)
{
  if (!dev || !dev->ring_active || !samples)
    return -EINVAL;
  const uint64_t FS = dev->ring_frame_samples;
  const uint32_t hact = dev->hactive;
  double P = dev->frame_period_s;

  if (!dev->ring_started)
    {
      /* Start at the first frame LEAD_S or more from now.  */
      double now = monotonic_sec ();
      long long k0 = (long long) ceil ((now + lead_s - dev->ring_t_fs0) / P);
      if (k0 < 1)
	k0 = 1;
      dev->ring_pos = (uint64_t) k0 * FS;
      dev->ring_started = 1;
    }

  uint64_t G = dev->ring_pos;
  long long k = (long long) (G / FS);
  uint32_t i = (uint32_t) (G % FS);
  double D;

  for (;;)
    {
      P = dev->frame_period_s;
      /* When the beam reaches sample i of frame k.  */
      D = dev->ring_t_fs0 + (double) k * P
	+ (double) (i / hact) * dev->ring_line_s
	+ (double) (i % hact) * dev->ring_pix_s;
      double now = monotonic_sec ();
      if (D - now <= lead_s)
	break;
      /* Too early: wait, and resync on the way if a vsync is due.  */
      double win = ring_resync_window (dev);
      long long kv = (long long) ceil ((now + win + dev->ring_fall_to_fs
					- dev->ring_t_fs0) / P);
      double tf = dev->ring_t_fs0 + (double) kv * P - dev->ring_fall_to_fs;
      /* Resync only if that overruns the wake-up by under 2 * win + 3 ms.  */
      if (kv > dev->ring_last_try_k
	  && tf + win + 0.001 < D - lead_s + 2.0 * win + 0.003)
	ring_try_resync (dev, kv);
      else
	ring_sleep_until (D - lead_s);
    }

  double lead = D - monotonic_sec ();
  if (lead < dev->ring_min_lead_s)
    dev->ring_min_lead_s = lead;
  if (out_lead_s)
    *out_lead_s = lead;
  /* Count an underflow if the write, at 40 MB/s, may land too late.  */
  double t_write = ((double) n * dev->ring_bpp_bytes) / (40.0 * 1048576.0);
  if (lead < t_write + 0.0005)
    dev->underflows++;

  /* Split the write where the frame wraps.  */
  const uint8_t *p = (const uint8_t *) samples;
  uint32_t first = (uint32_t) ((FS - i) < n ? (FS - i) : n);
  ssize_t w = bigusbdac_vram_write (dev, i * dev->ring_bpp_bytes, p,
				    (size_t) first * dev->ring_bpp_bytes);
  if (w < 0)
    return (int) w;
  if (n > first)
    {
      w = bigusbdac_vram_write (dev, 0,
				p + (size_t) first * dev->ring_bpp_bytes,
				(size_t) (n - first) * dev->ring_bpp_bytes);
      if (w < 0)
	return (int) w;
    }
  dev->ring_pos += n;
  return 0;
}

/* Get the least lead since the last call, the resyncs and the period.  */
int
bigusbdac_ring_stats (bigusbdac_dev_t *dev, double *min_lead_s,
		      uint64_t *resyncs, double *frame_period_s)
{
  if (!dev)
    return -EINVAL;
  if (min_lead_s)
    {
      *min_lead_s = dev->ring_min_lead_s;
      dev->ring_min_lead_s = 1e9;
    }
  if (resyncs)
    *resyncs = dev->ring_resyncs;
  if (frame_period_s)
    *frame_period_s = dev->frame_period_s;
  return 0;
}
