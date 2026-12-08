/* nvidia.c -- GeForce 7300 GS VGA DAC driven directly via BAR0 and BAR1.  */

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include "nvidia.h"

#define REGS_LEN      (16U << 20)
#define FB_OFFSET     (1U << 20)	/* clear of low VGA memory */
#define CLOCK_MIN_KHZ 25000
#define CLOCK_MAX_KHZ 1000000

/* Pixel PLL limits from the G72 VBIOS table, kHz.  */
#define REF_KHZ  27000
#define VCO1_MIN 100000
#define VCO1_MAX 405000
#define IN1_MIN  2000
#define N1_MIN   20
#define N1_MAX   101
#define VCO2_MIN 500000
#define VCO2_MAX 1000000
#define IN2_MIN  25000
#define IN2_MAX  75000
#define N2_MIN   14
#define N2_MAX   50
#define M2_MAX   31
#define P_MAX    7

/* Head 0 and Head 1 (+0x2000) MMIO registers.  */
#define MISC_W    0x0c03c2
#define SRX       0x0c03c4
#define MISC_R    0x0c03cc
#define GRX       0x0c03ce
#define ARX       0x6013c0
#define CRX       0x6013d4
#define INSTAT1   0x6013da
#define POSITION  0x600868
#define VPLL1     0x680508
#define VPLL2     0x680520
#define VPLL1_B   0x680578
#define VPLL2_B   0x68057c
#define RAMDAC580 0x680580
#define CLK_GATE  0x00c040
#define PAL_MASK  0x6813c6
#define PAL_RADDR 0x6813c7
#define PAL_WADDR 0x6813c8
#define PAL_DATA  0x6813c9

/* 0x00..0x1c stay 1:1 so cr_save[0x11] is CR11.  */
static const uint8_t cr_saved[] = {
  0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b,
  0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
  0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x20, 0x21, 0x25, 0x28, 0x2d, 0x2f, 0x30,
  0x31, 0x33, 0x38, 0x39, 0x3b, 0x3c, 0x41, 0x42, 0x45, 0x46, 0x47, 0x53,
  0x54, 0x59, 0x5b, 0x85, 0x86, 0x9f
};

static const uint8_t cr_b_saved[4] = { 0x17, 0x1a, 0x21, 0x31 };

/* 0x000200 is first so nvidia_off re-enables all engines before restore.  */
static const uint32_t mmio_saved[] = {
  0x000200, 0x000140, 0x001588, 0x001700, 0x001704, 0x001708, 0x00170c,
  0x008140, 0x008704, 0x00c040, 0x600140, 0x600800, 0x600804, 0x600810,
  0x600830, 0x600834, 0x600860, 0x602140, 0x602860, 0x680300, 0x680404,
  0x680508, 0x68050c, 0x680510, 0x680520, 0x680524, 0x68052c, 0x680578,
  0x68057c, 0x680580, 0x680600, 0x680608, 0x680630, 0x680634, 0x680700,
  0x68083c, 0x680848, 0x680880, 0x6808c0, 0x680900, 0x680a20, 0x680a24,
  0x680a34, 0x682300, 0x68252c, 0x682608, 0x682848, 0x682880
};

/* Whether DEVICE is a desktop G72 card.  */
int
nvidia_has_dac (unsigned device)
{
  static const unsigned ids[] = { 0x01d0, 0x01d1, 0x01d3, 0x01dd, 0x01de,
    0x01df
  };
  for (size_t i = 0; i < sizeof (ids) / sizeof (ids[0]); i++)
    if (device == ids[i])
      return 1;
  return 0;
}

struct dividers
{
  int n1, m1, n2, m2, p;
};

/* Exact PLL dividers D for KHZ: single-stage up to VCO1_MAX with high PFD
   above 150 MHz, two-stage with 4 <= N2/M2 <= 10 above VCO1_MAX.  */
static int
dividers (int khz, struct dividers *d)
{
  if (khz < CLOCK_MIN_KHZ || khz > CLOCK_MAX_KHZ)
    return -1;
  if (khz <= VCO1_MAX)
    {
      int m1_max = khz > 350000 ? 2 : khz > 200000 ? 4 : khz > 150000 ? 6 : 13;
      for (int m1 = 1; m1 <= m1_max && REF_KHZ / m1 >= IN1_MIN; m1++)
	for (int p = P_MAX; p >= 0; p--)
	  {
	    int64_t vco1 = (int64_t) khz << p;
	    if (vco1 < VCO1_MIN || vco1 > VCO1_MAX)
	      continue;
	    if ((vco1 * m1) % REF_KHZ)
	      continue;
	    int64_t n1 = (vco1 * m1) / REF_KHZ;
	    if (n1 >= N1_MIN && n1 <= N1_MAX)
	      {
		*d = (struct dividers) { (int) n1, m1, 0, 0, p };
		return 0;
	      }
	  }
      return -1;
    }
  for (int m1 = 1; m1 <= 4 && REF_KHZ / m1 >= IN1_MIN; m1++)
    for (int p = P_MAX; p >= 0; p--)
      {
	int64_t vco2 = (int64_t) khz << p;
	if (vco2 < VCO2_MIN || vco2 > VCO2_MAX)
	  continue;
	for (int m2 = 1; m2 <= M2_MAX; m2++)
	  {
	    int64_t nn = vco2 * m1 * m2;
	    if (nn % REF_KHZ)
	      continue;
	    nn /= REF_KHZ;
	    for (int n2 = N2_MIN; n2 <= N2_MAX; n2++)
	      {
		if (n2 < 4 * m2 || n2 > 10 * m2 || nn % n2)
		  continue;
		int64_t n1 = nn / n2;
		if (n1 < N1_MIN || n1 > N1_MAX)
		  continue;
		int64_t vco1 = REF_KHZ * n1;
		if (vco1 < (int64_t) VCO1_MIN * m1
		    || vco1 > (int64_t) VCO1_MAX * m1
		    || vco1 < (int64_t) IN2_MIN * m1 * m2
		    || vco1 > (int64_t) IN2_MAX * m1 * m2)
		  continue;
		*d = (struct dividers) { (int) n1, m1, n2, m2, p };
		return 0;
	      }
	  }
      }
  return -1;
}

/* Whether the PLL makes exactly KHZ.  */
int
nvidia_clock_ok (int khz)
{
  struct dividers d;
  return dividers (khz, &d) == 0;
}

/* Single-stage phase-detector frequency in kHz for KHZ, or 0.  */
int
nvidia_clock_pfd (int khz)
{
  struct dividers d;
  if (dividers (khz, &d) < 0 || d.n2 != 0)
    return 0;
  return REF_KHZ / d.m1;
}

/* Read hex value from sysfs file DIR/WHAT.  */
static unsigned
sysfs_hex (const char *dir, const char *what)
{
  char p[384];
  snprintf (p, sizeof (p), "%s/%s", dir, what);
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

/* Find the CARD-th G72 PCI device and write its sysfs path to OUT.  */
static int
find_pci (int card, char *out, size_t out_len, char *slot, size_t slot_len,
	  unsigned *device)
{
  struct dirent **namelist = NULL;
  int n = scandir ("/sys/bus/pci/devices", &namelist, NULL, alphasort);
  if (n < 0)
    return -errno;
  int seen = 0, rc = -ENOENT;
  for (int i = 0; i < n; i++)
    {
      const char *name = namelist[i]->d_name;
      if (name[0] != '.')
	{
	  char dir[300];
	  snprintf (dir, sizeof (dir), "/sys/bus/pci/devices/%s", name);
	  unsigned v = sysfs_hex (dir, "vendor");
	  unsigned d = sysfs_hex (dir, "device");
	  if (v == NVIDIA_VENDOR && nvidia_has_dac (d) && seen++ == card)
	    {
	      snprintf (out, out_len, "%s", dir);
	      snprintf (slot, slot_len, "%.*s", (int) slot_len - 1, name);
	      *device = d;
	      rc = 0;
	    }
	}
      free (namelist[i]);
    }
  free (namelist);
  return rc;
}

/* Enable PCI memory decoding if the card was disabled on module unload.  */
static int
pci_enable (const char *dir)
{
  char p[384], c = '0';
  snprintf (p, sizeof (p), "%s/enable", dir);
  int fd = open (p, O_RDWR | O_CLOEXEC);
  if (fd < 0)
    return -errno;
  if (read (fd, &c, 1) == 1 && c == '0' && write (fd, "1\n", 2) < 0)
    {
      int e = errno;
      close (fd);
      return -e;
    }
  close (fd);
  return 0;
}

/* Take the firmware's framebuffer (efifb, simplefb or vesafb) off the
   card at DIR, noting its name in N.  It owns the start of VRAM, under
   the frame at FB_OFFSET: while it is bound the kernel refuses to map
   BAR1 (EINVAL), or where it does map it, the console draws over the
   first lines of the signal.  It is not given back, so the console stays
   dark until the next boot: on the test machine, giving efifb back and
   taking it again in one boot was followed by a hang (2026-12-06).  */
static void
release_boot_fb (struct nvidia *n, const char *dir)
{
  static const char *const kinds[] = {
    "efi-framebuffer.", "simple-framebuffer.", "vesa-framebuffer."
  };
  DIR *d = opendir (dir);
  if (!d)
    return;
  struct dirent *e;
  while (!n->fb_dev[0] && (e = readdir (d)))
    for (size_t i = 0; i < sizeof (kinds) / sizeof (kinds[0]); i++)
      if (strncmp (e->d_name, kinds[i], strlen (kinds[i])) == 0)
	{
	  char p[PATH_MAX];
	  if (strlen (e->d_name) >= sizeof (n->fb_dev))
	    break;
	  snprintf (p, sizeof (p), "%s/%s/driver/unbind", dir, e->d_name);
	  int fd = open (p, O_WRONLY | O_CLOEXEC);
	  if (fd < 0)
	    break;		/* no driver bound to it */
	  if (write (fd, e->d_name, strlen (e->d_name)) > 0)
	    strcpy (n->fb_dev, e->d_name);
	  close (fd);
	  break;
	}
  closedir (d);
}

static uint32_t
rd (const struct nvidia *n, uint32_t reg)
{
  return *(volatile const uint32_t *) (n->m + reg);
}

static void
wr (struct nvidia *n, uint32_t reg, uint32_t v)
{
  *(volatile uint32_t *) (n->m + reg) = v;
}

static uint8_t
cr_head (struct nvidia *n, int head, uint8_t idx, int val)
{
  uint32_t base = CRX + (uint32_t) head * 0x2000U;
  n->m[base] = idx;
  if (val >= 0)
    n->m[base + 1] = (uint8_t) val;
  return n->m[base + 1];
}

static uint8_t
cr (struct nvidia *n, uint8_t idx, int val)
{
  return cr_head (n, 0, idx, val);
}

static uint8_t
sr_head (struct nvidia *n, int head, uint8_t idx, int val)
{
  uint32_t base = SRX + (uint32_t) head * 0x2000U;
  n->m[base] = idx;
  if (val >= 0)
    n->m[base + 1] = (uint8_t) val;
  return n->m[base + 1];
}

static uint8_t
sr (struct nvidia *n, uint8_t idx, int val)
{
  return sr_head (n, 0, idx, val);
}

static uint8_t
gr (struct nvidia *n, uint8_t idx, int val)
{
  n->m[GRX] = idx;
  if (val >= 0)
    n->m[GRX + 1] = (uint8_t) val;
  return n->m[GRX + 1];
}

static uint8_t
ar_rd (struct nvidia *n, uint8_t idx)
{
  (void) n->m[INSTAT1];
  n->m[ARX] = idx & 0x1f;
  return n->m[ARX + 1];
}

static void
ar_wr (struct nvidia *n, uint8_t idx, uint8_t val)
{
  (void) n->m[INSTAT1];
  n->m[ARX] = idx & 0x1f;
  n->m[ARX] = val;
}

/* Program VPLL1 for exactly KHZ and wait 5 ms for lock.  */
static int
set_clock (struct nvidia *n, int khz)
{
  struct dividers d;
  if (dividers (khz, &d) < 0)
    return -1;
  int ss = d.n2 == 0;
  uint32_t s580 = rd (n, RAMDAC580);
  s580 = ss ? (s580 | (1U << 8)) : (s580 & ~(1U << 8));
  uint32_t p2 = (rd (n, VPLL1_B) & 0x7fff0000U) | 0x80000000U
    | (ss ? 0x011fU : ((uint32_t) d.n2 << 8 | (uint32_t) d.m2));
  uint32_t p1 = (rd (n, VPLL1) & 0x0ff80000U) | ((ss ? 0x4U : 0xcU) << 28)
    | (uint32_t) d.p << 16 | (uint32_t) d.n1 << 8 | (uint32_t) d.m1;
  uint32_t gate = rd (n, CLK_GATE);
  wr (n, CLK_GATE, gate & ~(3U << 16));
  wr (n, RAMDAC580, s580);
  wr (n, VPLL1_B, p2);
  wr (n, VPLL1, p1);
  wr (n, CLK_GATE, gate);
  usleep (5000);
  return 0;
}

/* Open G72 card CARD directly (no kernel driver bound) and map BAR0/BAR1.  */
int
nvidia_open (struct nvidia *n, int card, uint32_t hact, uint32_t vact)
{
  memset (n, 0, sizeof (*n));
  n->reg_fd = -1;
  n->fb_fd = -1;
  char dir[300], p[384];
  int rc = find_pci (card, dir, sizeof (dir), n->slot, sizeof (n->slot),
		     &n->device);
  if (rc < 0)
    return rc;
  snprintf (p, sizeof (p), "%s/driver", dir);
  if (access (p, F_OK) == 0)
    return -EBUSY;
  rc = pci_enable (dir);
  if (rc < 0)
    return rc;
  release_boot_fb (n, dir);

  snprintf (p, sizeof (p), "%s/resource0", dir);
  n->reg_fd = open (p, O_RDWR | O_SYNC | O_CLOEXEC);
  if (n->reg_fd < 0)
    return -errno;
  void *r = mmap (NULL, REGS_LEN, PROT_READ | PROT_WRITE, MAP_SHARED,
		  n->reg_fd, 0);
  if (r == MAP_FAILED)
    {
      rc = -errno;
      nvidia_close (n);
      return rc;
    }
  n->m = r;

  n->pitch = (hact + 127U) & ~127U;
  n->size = (size_t) n->pitch * vact;
  uint32_t vram = rd (n, 0x10020c) & 0xfff00000U;
  if (vram && FB_OFFSET + n->size > vram)
    {
      nvidia_close (n);
      return -ENOMEM;
    }
  snprintf (p, sizeof (p), "%s/resource1_wc", dir);
  n->fb_fd = open (p, O_RDWR | O_CLOEXEC);
  if (n->fb_fd < 0)
    {
      snprintf (p, sizeof (p), "%s/resource1", dir);
      n->fb_fd = open (p, O_RDWR | O_SYNC | O_CLOEXEC);
    }
  if (n->fb_fd < 0)
    {
      rc = -errno;
      nvidia_close (n);
      return rc;
    }
  void *fb = mmap (NULL, n->size, PROT_READ | PROT_WRITE, MAP_SHARED,
		   n->fb_fd, FB_OFFSET);
  if (fb == MAP_FAILED)
    {
      rc = -errno;
      nvidia_close (n);
      return rc;
    }
  n->map = fb;

  /* Snapshot Head 0, Head 1, MMIO and tile registers for nvidia_off.  */
  n->cr1f = cr (n, 0x1f, -1);
  cr (n, 0x1f, 0x57);
  n->cr44 = cr (n, 0x44, -1);
  cr (n, 0x44, 0x00);
  n->misc = n->m[MISC_R];
  for (int i = 0; i < 5; i++)
    n->sr[i] = sr (n, (uint8_t) i, -1);
  for (int i = 0; i < 9; i++)
    n->gr[i] = gr (n, (uint8_t) i, -1);
  for (int i = 0; i < 21; i++)
    n->ar[i] = ar_rd (n, (uint8_t) i);
  (void) n->m[INSTAT1];
  n->m[ARX] = 0x20;
  for (size_t i = 0; i < sizeof (cr_saved); i++)
    n->cr_save[i] = cr (n, cr_saved[i], -1);

  n->cr1f_b = cr_head (n, 1, 0x1f, -1);
  cr_head (n, 1, 0x1f, 0x57);
  n->sr_b[0] = sr_head (n, 1, 0, -1);
  n->sr_b[1] = sr_head (n, 1, 1, -1);
  for (int i = 0; i < 4; i++)
    n->cr_b[i] = cr_head (n, 1, cr_b_saved[i], -1);

  for (size_t i = 0; i < sizeof (mmio_saved) / sizeof (mmio_saved[0]); i++)
    n->mmio_save[i] = rd (n, mmio_saved[i]);
  for (int i = 0; i < 15; i++)
    {
      uint32_t t = 0x100600U + (uint32_t) i * 0x10U;
      n->tile_save[i][0] = rd (n, t + 0);
      n->tile_save[i][1] = rd (n, t + 4);
      n->tile_save[i][2] = rd (n, t + 8);
    }
  n->m[PAL_MASK] = 0xff;
  n->m[PAL_RADDR] = 0x00;
  for (int i = 0; i < 768; i++)
    n->pal_save[i] = n->m[PAL_DATA];
  if (n->cr1f_b == 0)
    cr_head (n, 1, 0x1f, 0x99);
  cr (n, 0x44, n->cr44);
  if (n->cr1f == 0)
    cr (n, 0x1f, 0x99);
  return 0;
}

/* Light CRTC 0 and the chosen DAC(s) at KHZ with LEVEL border, no blank,
   their output current CURRENT (0..NVIDIA_CURRENT_MAX).  */
int
nvidia_on (struct nvidia *n, int khz, uint32_t hact, uint32_t htot,
	   uint32_t vact, uint32_t vtot, uint8_t level, int out, int current)
{
  if (htot % 8 || hact % 8 || htot > NVIDIA_HTOT_MAX
      || hact + NVIDIA_HBORDER > htot || vtot > NVIDIA_VTOT_MAX
      || vact >= vtot || current < 0 || current > NVIDIA_CURRENT_MAX)
    return -1;
  const uint32_t dacclk = 0x00000001U | (uint32_t) current << 16;

  cr (n, 0x1f, 0x57);
  cr (n, 0x44, 0x00);
  sr (n, 0, 0x01);
  sr (n, 1, 0x21);
  cr (n, 0x21, cr (n, 0x21, -1) | 0xfa);

  /* Shut down Head 1 scanout, syncs, cursor and VPLL2 completely.  */
  cr_head (n, 1, 0x1f, 0x57);
  sr_head (n, 1, 0, 0x01);
  sr_head (n, 1, 1, sr_head (n, 1, 1, -1) | 0x20);
  cr_head (n, 1, 0x21, cr_head (n, 1, 0x21, -1) | 0xfa);
  cr_head (n, 1, 0x17, cr_head (n, 1, 0x17, -1) & 0x7f);
  cr_head (n, 1, 0x1a, cr_head (n, 1, 0x1a, -1) | 0xc0);
  cr_head (n, 1, 0x31, cr_head (n, 1, 0x31, -1) & 0xfe);
  sr_head (n, 1, 0, 0x03);
  wr (n, 0x602860, 0);
  wr (n, 0x682300, rd (n, 0x682300));

  /* Mask interrupts and disable non-display engines (PVIDEO, PTV, 3D).  */
  wr (n, 0x000140, 0);
  wr (n, 0x600140, 0);
  wr (n, 0x602140, 0);
  wr (n, 0x008704, 1);
  wr (n, 0x008140, 0);
  wr (n, 0x000200, rd (n, 0x000200) & ~0x14001112U);
  wr (n, 0x001588, 0);

  /* Untiled local-VRAM aperture on G72.  */
  uint32_t vram = rd (n, 0x10020c);
  wr (n, 0x001700, vram);
  wr (n, 0x001704, 0);
  wr (n, 0x001708, 0);
  wr (n, 0x00170c, vram);
  for (int i = 0; i < 15; i++)
    {
      uint32_t t = 0x100600U + (uint32_t) i * 0x10U;
      wr (n, t + 4, 0);
      wr (n, t + 8, 0);
      wr (n, t + 0, 0);
      (void) rd (n, t + 0);
    }

  /* Turn off flat-panel timing generators, dithering, TV mux and SS.  */
  int fp_on = ((rd (n, 0x680848) | rd (n, 0x682848)) & 0x10000011U) != 0;
  wr (n, 0x680848, (rd (n, 0x680848) & ~0x30000033U) | 0x20000022U);
  wr (n, 0x682848, (rd (n, 0x682848) & ~0x30000033U) | 0x20000022U);
  if (fp_on)
    usleep (50000);
  wr (n, 0x68083c, rd (n, 0x68083c) & ~1U);
  wr (n, 0x680880, rd (n, 0x680880) | 0x10000000U);
  wr (n, 0x682880, rd (n, 0x682880) | 0x10000000U);
  wr (n, 0x680524, 0);
  wr (n, CLK_GATE, rd (n, CLK_GATE) & ~(3U << 18));
  wr (n, VPLL2, rd (n, VPLL2) & ~0x80000000U);
  wr (n, VPLL2_B, rd (n, VPLL2_B) & ~0x80000000U);
  wr (n, 0x680510, rd (n, 0x680510) & ~0x000000f0U);
  wr (n, 0x680600, 0x20100130U);
  wr (n, 0x680630, 0);
  wr (n, 0x680634, 0);
  wr (n, 0x680700, 0);
  wr (n, 0x6808c0, 0x100);
  wr (n, 0x680a20, 0);
  wr (n, 0x680a24, 0xfffff);
  wr (n, 0x680a34, 1);
  wr (n, 0x680404, 1U << 25);
  wr (n, 0x68050c, (rd (n, 0x68050c) & ~0x300f0f00U) | 0x10000204U);
  if (set_clock (n, khz) < 0)
    return -1;

  n->m[MISC_W] = 0x23;
  sr (n, 2, 0x0f);
  sr (n, 3, 0x00);
  sr (n, 4, 0x0e);
  static const uint8_t gr_init[9] = { 0, 0, 0, 0, 0, 0x40, 0x05, 0x0f, 0xff };
  for (int i = 0; i < 9; i++)
    gr (n, (uint8_t) i, gr_init[i]);
  for (int i = 0; i < 16; i++)
    ar_wr (n, (uint8_t) i, (uint8_t) i);
  ar_wr (n, 0x10, 0x01);
  ar_wr (n, 0x11, level);
  ar_wr (n, 0x12, 0x0f);
  ar_wr (n, 0x13, 0x00);
  ar_wr (n, 0x14, 0x00);
  (void) n->m[INSTAT1];
  n->m[ARX] = 0x20;

  /* Write PCRTC_ENGINE_CTRL before CR33, which updates its bits 16-17.  */
  wr (n, 0x600860, 0x10);

  /* Display ends before totals with sync on the last character, else rows
     repeat or shear; blank starts 511 and 4095 are never reached.  The
     frame sync runs from line VTOT-3 to VTOT-2, as nouveau had it for the
     KMS version.  From VTOT-2 to VTOT-1 the CRTC ran its FIFO dry at the
     first refill of every line and skipped 24 bytes of the row; from
     VTOT-1, over the frame's end (its end compared on 4 bits), every line
     showed the first row (scope, 2026-12-06).  */
  uint32_t hdt = htot / 8 - 5, hde = hact / 8 - 1, hrs = htot / 8 - 1;
  uint32_t vdt = vtot - 2, vde = vact - 1, vrs = vtot - 3;
  uint32_t p8 = n->pitch / 8;
  cr (n, 0x11, cr (n, 0x11, -1) & 0x7f);
  cr (n, 0x00, (int) (hdt & 0xff));
  cr (n, 0x01, (int) (hde & 0xff));
  cr (n, 0x02, 0xff);
  cr (n, 0x03, 0x80);
  cr (n, 0x04, (int) (hrs & 0xff));
  cr (n, 0x05, 0x00);
  cr (n, 0x06, (int) (vdt & 0xff));
  cr (n, 0x07, (int) (((vdt >> 8) & 1) | (((vde >> 8) & 1) << 1)
		      | (((vrs >> 8) & 1) << 2) | (1 << 3) | (1 << 4)
		      | (((vdt >> 9) & 1) << 5) | (((vde >> 9) & 1) << 6)
		      | (((vrs >> 9) & 1) << 7)));
  cr (n, 0x08, 0x00);
  cr (n, 0x09, 0x60);
  cr (n, 0x0a, 0x20);
  cr (n, 0x0b, 0x00);
  cr (n, 0x0c, 0x00);
  cr (n, 0x0d, 0x00);
  cr (n, 0x0e, 0x00);
  cr (n, 0x0f, 0x00);
  cr (n, 0x10, (int) (vrs & 0xff));
  cr (n, 0x11, (int) (0x20 | ((vrs + 1) & 0x0f)));
  cr (n, 0x12, (int) (vde & 0xff));
  cr (n, 0x13, (int) (p8 & 0xff));
  cr (n, 0x14, 0x00);
  cr (n, 0x15, 0xff);
  cr (n, 0x16, 0x00);
  cr (n, 0x17, 0xc3);
  cr (n, 0x18, 0xff);
  cr (n, 0x19, (int) (((p8 >> 8) & 7) << 5));
  cr (n, 0x1a, hact < 1280 ? 0xc4 : 0xc0);	/* sync outputs off */
  cr (n, 0x1b, 0x04);
  cr (n, 0x1c, cr (n, 0x1c, -1) & 0xdf);
  cr (n, 0x20, 0xc0);
  cr (n, 0x25, (int) (((vdt >> 10) & 1) | (((vde >> 10) & 1) << 1)
		      | (((vrs >> 10) & 1) << 2) | (1 << 3)));
  cr (n, 0x28, 0x01);
  cr (n, 0x2d, (int) (((hdt >> 8) & 1) | (((hde >> 8) & 1) << 1) | (1 << 2)
		      | (((hrs >> 8) & 1) << 3)));
  cr (n, 0x2f, 0x00);
  cr (n, 0x30, 0x00);
  cr (n, 0x31, 0x00);
  cr (n, 0x33, 0x00);
  cr (n, 0x38, 0x00);
  cr (n, 0x39, 0xff);
  cr (n, 0x3b, 0x22);
  cr (n, 0x3c, 0x00);
  cr (n, 0x41, (int) (((vdt >> 11) & 1) | (((vde >> 11) & 1) << 2)
		      | (((vrs >> 11) & 1) << 4) | (1 << 6)));
  cr (n, 0x42, (int) (((p8 >> 11) & 1) << 6));
  cr (n, 0x45, 0x00);
  cr (n, 0x46, cr (n, 0x46, -1) & 0x7f);
  cr (n, 0x47, 0x00);
  cr (n, 0x53, 0x00);
  cr (n, 0x54, 0x00);
  cr (n, 0x59, 0x00);
  cr (n, 0x5b, 0x00);
  cr (n, 0x85, 0xff);
  cr (n, 0x86, 0x01);
  cr (n, 0x9f, 0x01);
  cr (n, 0x11, cr (n, 0x11, -1) | 0x80);

  wr (n, 0x600810, 0x04011100U);
  wr (n, 0x680300, rd (n, 0x680300));
  wr (n, 0x600830, vact >= 3 ? vact - 3 : 0);
  wr (n, 0x600834, vact - 1);
  wr (n, 0x680900, rd (n, 0x680900) | 0x10000U);
  wr (n, 0x600804, 2);
  wr (n, 0x600800, FB_OFFSET);

  n->m[PAL_MASK] = 0xff;
  n->m[PAL_WADDR] = 0x00;
  for (int i = 0; i < 256; i++)
    {
      n->m[PAL_DATA] = (uint8_t) i;
      n->m[PAL_DATA] = (uint8_t) i;
      n->m[PAL_DATA] = (uint8_t) i;
    }

  /* Power down unselected DAC via TEST_CONTROL bit 16 (PWRDWN_DAC_OFF);
     DACCLK bits 16-19 set the lit ones' output current.  */
  if (out != NVIDIA_OUT_VGA)
    {
      wr (n, 0x68052c, dacclk);
      wr (n, 0x680608, 0x00100000U);
    }
  else
    {
      wr (n, 0x68052c, (rd (n, 0x68052c) & ~0x0131U) | 0x0100U);
      wr (n, 0x680608, 0x00110000U);
    }
  if (out != NVIDIA_OUT_DVI)
    {
      wr (n, 0x68252c, dacclk);
      wr (n, 0x682608, 0x00100000U);
    }
  else
    {
      wr (n, 0x68252c, (rd (n, 0x68252c) & ~0x0131U) | 0x0100U);
      wr (n, 0x682608, 0x00110000U);
    }

  sr (n, 1, 0x01);
  sr (n, 0, 0x03);
  n->last_line = 0;
  n->frames = 0;
  n->lit = 1;
  return 0;
}

/* Turn off scanout and restore saved hardware registers.  */
void
nvidia_off (struct nvidia *n)
{
  if (!n->m || !n->lit)
    return;
  cr (n, 0x1f, 0x57);
  cr (n, 0x44, 0x00);
  sr (n, 0, 0x01);
  sr (n, 1, 0x21);
  cr (n, 0x21, cr (n, 0x21, -1) | 0xfa);

  for (int i = 0; i < 15; i++)
    {
      uint32_t t = 0x100600U + (uint32_t) i * 0x10U;
      wr (n, t + 4, n->tile_save[i][1]);
      wr (n, t + 8, n->tile_save[i][2]);
      wr (n, t + 0, n->tile_save[i][0]);
      (void) rd (n, t + 0);
    }
  for (size_t i = 0; i < sizeof (mmio_saved) / sizeof (mmio_saved[0]); i++)
    wr (n, mmio_saved[i], n->mmio_save[i]);

  cr_head (n, 1, 0x1f, 0x57);
  sr_head (n, 1, 0, 0x01);
  for (int i = 0; i < 4; i++)
    cr_head (n, 1, cr_b_saved[i], n->cr_b[i]);
  sr_head (n, 1, 1, n->sr_b[1]);
  sr_head (n, 1, 0, n->sr_b[0]);
  if (n->cr1f_b == 0)
    cr_head (n, 1, 0x1f, 0x99);

  n->m[MISC_W] = n->misc;
  cr (n, 0x11, n->cr_save[0x11] & 0x7f);
  for (size_t i = 0; i < sizeof (cr_saved); i++)
    if (cr_saved[i] != 0x11)
      cr (n, cr_saved[i], n->cr_save[i]);
  cr (n, 0x11, n->cr_save[0x11]);
  for (int i = 0; i < 9; i++)
    gr (n, (uint8_t) i, n->gr[i]);
  for (int i = 0; i < 21; i++)
    ar_wr (n, (uint8_t) i, n->ar[i]);
  (void) n->m[INSTAT1];
  n->m[ARX] = 0x20;
  n->m[PAL_MASK] = 0xff;
  n->m[PAL_WADDR] = 0x00;
  for (int i = 0; i < 768; i++)
    n->m[PAL_DATA] = n->pal_save[i];
  for (int i = 2; i < 5; i++)
    sr (n, (uint8_t) i, n->sr[i]);
  sr (n, 1, n->sr[1]);
  sr (n, 0, n->sr[0]);
  cr (n, 0x44, n->cr44);
  if (n->cr1f == 0)
    cr (n, 0x1f, 0x99);
  n->lit = 0;
}

/* The CRTC's raster, HACT x VACT shown of HTOT x VTOT.  */
void
nvidia_raster (struct nvidia *n, uint32_t *hact, uint32_t *htot,
	       uint32_t *vact, uint32_t *vtot)
{
  cr (n, 0x1f, 0x57);
  cr (n, 0x44, 0x00);
  uint32_t c07 = cr (n, 0x07, -1), c25 = cr (n, 0x25, -1);
  uint32_t c2d = cr (n, 0x2d, -1), c41 = cr (n, 0x41, -1);
  *htot = ((cr (n, 0x00, -1) | (c2d & 1) << 8) + 5) * 8;
  *hact = ((cr (n, 0x01, -1) | (c2d >> 1 & 1) << 8) + 1) * 8;
  *vtot = (cr (n, 0x06, -1) | (c07 & 1) << 8 | (c07 >> 5 & 1) << 9
	   | (c25 & 1) << 10 | (c41 & 1) << 11) + 2;
  *vact = (cr (n, 0x12, -1) | (c07 >> 1 & 1) << 8 | (c07 >> 6 & 1) << 9
	   | (c25 >> 1 & 1) << 10 | (c41 >> 2 & 1) << 11) + 1;
}

/* Frame count and beam line, for ikms.beam.  */
void
nvidia_beam (const void *ctx, uint32_t vtot, uint32_t *frame, uint32_t *line)
{
  struct nvidia *n = (struct nvidia *) ctx;
  uint32_t l, border = vtot - NVIDIA_VBORDER;
  do
    l = rd (n, POSITION) & 0xffff;
  while (l != (rd (n, POSITION) & 0xffff));
  l %= vtot;
  if (n->last_line < border && (l >= border || l < n->last_line))
    n->frames++;
  n->last_line = l;
  *frame = n->frames;
  *line = l;
}

/* Restore registers, unmap and close.  */
void
nvidia_close (struct nvidia *n)
{
  nvidia_off (n);
  if (n->map)
    munmap (n->map, n->size);
  if (n->m)
    munmap ((void *) n->m, REGS_LEN);
  if (n->fb_fd >= 0)
    close (n->fb_fd);
  if (n->reg_fd >= 0)
    close (n->reg_fd);
  n->map = NULL;
  n->m = NULL;
  n->fb_fd = -1;
  n->reg_fd = -1;
}
