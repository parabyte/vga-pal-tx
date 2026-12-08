/* bigusbdac.h -- SiS 315 USB-VGA adapter (0711:0900) as a fast DAC.  */

#ifndef BIGUSBDAC_H
#define BIGUSBDAC_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stddef.h>
#include <stdint.h>

/* USB and PCI ids.  */
#define BIGUSBDAC_USB_VID              0x0711
#define BIGUSBDAC_USB_PID              0x0900
#define BIGUSBDAC_PCI_VENDOR_SIS       0x1039
#define BIGUSBDAC_PCI_DEVICE_SIS315PRO 0x0325

#define BIGUSBDAC_XTAL_HZ              14318180.0
#define BIGUSBDAC_VRAM_SIZE            (16U * 1024U * 1024U)

#define BIGUSBDAC_MIN_DAC_HZ           1566000ULL
#define BIGUSBDAC_MAX_DAC_NOMINAL_HZ   390000000ULL	/* datasheet limit */
#define BIGUSBDAC_MAX_DAC_OVERDRIVE_HZ 450000000ULL
#define BIGUSBDAC_VCO_MIN_HZ           125000000.0
#define BIGUSBDAC_VCO_MAX_NOMINAL_HZ   390000000.0
#define BIGUSBDAC_VCO_MAX_OVERDRIVE_HZ 475000000.0

/* File offsets of the regions in /dev/sisusbvgaN.  */
#define SISUSB_PSEUDO_VRAM_BASE        0x10000000ULL
#define SISUSB_PSEUDO_MMIO_BASE        0x20000000ULL
#define SISUSB_PSEUDO_IOPORT_BASE      0x0000d000ULL
#define SISUSB_PSEUDO_PCICONF_BASE     0x00010000ULL

/* I/O port offsets from SISUSB_PSEUDO_IOPORT_BASE.  */
#define SIS_IO_PART1                   0x04U
#define SIS_IO_PART2                   0x10U
#define SIS_IO_PART4                   0x14U
#define SIS_IO_AR                      0x40U
#define SIS_IO_MISCW                   0x42U
#define SIS_IO_VGAEN                   0x43U
#define SIS_IO_SR                      0x44U	/* 3C4/3C5 sequencer */
#define SIS_IO_PELMASK                 0x46U	/* 3C6 */
#define SIS_IO_DAC_RADDR               0x47U	/* 3C7 */
#define SIS_IO_DAC_WADDR               0x48U	/* 3C8 */
#define SIS_IO_DAC_DATA                0x49U	/* 3C9 */
#define SIS_IO_MISCR                   0x4CU
#define SIS_IO_GR                      0x4EU
#define SIS_IO_CR                      0x54U	/* 3D4/3D5 CRTC */
#define SIS_IO_INPSTAT1                0x5AU	/* 3DA: 0 blank, 3 vsync */

/* Sample formats: STREAM_* go over USB, CYCLIC_* replay from SDRAM.  */
  enum bigusbdac_mode
  {
    BIGUSBDAC_MODE_STREAM_8BPP = 0,	/* linear CLUT, 1 byte/sample */
    BIGUSBDAC_MODE_STREAM_IQ_CLUT = 1,	/* 16x16 I/Q CLUT, 1 byte/pair */
    BIGUSBDAC_MODE_STREAM_RGB24 = 2,	/* BGR888: R = I, G = aux, B = Q */
    BIGUSBDAC_MODE_STREAM_BGRX32 = 3,	/* BGRX8888, channels as RGB24 */
    BIGUSBDAC_MODE_CYCLIC_8BPP = 4,
    BIGUSBDAC_MODE_CYCLIC_RGB24 = 5,
    BIGUSBDAC_MODE_CYCLIC_BGRX32 = 6,
    BIGUSBDAC_MODE_CYCLIC_RGB16 = 7,	/* RGB565 */
    BIGUSBDAC_MODE_STREAM_RGB16 = 8	/* RGB565 */
  };

/* Largest cyclic buffers, in samples.  */
#define BIGUSBDAC_MAX_CYCLIC_8BPP_SAMPLES   (3840UL * 2016UL)
#define BIGUSBDAC_MAX_CYCLIC_16BPP_SAMPLES  (3840UL * 2016UL)
#define BIGUSBDAC_MAX_CYCLIC_24BPP_SAMPLES  (2560UL * 2016UL)
#define BIGUSBDAC_MAX_CYCLIC_32BPP_SAMPLES  (2048UL * 2016UL)

  struct bigusbdac_pll
  {
    uint8_t sr2b;		/* bit 7 VCO x2, 6:0 numerator - 1 */
    uint8_t sr2c;		/* 7:5 post divider, 4:0 denominator - 1 */
    uint8_t dac_speed;		/* SR07[1:0], 0 is the fastest */
    uint8_t half_dclk;		/* SR01[3], always 0 */
    double vco_hz;
    double vclk_hz;
    double pixel_hz;		/* vclk_hz, halved with half_dclk */
  };

  struct bigusbdac_hw_info
  {
    char devnode[64];
    uint32_t minor;
    uint16_t pci_vendor;
    uint16_t pci_device;
    uint8_t pci_rev;
    uint32_t vram_bytes;
    uint8_t ram_bus_bits;
    double mclk_hz;		/* memory clock */
    double eclk_hz;		/* engine clock */
    double vclk_hz;
    double eff_sample_rate_hz;
    uint16_t hactive;
    uint16_t htotal;
    uint16_t vactive;
    uint16_t vtotal;
    uint8_t bpp;
    uint8_t lut_8bit_enabled;
    uint8_t dpms_active;
    double duty_cycle_pct;
    uint64_t tx_bytes;
    uint64_t tx_frames;
    uint32_t underflows;
  };

  typedef struct bigusbdac_dev bigusbdac_dev_t;

/* Finding, opening and resetting the adapter.  */
  int bigusbdac_enumerate (char paths[][64], int max_devs);
  int bigusbdac_usb_reset (void);
  int bigusbdac_open (bigusbdac_dev_t **out, const char *devpath);
  int bigusbdac_open_index (bigusbdac_dev_t **out, uint32_t index);
  void bigusbdac_close (bigusbdac_dev_t *dev);
  int bigusbdac_get_fd (bigusbdac_dev_t *dev);

/* Registers and SDRAM.  */
  int bigusbdac_read_sr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t *val);
  int bigusbdac_write_sr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t val);
  int bigusbdac_read_cr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t *val);
  int bigusbdac_write_cr (bigusbdac_dev_t *dev, uint8_t idx, uint8_t val);
  int bigusbdac_read_pci32 (bigusbdac_dev_t *dev, uint8_t reg, uint32_t *val);
  ssize_t bigusbdac_vram_write (bigusbdac_dev_t *dev, uint32_t vram_offset,
				const void *buf, size_t len);
  ssize_t bigusbdac_vram_read (bigusbdac_dev_t *dev, uint32_t vram_offset,
			       void *buf, size_t len);

/* Pixel clock PLL.  */
  int bigusbdac_calc_pll (double target_hz, int allow_overdrive,
			  struct bigusbdac_pll *out);
  int bigusbdac_tune_pll (bigusbdac_dev_t *dev, double target_hz,
			  int allow_overdrive, double *actual_hz);

/* Palette (CLUT).  */
  int bigusbdac_set_clut_rgb (bigusbdac_dev_t *dev,
			      const uint8_t r[256],
			      const uint8_t g[256], const uint8_t b[256]);
  int bigusbdac_set_clut_rgb8 (bigusbdac_dev_t *dev, const uint8_t r[256],
			       const uint8_t g[256], const uint8_t b[256]);
  int bigusbdac_set_clut_linear (bigusbdac_dev_t *dev,
				 double r_scale, double g_scale,
				 double b_scale);
  int bigusbdac_set_clut_iq_cartesian (bigusbdac_dev_t *dev,
				       double phase_deg, double gain);

/* Streaming over USB.  */
  int bigusbdac_configure_stream (bigusbdac_dev_t *dev,
				  enum bigusbdac_mode mode,
				  double target_sample_rate_hz,
				  uint32_t frame_samples, int allow_overdrive);
  int bigusbdac_stream_frame (bigusbdac_dev_t *dev,
			      const void *frame_data, size_t frame_bytes);

/* Replay from SDRAM.  */
  int bigusbdac_start_cyclic (bigusbdac_dev_t *dev,
			      enum bigusbdac_mode mode,
			      double target_dac_hz,
			      const void *samples,
			      size_t num_samples,
			      int allow_overdrive,
			      double *actual_dac_hz, size_t *actual_samples);

  int bigusbdac_stop (bigusbdac_dev_t *dev);
  int bigusbdac_get_info (bigusbdac_dev_t *dev,
			  struct bigusbdac_hw_info *info);
  int bigusbdac_measure_clocks (bigusbdac_dev_t *dev, double window_s,
				double *vsync_hz, double *measured_vclk_hz,
				double *active_duty_pct);
  uint32_t bigusbdac_get_underflows (bigusbdac_dev_t *dev);

/* Ring streaming: one fixed frame, written just ahead of the beam.  */
  int bigusbdac_ring_configure (bigusbdac_dev_t *dev, enum bigusbdac_mode mode,
				double rate_hz, uint32_t hact, uint32_t vact,
				uint32_t vblank, uint32_t hblank,
				int allow_overdrive);
  int bigusbdac_ring_write (bigusbdac_dev_t *dev, const void *samples,
			    uint32_t n, double lead_s, double *out_lead_s);
  int bigusbdac_ring_stats (bigusbdac_dev_t *dev, double *min_lead_s,
			    uint64_t *resyncs, double *frame_period_s);
  double bigusbdac_get_stream_duty (bigusbdac_dev_t *dev);

#ifdef __cplusplus
}
#endif

#endif				/* BIGUSBDAC_H */
