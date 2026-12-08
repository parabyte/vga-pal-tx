/* bigusbdac_ctl.c -- control and test tool for the SiS USB-VGA DAC.  */
#include <errno.h>
#include <getopt.h>
#include <inttypes.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../../include/bigusbdac.h"

static volatile sig_atomic_t g_stop = 0;

/* Signal handler: set g_stop.  */
static void
on_sig (int s)
{
  (void) s;
  g_stop = 1;
}

/* Print the chip, clock and mode state of DEV.  */
static void
print_hw_info (bigusbdac_dev_t *dev)
{
  struct bigusbdac_hw_info info;
  if (bigusbdac_get_info (dev, &info) < 0)
    {
      perror ("bigusbdac_get_info");
      return;
    }

  printf ("%s (minor %u)\n", info.devnode, info.minor);
  printf ("  bridge  NetChip NET2280, USB 2.0 to 32-bit PCI (0711:0900)\n");
  printf ("  gpu     %04x:%04x rev 0x%02x (SiS 315PRO/315E)\n",
	  info.pci_vendor, info.pci_device, info.pci_rev);
  printf ("  sdram   %u MiB (%u bytes), %u-bit SDR at %.3f MHz, %.3f GB/s\n",
	  info.vram_bytes >> 20, info.vram_bytes, info.ram_bus_bits,
	  info.mclk_hz / 1e6,
	  (info.mclk_hz * (info.ram_bus_bits / 8.0)) / 1e9);
  printf ("  engine  %.3f MHz (xtal 14.31818 MHz)\n", info.eclk_hz / 1e6);
  printf ("  dac     3 x 8 bit, R pin 1, G pin 2, B pin 3\n");
  printf ("  mode    %u bpp, %s, output %s\n",
	  info.bpp,
	  (info.bpp >= 16) ? "direct colour" : "8bpp CLUT",
	  info.dpms_active ? "on" : "off (DPMS)");
  printf ("  vclk    %.6f MHz (%.0f Hz)\n", info.vclk_hz / 1e6, info.vclk_hz);
  printf ("  rate    %.6f MSPS (%.2f%% of the frame active)\n",
	  info.eff_sample_rate_hz / 1e6, info.duty_cycle_pct);
  printf ("  crtc    %ux%u active (%u samples/frame), %ux%u total\n",
	  info.hactive, info.vactive, (uint32_t) info.hactive * info.vactive,
	  info.htotal, info.vtotal);
  if (info.dpms_active)
    {
      double vs_hz = 0.0, meas_vclk = 0.0, meas_duty = 0.0;
      if (bigusbdac_measure_clocks (dev, 0.30, &vs_hz, &meas_vclk,
				    &meas_duty) == 0)
	{
	  printf ("  live    vsync %.3f Hz -> vclk %.4f MHz, DE %.2f%%\n",
		  vs_hz, meas_vclk / 1e6, meas_duty);
	}
      else
	{
	  printf ("  live    no vsync, CRTC stalled or blanked\n");
	}
    }
  printf ("  limits  1.57-390 MHz, 450 with -O, ~35.8 MSPS over USB\n");
}

/* Replay a CARRIER_HZ tone from SDRAM; if CHIRP_HZ > 0, sweep it by
   +-CHIRP_HZ with the PLL until a signal.  Return 0 or 1.  */
static int
run_cyclic_tone (bigusbdac_dev_t *dev, double carrier_hz, double req_dac_hz,
		 size_t req_samples, int iq_mode, int overdrive,
		 double chirp_hz)
{
  double max_dac = overdrive ? (double) BIGUSBDAC_MAX_DAC_OVERDRIVE_HZ
    : (double) BIGUSBDAC_MAX_DAC_NOMINAL_HZ;
  /* Cap 24bpp replay at the SDRAM bandwidth.  */
  if (iq_mode && max_dac > 335000000.0)
    max_dac = 335000000.0;

  double dac_hz = req_dac_hz;
  if (dac_hz <= 0.0)
    {
      if (carrier_hz * 4.0 <= max_dac && carrier_hz * 4.0 >= 20000000.0)
	dac_hz = carrier_hz * 4.0;
      else if (carrier_hz * 2.5 <= max_dac && carrier_hz * 2.5 >= 20000000.0)
	dac_hz = carrier_hz * 2.5;
      else
	dac_hz = max_dac;
    }

  struct bigusbdac_pll pll;
  if (bigusbdac_calc_pll (dac_hz, overdrive, &pll) < 0)
    {
      fprintf (stderr, "Failed to compute PLL for %.3f MHz\n", dac_hz / 1e6);
      return 1;
    }
  dac_hz = pll.pixel_hz;

  /* 512 lines unless -n says otherwise.  */
  size_t n_samp = req_samples ? req_samples
    : (iq_mode ? (2560UL * 512UL) : (3840UL * 512UL));
  size_t max_s = iq_mode ? BIGUSBDAC_MAX_CYCLIC_24BPP_SAMPLES
    : BIGUSBDAC_MAX_CYCLIC_8BPP_SAMPLES;
  if (n_samp > max_s)
    n_samp = max_s;

  /* The carrier's alias below Fs/2, and whether it is inverted.  */
  double zone_k = floor (carrier_hz / dac_hz + 0.5);
  double alias_f = carrier_hz - zone_k * dac_hz;
  int inverted = (alias_f < 0.0);
  if (inverted)
    alias_f = -alias_f;

  double cycles = rint (alias_f * (double) n_samp / dac_hz);
  double actual_base = cycles * dac_hz / (double) n_samp;
  double actual_rf = (zone_k == 0.0) ? actual_base
    : (zone_k * dac_hz + (inverted ? -actual_base : actual_base));

  size_t bps = iq_mode ? 3U : 1U;
  uint8_t *buf = malloc (n_samp * bps);
  if (!buf)
    return 1;

  double w_step = 2.0 * M_PI * cycles / (double) n_samp;
  if (!iq_mode)
    {
      for (size_t i = 0; i < n_samp; i++)
	{
	  double v = cos (w_step * (double) i);
	  int s = (int) lrint (128.0 + 126.0 * v);
	  buf[i] = (uint8_t) (s < 0 ? 0 : (s > 255 ? 255 : s));
	}
    }
  else
    {
      /* BGR888: B = Q, G mid scale, R = I.  */
      for (size_t i = 0; i < n_samp; i++)
	{
	  double ph = w_step * (double) i;
	  double iv = cos (ph);
	  double qv = inverted ? -sin (ph) : sin (ph);
	  buf[3 * i + 0] = (uint8_t) lrint (128.0 + 126.0 * qv);
	  buf[3 * i + 1] = 0x80;
	  buf[3 * i + 2] = (uint8_t) lrint (128.0 + 126.0 * iv);
	}
    }

  double actual_dac = 0.0;
  size_t loaded_px = 0;
  int rc = bigusbdac_start_cyclic (dev,
				   iq_mode ? BIGUSBDAC_MODE_CYCLIC_RGB24
				   : BIGUSBDAC_MODE_CYCLIC_8BPP,
				   dac_hz, buf, n_samp, overdrive, &actual_dac,
				   &loaded_px);
  free (buf);
  if (rc < 0)
    {
      fprintf (stderr, "bigusbdac_start_cyclic failed: %s\n", strerror (-rc));
      return 1;
    }

  struct bigusbdac_hw_info hinfo;
  bigusbdac_get_info (dev, &hinfo);

  printf ("Replaying %s from SDRAM\n",
	  iq_mode ? "24-bit I/Q (R = I, B = Q)" : "8-bit real (R = G = B)");
  printf ("  wave  %zu samples (%.2f MiB, %.2f%% of the frame active)\n",
	  loaded_px, (loaded_px * bps) / (1024.0 * 1024.0),
	  hinfo.duty_cycle_pct);
  printf ("  dac   %.6f MHz (SR2B=0x%02x SR2C=0x%02x)\n",
	  actual_dac / 1e6, pll.sr2b, pll.sr2c);
  printf ("  rf    %.6f MHz (image k=%.0f, no USB traffic)\n",
	  actual_rf / 1e6, zone_k);

  if (chirp_hz > 0.0)
    {
      printf ("Chirping the PLL +/- %.1f kHz, ^C to stop\n", chirp_hz / 1e3);
      signal (SIGINT, on_sig);
      signal (SIGTERM, on_sig);
      double t = 0.0;
      while (!g_stop)
	{
	  double scale =
	    1.0 + (chirp_hz / actual_rf) * sin (2.0 * M_PI * 2.0 * t);
	  (void) bigusbdac_tune_pll (dev, actual_dac * scale, overdrive, NULL);
	  usleep (5000);
	  t += 0.005;
	}
      (void) bigusbdac_tune_pll (dev, actual_dac, overdrive, NULL);
    }
  return 0;
}

/* Print the options.  */
static void
usage (const char *prog)
{
  fprintf (stderr,
	   "Usage: %s [options]\n"
	   "  -d, --dev PATH         device node"
	   " (default: first /dev/sisusbvga*)\n"
	   "  -i, --info             show chip, SDRAM, clocks and DAC state\n"
	   "  -s, --rate HZ          set the DAC clock (1.57e6 .. 450e6)\n"
	   "  -O, --overdrive        let the PLL go past 390 MHz, up to 450\n"
	   "  -c, --cyclic-tone HZ   load a carrier into SDRAM and replay it\n"
	   "  -q, --iq               24-bit I/Q, R = I, B = Q\n"
	   "  -n, --samples N        tone length (max 7741440 at 8bpp)\n"
	   "  -C, --chirp HZ         sweep the tone +/- HZ with the PLL\n"
	   "  -p, --iq-clut DEG      load the 16x16 I/Q CLUT rotated by DEG\n"
	   "      --read-sr IDX      read sequencer register SR[IDX]\n"
	   "      --write-sr IDX=VAL write SR[IDX]\n"
	   "      --read-cr IDX      read CRTC register CR[IDX]\n"
	   "      --write-cr IDX=VAL write CR[IDX]\n"
	   "  -x, --stop             blank and put the DACs in DPMS off\n"
	   "  -R, --reset            USB reset the 0711:0900\n", prog);
}

/* Do what the options ask; with none, print the state.  */
int
main (int argc, char **argv)
{
  const char *devpath = NULL;
  int do_info = 0, do_stop = 0, do_reset = 0, iq_mode = 0, overdrive = 0;
  double set_rate = 0.0, cyclic_hz = 0.0, chirp_hz = 0.0;
  double iq_clut_deg = -9999.0;
  size_t n_samples = 0;
  int r_sr = -1, w_sr = -1, w_sr_val = 0, r_cr = -1, w_cr = -1, w_cr_val = 0;

  static const struct option lopts[] = {
    {"dev", required_argument, 0, 'd'},
    {"info", no_argument, 0, 'i'},
    {"rate", required_argument, 0, 's'},
    {"overdrive", no_argument, 0, 'O'},
    {"cyclic-tone", required_argument, 0, 'c'},
    {"iq", no_argument, 0, 'q'},
    {"samples", required_argument, 0, 'n'},
    {"chirp", required_argument, 0, 'C'},
    {"iq-clut", required_argument, 0, 'p'},
    {"read-sr", required_argument, 0, 1001},
    {"write-sr", required_argument, 0, 1002},
    {"read-cr", required_argument, 0, 1003},
    {"write-cr", required_argument, 0, 1004},
    {"stop", no_argument, 0, 'x'},
    {"reset", no_argument, 0, 'R'},
    {"help", no_argument, 0, 'h'},
    {0, 0, 0, 0}
  };

  int opt;
  while ((opt = getopt_long (argc, argv, "d:is:Oc:qn:C:p:xRh",
			     lopts, NULL)) != -1)
    {
      switch (opt)
	{
	case 'd':
	  devpath = optarg;
	  break;
	case 'i':
	  do_info = 1;
	  break;
	case 's':
	  set_rate = strtod (optarg, NULL);
	  break;
	case 'O':
	  overdrive = 1;
	  break;
	case 'c':
	  cyclic_hz = strtod (optarg, NULL);
	  break;
	case 'q':
	  iq_mode = 1;
	  break;
	case 'n':
	  n_samples = (size_t) strtoull (optarg, NULL, 0);
	  break;
	case 'C':
	  chirp_hz = strtod (optarg, NULL);
	  break;
	case 'p':
	  iq_clut_deg = atof (optarg);
	  break;
	case 1001:
	  r_sr = (int) strtoul (optarg, NULL, 0);
	  break;
	case 1002:
	  {
	    char *eq = strchr (optarg, '=');
	    if (!eq)
	      {
		usage (argv[0]);
		return 2;
	      }
	    *eq = '\0';
	    w_sr = (int) strtoul (optarg, NULL, 0);
	    w_sr_val = (int) strtoul (eq + 1, NULL, 0);
	    break;
	  }
	case 1003:
	  r_cr = (int) strtoul (optarg, NULL, 0);
	  break;
	case 1004:
	  {
	    char *eq = strchr (optarg, '=');
	    if (!eq)
	      {
		usage (argv[0]);
		return 2;
	      }
	    *eq = '\0';
	    w_cr = (int) strtoul (optarg, NULL, 0);
	    w_cr_val = (int) strtoul (eq + 1, NULL, 0);
	    break;
	  }
	case 'x':
	  do_stop = 1;
	  break;
	case 'R':
	  do_reset = 1;
	  break;
	default:
	  usage (argv[0]);
	  return (opt == 'h') ? 0 : 2;
	}
    }

  if (argc == 1)
    do_info = 1;

  if (do_reset)
    {
      int rc = bigusbdac_usb_reset ();
      if (rc < 0)
	{
	  fprintf (stderr, "USB reset failed (%s); try with sudo.\n",
		   strerror (-rc));
	  return 1;
	}
      printf ("USB 0711:0900 reset complete.\n");
      if (argc == 2)
	return 0;
    }

  bigusbdac_dev_t *dev = NULL;
  int rc = bigusbdac_open (&dev, devpath);
  if (rc < 0)
    {
      fprintf (stderr, "Failed to open BigUSBDAC (%s): %s\n",
	       devpath ? devpath : "auto", strerror (-rc));
      return 1;
    }

  if (w_sr >= 0)
    {
      bigusbdac_write_sr (dev, (uint8_t) w_sr, (uint8_t) w_sr_val);
      printf ("Wrote SR[0x%02x] = 0x%02x\n", w_sr, w_sr_val);
    }
  if (r_sr >= 0)
    {
      uint8_t v = 0;
      bigusbdac_read_sr (dev, (uint8_t) r_sr, &v);
      printf ("SR[0x%02x] = 0x%02x\n", r_sr, v);
    }
  if (w_cr >= 0)
    {
      bigusbdac_write_cr (dev, (uint8_t) w_cr, (uint8_t) w_cr_val);
      printf ("Wrote CR[0x%02x] = 0x%02x\n", w_cr, w_cr_val);
    }
  if (r_cr >= 0)
    {
      uint8_t v = 0;
      bigusbdac_read_cr (dev, (uint8_t) r_cr, &v);
      printf ("CR[0x%02x] = 0x%02x\n", r_cr, v);
    }
  if (iq_clut_deg > -9000.0)
    {
      bigusbdac_set_clut_iq_cartesian (dev, iq_clut_deg, 1.0);
      printf ("I/Q CLUT loaded, phase %.1f deg\n", iq_clut_deg);
    }
  if (set_rate > 0.0 && cyclic_hz <= 0.0)
    {
      double actual = 0.0;
      struct bigusbdac_pll pll;
      if (bigusbdac_calc_pll (set_rate, overdrive, &pll) == 0 &&
	  bigusbdac_tune_pll (dev, set_rate, overdrive, &actual) == 0)
	{
	  printf ("PLL %.6f MHz -> %.6f MHz (VCO %.2f MHz, SR2B=0x%02x"
		  " SR2C=0x%02x, error %+.1f Hz)\n",
		  set_rate / 1e6, actual / 1e6, pll.vco_hz / 1e6, pll.sr2b,
		  pll.sr2c, actual - set_rate);
	}
    }
  if (cyclic_hz > 0.0)
    {
      int trc = run_cyclic_tone (dev, cyclic_hz, set_rate, n_samples,
				 iq_mode, overdrive, chirp_hz);
      bigusbdac_close (dev);
      return trc;
    }
  if (do_stop)
    {
      bigusbdac_stop (dev);
      printf ("Output blanked, DACs off.\n");
    }
  if (do_info)
    print_hw_info (dev);

  bigusbdac_close (dev);
  return 0;
}
