/* pal_conf.h -- read and check tv/pal.conf, the PAL settings.  */

#ifndef PAL_CONF_H
#define PAL_CONF_H

#include <math.h>

#include "conf.h"

static const char *const pal_keys[] = {
  "CHANNEL", "TX_GAIN", "CRYSTAL_PPM", "TX_LEAD_MS", "TX_DEVICE",
  "RT_PRIO_TX", "COLOUR", "NICAM", "SOURCE", "SOURCE_LOOP",
  "AUDIO_GAIN_DB", "FM_LEVEL_DB", "NICAM_LEVEL_DB", "NOISE_SHAPING",
  "TELETEXT", "LINE_BLANK_FIX",
  NULL
};

/* Is KEY a PAL setting?  */
static inline int
pal_known (const char *key)
{
  return conf_in (key, pal_keys);
}

/* Vision carrier in Hz of channel CH: UHF 21..69, E2..E12 or a
   frequency like 199.25MHz.  0 if it is none of those.  */
static inline double
pal_channel_hz (const char *ch)
{
  const char *p = ch + 1;
  if ((ch[0] == 'E' || ch[0] == 'e') && conf_digits (&p) && !*p)
    {
      int n = atoi (ch + 1);
      if (n >= 2 && n <= 4)
	return 48.25e6 + 7e6 * (n - 2);
      if (n >= 5 && n <= 12)
	return 175.25e6 + 7e6 * (n - 5);
      return 0;
    }
  p = ch;
  if (conf_digits (&p) && !*p)
    {
      int n = atoi (ch);
      return n >= 21 && n <= 69 ? 471.25e6 + 8e6 * (n - 21) : 0;
    }
  p = ch;
  if (conf_digits (&p) && (*p != '.' || (p++, conf_digits (&p)))
      && strcasecmp (p, "MHz") == 0)
    {
      double f = strtod (ch, NULL) * 1e6;
      return f >= 5e6 && f <= 900e6 ? f : 0;
    }
  return 0;
}

/* Is S a SOURCE: bars, screen, file:PATH, url:URL or list:FILE?  */
static inline int
pal_source_ok (const char *s)
{
  return strcmp (s, "bars") == 0 || strcmp (s, "screen") == 0
    || (strncmp (s, "file:", 5) == 0 && s[5])
    || (strncmp (s, "url:", 4) == 0 && s[4])
    || (strncmp (s, "list:", 5) == 0 && s[5]);
}

/* Check that KEY is a number of dB, 0 or less.  */
static inline int
pal_db (const struct conf *c, const char *key)
{
  if (conf_num (c, key))
    return -1;
  if (strtod (conf_get (c, key), NULL) > 0)
    return conf_bad (c, key, "must be 0 or less");
  return 0;
}

/* Is V an audio gain: auto, or -40 to 40 dB?  */
static inline int
pal_audio_ok (const char *v)
{
  const char *p = v;
  if (strcmp (v, "auto") == 0)
    return 1;
  if (*p == '+' || *p == '-')
    p++;
  if (!conf_digits (&p) || (*p == '.' && (p++, !conf_digits (&p))) || *p)
    return 0;
  return fabs (strtod (v, NULL)) <= 40.0;
}

/* Read and check PATH, or tv/pal.conf in the top directory if NULL.  */
static inline int
pal_conf_load (struct conf *c, const char *path)
{
  if (conf_parse (c, path, "tv/pal.conf", pal_known))
    return -1;
  for (int i = 0; pal_keys[i]; i++)
    if (!conf_get (c, pal_keys[i]))
      return conf_err (c, 0, "missing setting %s", pal_keys[i]);

  if (!pal_channel_hz (conf_get (c, "CHANNEL")))
    return conf_bad (c, "CHANNEL", "must be UHF 21..69, E2..E12 or a"
		     " vision carrier like 199.25MHz");
  if (conf_num (c, "TX_GAIN"))
    return -1;
  if (!(strtod (conf_get (c, "TX_GAIN"), NULL) > 0))
    return conf_bad (c, "TX_GAIN", "must be above 0");
  if (conf_num (c, "CRYSTAL_PPM") || conf_uint (c, "TX_LEAD_MS", 0, -1)
      || conf_uint (c, "TX_DEVICE", 0, -1)
      || conf_uint (c, "RT_PRIO_TX", 0, 99)
      || conf_oneof (c, "COLOUR", "pal mono")
      || conf_oneof (c, "NICAM", "0 1")
      || conf_oneof (c, "SOURCE_LOOP", "0 1")
      || (!pal_audio_ok (conf_get (c, "AUDIO_GAIN_DB"))
	  && conf_bad (c, "AUDIO_GAIN_DB",
		       "must be auto or a gain of -40 to 40 dB"))
      || pal_db (c, "FM_LEVEL_DB") || pal_db (c, "NICAM_LEVEL_DB")
      || conf_oneof (c, "NOISE_SHAPING", "0 1")
      || conf_oneof (c, "TELETEXT", "0 1")
      || conf_oneof (c, "LINE_BLANK_FIX", "0 1 link"))
    return -1;

  if (!pal_source_ok (conf_get (c, "SOURCE")))
    return conf_bad (c, "SOURCE", "must be bars, screen, file:PATH,"
		     " url:URL or list:FILE");
  return 0;
}

#endif
