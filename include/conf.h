/* conf.h -- read KEY=value config files.  Needs _GNU_SOURCE.  */

#ifndef CONF_H
#define CONF_H

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>

#define CONF_MAX 256		/* settings in one file */

struct conf
{
  char path[PATH_MAX];
  char root[PATH_MAX];		/* top directory */
  int n;
  char *key[CONF_MAX];
  char *val[CONF_MAX];
};

/* Says whether KEY may be in the file.  */
typedef int (*conf_known_fn) (const char *key);

/* Is WORD in the NULL-terminated LIST?  */
static inline int
conf_in (const char *word, const char *const *list)
{
  for (; *list; list++)
    if (strcmp (word, *list) == 0)
      return 1;
  return 0;
}

/* Is V one of the space separated WORDS?  */
static inline int
conf_word_in (const char *v, const char *words)
{
  size_t n = strlen (v);
  for (const char *p = words;;)
    {
      const char *e = strchr (p, ' ');
      size_t l = e ? (size_t) (e - p) : strlen (p);
      if (l == n && strncmp (p, v, n) == 0)
	return 1;
      if (!e)
	return 0;
      p = e + 1;
    }
}

/* The value of KEY, or NULL.  */
static inline const char *
conf_get (const struct conf *c, const char *key)
{
  for (int i = 0; i < c->n; i++)
    if (strcmp (c->key[i], key) == 0)
      return c->val[i];
  return NULL;
}

/* Report an error at LINE of the file (none if 0); return -1.  */
static inline int
conf_err (const struct conf *c, int line, const char *fmt, ...)
{
  va_list ap;
  fprintf (stderr, "%s: %s", program_invocation_short_name, c->path);
  if (line > 0)
    fprintf (stderr, ":%d", line);
  fputs (": ", stderr);
  va_start (ap, fmt);
  vfprintf (stderr, fmt, ap);
  va_end (ap);
  fputc ('\n', stderr);
  return -1;
}

/* Report KEY's value as bad, saying why in FMT; return -1.  */
static inline int
conf_bad (const struct conf *c, const char *key, const char *fmt, ...)
{
  char why[256];
  va_list ap;
  va_start (ap, fmt);
  vsnprintf (why, sizeof (why), fmt, ap);
  va_end (ap);
  const char *v = conf_get (c, key);
  return conf_err (c, 0, "%s='%s': %s", key, v ? v : "", why);
}

/* Skip the digits at *P; nonzero if there were any.  */
static inline int
conf_digits (const char **p)
{
  const char *s = *p;
  while (**p >= '0' && **p <= '9')
    (*p)++;
  return *p > s;
}

/* Check that KEY is a whole number in LO..HI, or LO up if HI < 0.  */
static inline int
conf_uint (const struct conf *c, const char *key, long lo, long hi)
{
  const char *v = conf_get (c, key), *p = v;
  if (!conf_digits (&p) || *p)
    return conf_bad (c, key, "must be a whole number");
  unsigned long n = strtoul (v, NULL, 10);
  if ((lo > 0 || hi >= 0)
      && (n < (unsigned long) lo || (hi >= 0 && n > (unsigned long) hi)))
    return conf_bad (c, key, "must be %ld..%ld", lo, hi);
  return 0;
}

/* Check that KEY is a decimal number.  */
static inline int
conf_num (const struct conf *c, const char *key)
{
  const char *p = conf_get (c, key);
  if (*p == '+' || *p == '-')
    p++;
  if (!conf_digits (&p) || (*p == '.' && (p++, !conf_digits (&p))) || *p)
    return conf_bad (c, key, "must be a number");
  return 0;
}

/* Check that KEY is one of the space separated WORDS.  */
static inline int
conf_oneof (const struct conf *c, const char *key, const char *words)
{
  if (conf_word_in (conf_get (c, key), words))
    return 0;
  return conf_bad (c, key, "must be one of: %s", words);
}

/* Parse P, line LINE of the file, into C.  Keys must be KNOWN.  */
static inline int
conf_line (struct conf *c, char *p, int line, conf_known_fn known)
{
  while (isspace ((unsigned char) *p))
    p++;
  if (!*p || *p == '#')
    return 0;

  char *k = p;
  if (!isalpha ((unsigned char) *p) && *p != '_')
    return conf_err (c, line, "expected KEY=value");
  while (isalnum ((unsigned char) *p) || *p == '_')
    p++;
  char *kend = p;
  while (isspace ((unsigned char) *p))
    p++;
  if (*p != '=')
    return conf_err (c, line, "expected KEY=value");
  *kend = '\0';
  p++;
  while (isspace ((unsigned char) *p))
    p++;

  char *v = p;
  if (*v == '"' || *v == '\'')
    {
      char *e = strchr (v + 1, *v), *r = e ? e + 1 : NULL;
      while (r && isspace ((unsigned char) *r))
	r++;
      if (!r || (*r && *r != '#'))
	return conf_err (c, line, "unquoted or unterminated quote");
      *e = '\0';
      v++;
    }
  else
    {
      /* A # after a space starts a comment.  */
      for (char *q = v; *q; q++)
	if (isspace ((unsigned char) q[0]) && q[1] == '#')
	  {
	    *q = '\0';
	    break;
	  }
      size_t n = strlen (v);
      while (n && isspace ((unsigned char) v[n - 1]))
	v[--n] = '\0';
    }

  if (!known (k))
    return conf_err (c, line, "unknown setting '%s'", k);
  if (conf_get (c, k))
    return conf_err (c, line, "'%s' is set twice", k);
  if (c->n == CONF_MAX)
    return conf_err (c, line, "too many settings");
  c->key[c->n] = strdup (k);
  c->val[c->n] = strdup (v);
  if (!c->key[c->n] || !c->val[c->n])
    return conf_err (c, line, "out of memory");
  c->n++;
  return 0;
}

/* Put the top directory, the one above the program's, in ROOT.  */
static inline void
conf_find_root (char *root, size_t n)
{
  ssize_t l = readlink ("/proc/self/exe", root, n - 1);
  if (l <= 0)
    {
      snprintf (root, n, ".");
      return;
    }
  root[l] = '\0';
  for (int up = 0; up < 2; up++)
    {
      char *sl = strrchr (root, '/');
      if (!sl || sl == root)
	{
	  snprintf (root, n, "/");
	  return;
	}
      *sl = '\0';
    }
}

/* Read PATH, or DFLT in the top directory if PATH is NULL, taking only
   the keys KNOWN accepts.  Checks the syntax, not the values.  */
static inline int
conf_parse (struct conf *c, const char *path, const char *dflt,
	    conf_known_fn known)
{
  memset (c, 0, sizeof (*c));
  conf_find_root (c->root, sizeof (c->root));
  int pl = path ? snprintf (c->path, sizeof (c->path), "%s", path)
    : snprintf (c->path, sizeof (c->path), "%s/%s", c->root, dflt);
  if (pl < 0 || (size_t) pl >= sizeof (c->path))
    {
      fprintf (stderr, "%s: config path too long\n",
	       program_invocation_short_name);
      return -1;
    }

  FILE *f = fopen (c->path, "r");
  if (!f)
    {
      fprintf (stderr, "%s: can't read config '%s'%s%s%s\n",
	       program_invocation_short_name, c->path,
	       path ? "" : " (copy ", path ? "" : dflt,
	       path ? "" : ".example there)");
      return -1;
    }
  char *raw = NULL;
  size_t cap = 0;
  ssize_t len;
  int line = 0, rc = 0;
  while (rc == 0 && (len = getline (&raw, &cap, f)) >= 0)
    {
      line++;
      if (len > 0 && raw[len - 1] == '\n')
	raw[len - 1] = '\0';
      rc = conf_line (c, raw, line, known);
    }
  free (raw);
  fclose (f);
  return rc ? -1 : 0;
}

/* Put path P from the file, absolute, ~/... or from the top directory,
   in OUT.  -1 if it doesn't fit.  */
static inline int
conf_path (const struct conf *c, const char *p, char *out, size_t n)
{
  const char *home = getenv ("HOME");
  int l;
  if (p[0] == '/')
    l = snprintf (out, n, "%s", p);
  else if (p[0] == '~' && p[1] == '/')
    l = snprintf (out, n, "%s/%s", home ? home : "", p + 2);
  else
    l = snprintf (out, n, "%s/%s", c->root, p);
  return l < 0 || (size_t) l >= n ? -1 : 0;
}

#endif
