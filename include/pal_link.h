/* pal_link.h -- the PAL link: the transmitter sends a pal_hello, then
   the studio its active lines, HACT bytes each, from a frame's line 0.  */

#ifndef PAL_LINK_H
#define PAL_LINK_H

#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define PAL_LINK_MAGIC "PALLINK1"
#define PAL_LINK_PORT  "9100"

struct pal_hello		/* transmitter to studio, host order */
{
  char magic[8];
  double fs_hz;			/* DAC clock, crystal error included */
  uint32_t htot, hact, vtot, vact;
  uint32_t levels;		/* 64 or 256 */
  uint32_t blank_level;		/* DAC code outside the active part */
};

/* Send all N bytes of BUF if SENDING, else receive them; 0 or -1.  */
static inline int
pal_link_full (int fd, void *buf, size_t n, int sending)
{
  uint8_t *p = buf;
  while (n)
    {
      ssize_t r = sending ? send (fd, p, n, MSG_NOSIGNAL) : recv (fd, p, n, 0);
      if (r < 0 && errno == EINTR)
	continue;
      if (r <= 0)
	return -1;
      p += r;
      n -= (size_t) r;
    }
  return 0;
}

/* Split ADDR, "[tcp:]host[:port]", into HOST and PORT.  */
static inline void
pal_link_split (const char *addr, char *host, size_t hn, char *port, size_t pn)
{
  if (strncmp (addr, "tcp:", 4) == 0)
    addr += 4;
  const char *c = strrchr (addr, ':');
  snprintf (host, hn, "%.*s", c ? (int) (c - addr) : (int) strlen (addr),
	    addr);
  snprintf (port, pn, "%s", c ? c + 1 : PAL_LINK_PORT);
}

/* A socket listening on ADDR if LISTENING, else connected to it; or -1.  */
static inline int
pal_link_socket (const char *addr, int listening)
{
  char host[256], port[16];
  pal_link_split (addr, host, sizeof (host), port, sizeof (port));
  struct addrinfo hints, *ai, *a;
  memset (&hints, 0, sizeof (hints));
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = listening ? AI_PASSIVE : 0;
  if (getaddrinfo (host[0] ? host : NULL, port, &hints, &ai) != 0)
    return -1;
  int fd = -1;
  for (a = ai; a; a = a->ai_next)
    {
      fd = socket (a->ai_family, a->ai_socktype, a->ai_protocol);
      if (fd < 0)
	continue;
      int one = 1, big = 8 << 20;
      setsockopt (fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof (one));
      setsockopt (fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof (one));
      setsockopt (fd, SOL_SOCKET, listening ? SO_RCVBUF : SO_SNDBUF, &big,
		  sizeof (big));
      if (listening ? (bind (fd, a->ai_addr, a->ai_addrlen) == 0
		       && listen (fd, 1) == 0)
	  : connect (fd, a->ai_addr, a->ai_addrlen) == 0)
	break;
      close (fd);
      fd = -1;
    }
  freeaddrinfo (ai);
  return fd;
}

#endif /* PAL_LINK_H */
