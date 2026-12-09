// SPDX-License-Identifier: GPL-2.0-or-later
/* piiod_fast.h - single-header client for piiod's fast streaming mode (TCP/UDP, port 30433).
 *
 * Adapted from pluto-iiod's host/piiod_fast.h for OnAir SDR:
 *   - Non-blocking TCP connect with configurable timeout so probing a stock Pluto without piiod fails fast.
 *   - Short SO_RCVTIMEO on data/control sockets so reads return 0 on timeout and callers can check stop flags.
 *   - piiod_cancel() to wake a blocked read immediately on stop/retune.
 *   - Detects TCP control EOF in UDP mode so reconnect triggers cleanly on disconnect or quiesce.
 *   - C++20-clean casts.
 */
#ifndef PIIOD_FAST_H
#define PIIOD_FAST_H
#include <stddef.h>
#include <stdint.h>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET    piiod_sock;
typedef long long piiod_ssize;
#define PIIOD_INVALID_SOCK INVALID_SOCKET
#else
#include <sys/types.h>
typedef int     piiod_sock;
typedef ssize_t piiod_ssize;
#define PIIOD_INVALID_SOCK (-1)
#endif

#define PIIOD_MAGIC 0x31514950u /* "PIQ1" little endian */
#define PIIOD_FLAG_XRUN 1u
#define PIIOD_FLAG_STATUS 2u
#define PIIOD_FLAG_DMA_TIMEOUT 4u
#ifndef PIIOD_REORDER
#define PIIOD_REORDER (16u << 20) /* UDP reassembly window, bytes (14 MB effective < 16.7M-sample IqRing threshold in CS8) */
#endif

typedef struct {
  piiod_sock ctl, udp;
  int        is_udp;
  int        ctl_closed;
  size_t     sample_size, block_bytes;
  /* UDP reassembly */
  uint8_t *ring, *have; /* data, and one fill flag per byte */
  uint64_t base;        /* stream offset of ring[rpos], the next byte to hand out; UINT64_MAX before the first datagram */
  uint64_t high;        /* end of the newest datagram seen */
  size_t   rpos;
  uint64_t datagrams;
  /* TCP RX: data bytes left in the current record */
  uint64_t tcp_left;
  /* counters */
  uint64_t bytes, lost_bytes, late_datagrams, xruns, dma_timeouts;
} piiod_stream;

int         piiod_open_timeout(piiod_stream* s, const char* host, int port, const char* dev, const char* mask_hex,
                               unsigned samples, const char* opts, int connect_timeout_ms);
piiod_ssize piiod_read(piiod_stream* s, void* buf, size_t len);
piiod_ssize piiod_write(piiod_stream* s, const void* buf, size_t len);
void        piiod_cancel(piiod_stream* s);
void        piiod_close(piiod_stream* s);

#ifdef PIIOD_FAST_IMPL
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#define PIIOD_CLOSE closesocket
#define PIIOD_SHUT_BOTH SD_BOTH
#ifndef SIO_UDP_CONNRESET
#define SIO_UDP_CONNRESET _WSAIOW(IOC_VENDOR, 12)
#endif
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#define PIIOD_CLOSE close
#define PIIOD_SHUT_BOTH SHUT_RDWR
#endif

#define PIIOD_HDR 16u

static int piiod_last_was_timeout(void)
{
#ifdef _WIN32
  int e = WSAGetLastError();
  return e == WSAETIMEDOUT || e == WSAEWOULDBLOCK;
#else
  return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
#endif
}

static void piiod_set_rcvtimeo(piiod_sock fd, int ms)
{
#ifdef _WIN32
  DWORD tv = (DWORD)ms;
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof tv);
#else
  struct timeval tv;
  tv.tv_sec  = ms / 1000;
  tv.tv_usec = (ms % 1000) * 1000;
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof tv);
#endif
}

static int piiod_set_nonblock(piiod_sock fd, int nb)
{
#ifdef _WIN32
  u_long mode = nb ? 1 : 0;
  return ioctlsocket(fd, FIONBIO, &mode);
#else
  int fl = fcntl(fd, F_GETFL, 0);
  if (fl < 0)
    return -1;
  return fcntl(fd, F_SETFL, nb ? (fl | O_NONBLOCK) : (fl & ~O_NONBLOCK));
#endif
}

static int piiod_connect_timeout(piiod_sock fd, const struct sockaddr* addr, int addrlen, int timeout_ms)
{
  if (timeout_ms <= 0)
    return connect(fd, addr, addrlen);
  if (piiod_set_nonblock(fd, 1) != 0)
    return connect(fd, addr, addrlen);
  int r = connect(fd, addr, addrlen);
  if (r == 0) {
    piiod_set_nonblock(fd, 0);
    return 0;
  }
#ifdef _WIN32
  int e = WSAGetLastError();
  if (e != WSAEWOULDBLOCK && e != WSAEINPROGRESS) {
    piiod_set_nonblock(fd, 0);
    return -1;
  }
  fd_set wfds, efds;
  FD_ZERO(&wfds);
  FD_ZERO(&efds);
  FD_SET(fd, &wfds);
  FD_SET(fd, &efds);
  struct timeval tv;
  tv.tv_sec  = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;
  int sr = select(0, NULL, &wfds, &efds, &tv);
  if (sr <= 0 || FD_ISSET(fd, &efds)) {
    piiod_set_nonblock(fd, 0);
    return -1;
  }
  int so_err = 0;
  int slen   = sizeof so_err;
  if (getsockopt(fd, SOL_SOCKET, SO_ERROR, (char*)&so_err, &slen) != 0 || so_err != 0) {
    piiod_set_nonblock(fd, 0);
    return -1;
  }
#else
  if (errno != EINPROGRESS) {
    piiod_set_nonblock(fd, 0);
    return -1;
  }
  struct pollfd p;
  p.fd      = fd;
  p.events  = POLLOUT;
  p.revents = 0;
  int sr    = poll(&p, 1, timeout_ms);
  if (sr <= 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) {
    piiod_set_nonblock(fd, 0);
    return -1;
  }
  int       so_err = 0;
  socklen_t slen   = sizeof so_err;
  if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &slen) != 0 || so_err != 0) {
    piiod_set_nonblock(fd, 0);
    return -1;
  }
#endif
  piiod_set_nonblock(fd, 0);
  return 0;
}

static int piiod_recv_all(piiod_sock fd, void* b, size_t n)
{
  size_t got = 0;
  while (got < n) {
    int r = recv(fd, (char*)b + got, (int)(n - got), 0);
    if (r == 0)
      return -1;
    if (r < 0) {
      if (got == 0 && piiod_last_was_timeout())
        return 1; /* clean timeout before any bytes of this record */
      return -1;
    }
    got += (size_t)r;
  }
  return 0;
}

static uint32_t piiod_le32(const uint8_t* p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t piiod_le64(const uint8_t* p)
{
  return (uint64_t)piiod_le32(p) | ((uint64_t)piiod_le32(p + 4) << 32);
}

static void piiod_count(piiod_stream* s, uint32_t f)
{
  if (f & PIIOD_FLAG_XRUN)
    s->xruns++;
  if (f & PIIOD_FLAG_DMA_TIMEOUT)
    s->dma_timeouts++;
}

/* status records on the control connection (UDP RX and TX), without blocking */
static void piiod_poll_status(piiod_stream* s)
{
  for (;;) {
#ifdef _WIN32
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(s->ctl, &rfds);
    struct timeval tv = {0, 0};
    if (select(0, &rfds, NULL, NULL, &tv) <= 0)
      return;
    u_long avail = 0;
    ioctlsocket(s->ctl, FIONREAD, &avail);
    if (avail == 0) {
      /* readable with 0 bytes available means peer closed the TCP connection */
      char tmp;
      if (recv(s->ctl, &tmp, 1, MSG_PEEK) <= 0)
        s->ctl_closed = 1;
      return;
    }
    if (avail < 16)
      return;
#else
    struct pollfd p = {s->ctl, POLLIN, 0};
    if (poll(&p, 1, 0) <= 0)
      return;
    if (p.revents & (POLLHUP | POLLERR | POLLNVAL)) {
      s->ctl_closed = 1;
      return;
    }
    if (!(p.revents & POLLIN))
      return;
#endif
    uint8_t h[16];
    int     rc = piiod_recv_all(s->ctl, h, 16);
    if (rc != 0) {
      if (rc < 0)
        s->ctl_closed = 1;
      return;
    }
    piiod_count(s, piiod_le32(h + 4));
  }
}

int piiod_open_timeout(piiod_stream* s, const char* host, int port, const char* dev, const char* mask_hex,
                       unsigned samples, const char* opts, int connect_timeout_ms)
{
  memset(s, 0, sizeof *s);
  s->ctl = s->udp = PIIOD_INVALID_SOCK;
#ifdef _WIN32
  WSADATA w;
  WSAStartup(MAKEWORD(2, 2), &w);
#endif
  struct addrinfo hints, *ai = NULL;
  memset(&hints, 0, sizeof hints);
  char pstr[16];
  hints.ai_family   = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  snprintf(pstr, sizeof pstr, "%d", port);
  if (getaddrinfo(host, pstr, &hints, &ai) != 0 || !ai)
    return -1;
  s->ctl = socket(AF_INET, SOCK_STREAM, 0);
  if (s->ctl == PIIOD_INVALID_SOCK) {
    freeaddrinfo(ai);
    return -1;
  }
  int one = 1, big = 8 << 20;
  setsockopt(s->ctl, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof one);
  setsockopt(s->ctl, SOL_SOCKET, SO_RCVBUF, (const char*)&big, sizeof big);
  setsockopt(s->ctl, SOL_SOCKET, SO_SNDBUF, (const char*)&big, sizeof big);
  if (piiod_connect_timeout(s->ctl, ai->ai_addr, (int)ai->ai_addrlen, connect_timeout_ms) != 0) {
    freeaddrinfo(ai);
    piiod_close(s);
    return -1;
  }
  piiod_set_rcvtimeo(s->ctl, connect_timeout_ms > 0 ? (connect_timeout_ms < 1000 ? 1000 : connect_timeout_ms) : 2000);

  const char* o = opts ? opts : "";
  char        line[512], extra[64] = "", rest[256] = "";
  /* options other than "udp" are passed through */
  for (const char* p = o; *p;) {
    while (*p == ' ')
      p++;
    const char* e = p;
    while (*e && *e != ' ')
      e++;
    if (e - p == 3 && !strncmp(p, "udp", 3))
      s->is_udp = 1;
    else if (e > p && strlen(rest) + (size_t)(e - p) + 2 < sizeof rest) {
      strncat(rest, p, (size_t)(e - p));
      strcat(rest, " ");
    }
    p = e;
  }
  if (s->is_udp) {
    /* our UDP port; punch one datagram to the server's fast port so a stateful firewall lets the stream in */
    s->udp = socket(AF_INET, SOCK_DGRAM, 0);
    if (s->udp == PIIOD_INVALID_SOCK) {
      freeaddrinfo(ai);
      piiod_close(s);
      return -1;
    }
    int rb = 64 << 20;
    setsockopt(s->udp, SOL_SOCKET, SO_RCVBUF, (const char*)&rb, sizeof rb);
#ifdef _WIN32
    BOOL  off = FALSE;
    DWORD ret = 0;
    WSAIoctl(s->udp, SIO_UDP_CONNRESET, &off, sizeof off, NULL, 0, &ret, NULL, NULL); /* ignore ICMP unreachable */
#endif
    struct sockaddr_in me;
    memset(&me, 0, sizeof me);
    me.sin_family = AF_INET;
    if (bind(s->udp, (struct sockaddr*)&me, sizeof me) != 0) {
      freeaddrinfo(ai);
      piiod_close(s);
      return -1;
    }
    socklen_t ml = sizeof me;
    getsockname(s->udp, (struct sockaddr*)&me, &ml);
    sendto(s->udp, "punch", 5, 0, ai->ai_addr, (int)ai->ai_addrlen);
    snprintf(extra, sizeof extra, "udp=%u", (unsigned)ntohs(me.sin_port));
    piiod_set_rcvtimeo(s->udp, 250);
  }
  freeaddrinfo(ai);

  int n = snprintf(line, sizeof line, "STREAM %s %s %u %s %s\n", dev, mask_hex, samples, extra, rest);
  if (n <= 0 || send(s->ctl, line, n, 0) != n) {
    piiod_close(s);
    return -1;
  }
  char   r[32];
  size_t k = 0;
  while (k < sizeof r - 1 && recv(s->ctl, r + k, 1, 0) == 1 && r[k] != '\n')
    k++;
  r[k]    = 0;
  long ss = strtol(r, NULL, 10);
  if (ss <= 0) {
    piiod_close(s);
    return (int)(ss ? ss : -1);
  }
  s->sample_size = (size_t)ss;
  s->block_bytes = (size_t)ss * samples;
  piiod_set_rcvtimeo(s->ctl, 250);
  if (s->is_udp) {
    s->ring = (uint8_t*)calloc(1, PIIOD_REORDER);
    s->have = (uint8_t*)calloc(1, PIIOD_REORDER);
    s->base = 0;
    s->rpos = 0;
    if (!s->ring || !s->have) {
      piiod_close(s);
      return -1;
    }
  }
  return 0;
}

/* RX over UDP: drains datagrams into the reorder ring and batches contiguous bytes up to `len` before returning,
 * avoiding per-datagram wakeups at high sample rates. A hole is given up on (zeros, counted in lost_bytes) once
 * newer data is a whole window ahead. Returns >0 bytes, 0 on receive timeout, <0 on fatal error. */
static piiod_ssize piiod_read_udp(piiod_stream* s, uint8_t* out, size_t len)
{
  uint8_t      d[2048];
  const size_t R = PIIOD_REORDER, slack = 2u << 20; /* > 1 MB block so workers=2 never outruns the ring before holes flush */
  size_t       ready = 0;
  for (;;) {
    if (s->ctl_closed)
      return ready ? (piiod_ssize)ready : -1;
    while (ready < len) {
      size_t i = (s->rpos + ready) % R, n = len - ready;
      if (n > R - i)
        n = R - i;
      if (!s->have[i]) {
        if (s->high + slack <= s->base + ready + R)
          break; /* still waiting for this byte */
        const uint8_t* f    = (const uint8_t*)memchr(s->have + i, 1, n);
        size_t         hole = f ? (size_t)(f - (s->have + i)) : n;
        memset(out + ready, 0, hole);
        s->lost_bytes += hole;
        ready += hole;
        continue;
      }
      const uint8_t* z   = (const uint8_t*)memchr(s->have + i, 0, n);
      size_t         run = z ? (size_t)(z - (s->have + i)) : n;
      memcpy(out + ready, s->ring + i, run);
      memset(s->have + i, 0, run);
      ready += run;
    }
    if (ready >= len) {
      s->rpos = (s->rpos + ready) % R;
      s->base += ready;
      s->bytes += ready;
      return (piiod_ssize)ready;
    }
    int n = recv(s->udp, (char*)d, (int)sizeof d, 0);
    if (n < (int)PIIOD_HDR) {
#ifdef _WIN32
      if (n < 0 && WSAGetLastError() == WSAECONNRESET)
        continue;
#endif
      if (n < 0) {
        if (piiod_last_was_timeout()) {
          piiod_poll_status(s);
          if (ready > 0) {
            s->rpos = (s->rpos + ready) % R;
            s->base += ready;
            s->bytes += ready;
            return (piiod_ssize)ready;
          }
          return s->ctl_closed ? -1 : 0;
        }
        return ready ? (piiod_ssize)ready : -1;
      }
      continue;
    }
    if (piiod_le32(d) != PIIOD_MAGIC)
      continue;
    uint64_t off = piiod_le64(d + 8);
    size_t   dl  = (size_t)n - PIIOD_HDR;
    if (off < s->base + ready) {
      s->late_datagrams++;
      continue;
    }
    if (off + dl > s->high)
      s->high = off + dl;
    if (off + dl > s->base + ready + R) /* beyond the window: lost; the window gets forced forward */
      continue;
    size_t pos = (s->rpos + (size_t)(off - s->base)) % R, first = dl;
    if (first > R - pos)
      first = R - pos;
    memcpy(s->ring + pos, d + PIIOD_HDR, first);
    memset(s->have + pos, 1, first);
    if (first < dl) {
      memcpy(s->ring, d + PIIOD_HDR + first, dl - first);
      memset(s->have, 1, dl - first);
    }
    if ((++s->datagrams & 1023) == 0)
      piiod_poll_status(s);
  }
}

piiod_ssize piiod_read(piiod_stream* s, void* buf, size_t len)
{
  if (s->is_udp)
    return piiod_read_udp(s, (uint8_t*)buf, len);
  /* TCP: records of [16-byte header][one whole block]; status records carry no data */
  while (s->tcp_left == 0) {
    uint8_t h[16];
    int     rc = piiod_recv_all(s->ctl, h, 16);
    if (rc > 0)
      return 0; /* timeout */
    if (rc < 0)
      return -1;
    uint32_t f = piiod_le32(h + 4);
    piiod_count(s, f);
    if (!(f & PIIOD_FLAG_STATUS))
      s->tcp_left = s->block_bytes;
  }
  if (len > s->tcp_left)
    len = (size_t)s->tcp_left;
  int r = recv(s->ctl, (char*)buf, (int)(len > (1u << 30) ? (1u << 30) : len), 0);
  if (r == 0)
    return -1;
  if (r < 0)
    return piiod_last_was_timeout() ? 0 : -1;
  s->tcp_left -= (uint64_t)r;
  s->bytes += (uint64_t)r;
  return r;
}

piiod_ssize piiod_write(piiod_stream* s, const void* buf, size_t len)
{
  piiod_poll_status(s);
  if (s->ctl_closed)
    return -1;
  size_t put = 0;
  while (put < len) {
    int r = send(s->ctl, (const char*)buf + put, (int)(len - put), 0);
    if (r <= 0)
      return -1;
    put += (size_t)r;
  }
  s->bytes += len;
  return (piiod_ssize)len;
}

void piiod_cancel(piiod_stream* s)
{
  if (s->udp != PIIOD_INVALID_SOCK)
    shutdown(s->udp, PIIOD_SHUT_BOTH);
  if (s->ctl != PIIOD_INVALID_SOCK)
    shutdown(s->ctl, PIIOD_SHUT_BOTH);
}

void piiod_close(piiod_stream* s)
{
  if (s->udp != PIIOD_INVALID_SOCK) {
    PIIOD_CLOSE(s->udp);
    s->udp = PIIOD_INVALID_SOCK;
  }
  if (s->ctl != PIIOD_INVALID_SOCK) {
    PIIOD_CLOSE(s->ctl);
    s->ctl = PIIOD_INVALID_SOCK;
  }
  free(s->ring);
  free(s->have);
  s->ring = s->have = NULL;
  s->ctl_closed     = 0;
}
#endif /* PIIOD_FAST_IMPL */
#endif /* PIIOD_FAST_H */
