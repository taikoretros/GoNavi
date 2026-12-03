/*
 * poll.h  --  The PSP C library has select() but no poll(). gps_nmea.c and the
 * HTTPS GPS server use poll(), so this provides it on top of select().
 */
#ifndef PSP_COMPAT_POLL_H
#define PSP_COMPAT_POLL_H

#include <sys/select.h>

#define POLLIN   0x0001
#define POLLPRI  0x0002
#define POLLOUT  0x0004
#define POLLERR  0x0008
#define POLLHUP  0x0010
#define POLLNVAL 0x0020

typedef unsigned int nfds_t;

struct pollfd {
    int   fd;
    short events;
    short revents;
};

int poll(struct pollfd *fds, nfds_t nfds, int timeout_ms);

#endif /* PSP_COMPAT_POLL_H */
