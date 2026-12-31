/*
 * env/linux-vfio/lvx_loop.c -- the process main loop and the host
 * services the env core calls (lvx_host_*, lvx_backend.h).  C99/POSIX.
 *
 * One thread.  Everything that can wake the process is a file descriptor
 * in one epoll set: VFIO IRQ eventfds, the TAP fd, a signalfd.  The env's
 * own deadlines (timers) become the epoll timeout.  A wait is:
 *
 *     run the idle hooks (device models only);
 *     epoll_wait(timeout);
 *     for each ready fd: its callback (IRQ: read the eventfd FIRST, then
 *     run the ISRs, so an interrupt that arrives while they run is a new
 *     count and wakes the next wait instead of being lost).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/epoll.h>
#include <sys/signalfd.h>

#include "lvx_glue.h"

#define MAX_WATCH	32
#define MAX_IDLE	8

typedef struct {
	int fd;			/* -1: free (or removed) */
	int dead;		/* removed during this wait: an event for it
				 * may still be in the batch; not reusable
				 * until the batch is done */
	void (*cb)(void *);
	void *arg;
} watch_t;

static int epfd = -1;
static watch_t watches[MAX_WATCH];
static void (*idle[MAX_IDLE])(void);
static int nidle;
volatile int lvx_stop;

static void
on_signal(void *arg)
{
	struct signalfd_siginfo si;
	int fd = (int)(intptr_t)arg;

	while (read(fd, &si, sizeof si) == (ssize_t)sizeof si)
		lvx_stop = 1;
}

int
lvx_loop_init(void)
{
	sigset_t set;
	int i, sfd;

	for (i = 0; i < MAX_WATCH; i++)
		watches[i].fd = -1;
	epfd = epoll_create1(EPOLL_CLOEXEC);
	if (epfd < 0)
		return -1;
	sigemptyset(&set);
	sigaddset(&set, SIGINT);
	sigaddset(&set, SIGTERM);
	if (sigprocmask(SIG_BLOCK, &set, NULL) < 0)
		return -1;
	sfd = signalfd(-1, &set, SFD_NONBLOCK | SFD_CLOEXEC);
	if (sfd < 0)
		return -1;
	return lvx_loop_add_fd(sfd, on_signal, (void *)(intptr_t)sfd);
}

int
lvx_loop_add_fd(int fd, void (*cb)(void *), void *arg)
{
	struct epoll_event ev;
	int i;

	for (i = 0; i < MAX_WATCH && (watches[i].fd >= 0 || watches[i].dead);
	     i++)
		;
	if (i == MAX_WATCH)
		return -1;
	watches[i].fd = fd;
	watches[i].cb = cb;
	watches[i].arg = arg;
	memset(&ev, 0, sizeof ev);
	ev.events = EPOLLIN;
	ev.data.ptr = &watches[i];
	if (epoll_ctl(epfd, EPOLL_CTL_ADD, fd, &ev) < 0) {
		watches[i].fd = -1;
		return -1;
	}
	return 0;
}

void
lvx_loop_del_fd(int fd)
{
	int i;

	for (i = 0; i < MAX_WATCH; i++)
		if (watches[i].fd == fd) {
			epoll_ctl(epfd, EPOLL_CTL_DEL, fd, NULL);
			watches[i].fd = -1;	/* an event already fetched
						 * for it is skipped */
			watches[i].dead = 1;
		}
}

void
lvx_loop_add_idle(void (*fn)(void))
{
	if (nidle < MAX_IDLE)
		idle[nidle++] = fn;
}

void
lvx_host_wait(long ms)
{
	struct epoll_event ev[16];
	watch_t *w;
	int i, n;

	for (i = 0; i < nidle; i++)
		idle[i]();
	if (lvx_stop)
		ms = 0;
	n = epoll_wait(epfd, ev, 16, ms < 0 ? -1 : (int)ms);
	for (i = 0; i < n; i++) {
		w = ev[i].data.ptr;
		if (w->fd >= 0)
			w->cb(w->arg);
	}
	for (i = 0; i < MAX_WATCH; i++)
		watches[i].dead = 0;
}

void
lvx_pump(long max_ms)
{
	long t;
	int did = 0;

	while (lvx_env_poll())
		did = 1;
	if (did)
		return;		/* the caller may have work from it first */
	t = lvx_env_next_ms();
	if (t < 0 || t > max_ms)
		t = max_ms;
	lvx_host_wait(t);
	while (lvx_env_poll())
		;
}

/* ---- host services for the env core --------------------------------- */

void *
lvx_host_alloc(unsigned long size)
{
	return malloc(size);
}

void
lvx_host_free(void *p)
{
	free(p);
}

/*
 * udi_x_mono_now, declared in the udi_x_common
 * block of every meta header.  CLOCK_MONOTONIC is machine-wide, never goes
 * backwards and stops in suspend, as the contract asks.  Defined on the
 * udi_x_mono_t layout alone to avoid importing a meta header.
 */
struct udi_x_mono_env {
	uint32_t	sec;
	uint32_t	nsec;
};

void udi_x_mono_now(struct udi_x_mono_env *t);

void
udi_x_mono_now(struct udi_x_mono_env *t)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	t->sec = (uint32_t)ts.tv_sec;
	t->nsec = (uint32_t)ts.tv_nsec;
}

unsigned long
lvx_host_now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (unsigned long)((uint64_t)ts.tv_sec * 1000u +
			       (uint64_t)ts.tv_nsec / 1000000u);
}

void
lvx_host_udelay(unsigned long usec)
{
	struct timespec t0, t;
	uint64_t ns;

	if (usec >= 100) {
		t.tv_sec = usec / 1000000;
		t.tv_nsec = (long)(usec % 1000000) * 1000;
		while (nanosleep(&t, &t) < 0 && errno == EINTR)
			;
		return;
	}
	/* short delays: spin, a sleep would overshoot them by ~50 us */
	clock_gettime(CLOCK_MONOTONIC, &t0);
	do {
		clock_gettime(CLOCK_MONOTONIC, &t);
		ns = (uint64_t)(t.tv_sec - t0.tv_sec) * 1000000000u +
		     (uint64_t)t.tv_nsec - (uint64_t)t0.tv_nsec;
	} while (ns < (uint64_t)usec * 1000u);
}

void
lvx_host_log(const char *buf, unsigned long len)
{
	ssize_t r;

	while (len > 0) {
		r = write(2, buf, len);
		if (r < 0 && errno == EINTR)
			continue;
		if (r <= 0)
			return;
		buf += r;
		len -= (unsigned long)r;
	}
}

void
lvx_host_abort(void)
{
	fflush(stdout);
	abort();
}
