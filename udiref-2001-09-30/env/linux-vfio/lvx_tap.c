/*
 * env/linux-vfio/lvx_tap.c -- the NIC mapper's Linux end: a TAP
 * interface whose frames are the UDI NIC's frames.  C99/POSIX.
 *
 *   TAP readable  -> lvx_nic_tx (a frame the NIC cannot take now waits,
 *                    and the TAP is not read until it went);
 *   NIC Rx queue  -> write to TAP (lvx_tap_pump, every loop turn);
 *   NIC link      -> TAP carrier (TUNSETCARRIER).
 *
 * The TAP gets the NIC's MAC so that the host stack and the device agree
 * on which unicast frames the device's filter passes.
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
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/if_tun.h>

#include "lvx_glue.h"
#include "lvx_nic.h"

#ifndef TUNSETCARRIER
#define TUNSETCARRIER _IOW('T', 226, int)
#endif

static int tapfd = -1;
static int carrier = -1;
static unsigned long n_to_nic, n_to_tap, n_drop_nic, n_drop_tap;

/*
 * A frame the NIC cannot take yet (no free Tx CB) is held here, and the
 * TAP fd leaves the epoll set until it is sent: the kernel's TAP queue is
 * the back-pressure, as a full Tx ring would be for a kernel driver.
 */
static unsigned char pend[2048];
static ssize_t pend_len;

static int
send_pending(void)
{
	int r = lvx_nic_tx(pend, (unsigned long)pend_len);

	if (r == LVX_NIC_BUSY)
		return 0;
	if (r == 0)
		n_to_nic++;
	else
		n_drop_nic++;		/* not ready / bad length: drop */
	pend_len = 0;
	return 1;
}

static void
on_tap(void *arg)
{
	int i;

	(void)arg;
	for (i = 0; i < 32; i++) {	/* bounded: let Rx and timers run */
		pend_len = read(tapfd, pend, sizeof pend);
		if (pend_len <= 0) {
			pend_len = 0;
			return;
		}
		if (!send_pending()) {
			lvx_loop_del_fd(tapfd);
			return;
		}
		/* let the Tx region run before the next frame */
		while (lvx_env_poll())
			;
	}
}

int
lvx_tap_open(const char *name, const uint8_t mac[6])
{
	struct ifreq ifr;
	int s;

	tapfd = open("/dev/net/tun", O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (tapfd < 0) {
		perror("linux-vfio: /dev/net/tun");
		return -1;
	}
	memset(&ifr, 0, sizeof ifr);
	ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
	snprintf(ifr.ifr_name, IFNAMSIZ, "%s", name);
	if (ioctl(tapfd, TUNSETIFF, &ifr) < 0) {
		perror("linux-vfio: TUNSETIFF");
		goto fail;
	}
	s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	if (s >= 0) {
		ifr.ifr_hwaddr.sa_family = ARPHRD_ETHER;
		memcpy(ifr.ifr_hwaddr.sa_data, mac, 6);
		if (ioctl(s, SIOCSIFHWADDR, &ifr) < 0)
			perror("linux-vfio: SIOCSIFHWADDR");
		close(s);
	}
	if (lvx_loop_add_fd(tapfd, on_tap, NULL) < 0)
		goto fail;
	fprintf(stderr, "linux-vfio: TAP %s, MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
		ifr.ifr_name, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
	return 0;
fail:
	close(tapfd);
	tapfd = -1;
	return -1;
}

void
lvx_tap_pump(void)
{
	unsigned char f[2048];
	long n;
	int link;

	if (tapfd < 0)
		return;
	if (pend_len > 0 && send_pending())
		(void)lvx_loop_add_fd(tapfd, on_tap, NULL);
	link = lvx_nic_link();
	if (link >= 0 && link != carrier) {
		carrier = link;
		if (ioctl(tapfd, TUNSETCARRIER, &link) < 0 && errno != EINVAL)
			perror("linux-vfio: TUNSETCARRIER");
		fprintf(stderr, "linux-vfio: link %s\n", link ? "up" : "down");
	}
	while ((n = lvx_nic_rx(f, sizeof f)) > 0) {
		if (write(tapfd, f, (size_t)n) == n)
			n_to_tap++;
		else
			n_drop_tap++;
	}
}

void
lvx_tap_stats(unsigned long st[4])
{
	st[0] = n_to_nic;
	st[1] = n_to_tap;
	st[2] = n_drop_nic;
	st[3] = n_drop_tap;
}
