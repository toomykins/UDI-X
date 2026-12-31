/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* kit_net_*, over the minikernel's client of network cards (netmap_mk.c). */
#include "kit.h"
#include "mk_nic.h"

int kit_net_linked(void) { return KIT_HAS_NET; }

#if KIT_HAS_NET

#define SMALLEST	14U
#define LARGEST		1514U
#define LARGEST_VLAN	1518U		/* with a tag of 4 bytes. Drivers hand it over whole */

int kit_net_count(void) { return mk_nic_count(); }
const char *kit_net_driver(int card) { return mk_nic_driver(card); }

int
kit_net_address(int card, uint8_t address[6])
{
	return address == NULL ? KIT_BAD : mk_nic_mac(card, address) == 0 ? 0 : KIT_NONE;
}

int
kit_net_link(int card)
{
	int up = mk_nic_link(card);

	return up < 0 ? KIT_NONE : up;
}

int
kit_net_send(int card, const void *frame, size_t size)
{
	int result;

	if (frame == NULL || size < SMALLEST || size > LARGEST)
		return KIT_BAD;
	kit_enter("kit_net_send");
	result = mk_nic_tx(card, frame, (unsigned)size);
	kit_leave();
	return result == 0 ? 0 : result == -1 ? KIT_BUSY : result == -3 ? KIT_BAD : KIT_NONE;
}

/* The client cuts a frame that does not fit and does not say so. So there must be room. */
long
kit_net_receive(int card, void *frame, size_t size)
{
	int result;

	if (frame == NULL || size < LARGEST_VLAN)
		return KIT_BAD;
	kit_enter("kit_net_receive");
	result = mk_nic_rx(card, frame, size > 65536 ? 65536U : (unsigned)size);
	kit_leave();
	return result < 0 ? KIT_NONE : result;
}

#else

int kit_net_count(void) { return 0; }
const char *kit_net_driver(int card) { (void)card; return "?"; }
int kit_net_address(int card, uint8_t address[6]) { (void)card; (void)address; return KIT_NONE; }
int kit_net_link(int card) { (void)card; return KIT_NONE; }

int
kit_net_send(int card, const void *frame, size_t size)
{
	(void)card;
	(void)frame;
	(void)size;
	return KIT_NONE;
}

long
kit_net_receive(int card, void *frame, size_t size)
{
	(void)card;
	(void)frame;
	(void)size;
	return KIT_NONE;
}

#endif
