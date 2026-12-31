/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* if_ure.c with the PHY drivers that attach to it, as in the GENERIC kernel. */
#include <sys/param.h>
#include <sys/queue.h>
#include <net/if_media.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include <dev/mii/miivar.h>
#include <dev/usb/if_urereg.h>
#include "shim.h"

extern struct cfdriver ure_cd, rgephy_cd, rlphy_cd, ukphy_cd;
extern const struct cfattach ure_ca, rgephy_ca, rlphy_ca, ukphy_ca;

struct cfdata shim_driver = { &ure_ca, &ure_cd, NULL };
struct cfdata shim_children[] = {
	{ &rgephy_ca, &rgephy_cd, NULL }, { &rlphy_ca, &rlphy_cd, NULL }, { &ukphy_ca, &ukphy_cd, NULL }, { 0 }
};

struct ifnet *shim_ifnet(struct device *d) { return &((struct ure_softc *)d)->ure_ac.ac_if; }
