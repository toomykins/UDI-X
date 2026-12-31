/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#include <sys/param.h>
#include <net/if.h>
#include <net/if_media.h>
#include <net80211/ieee80211_var.h>
#include <net80211/ieee80211_amrr.h>
#include <net80211/ieee80211_ra.h>
#include <net80211/ieee80211_radiotap.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include <dev/ic/rt2860reg.h>
#include <dev/usb/if_runvar.h>
#include "shim.h"

extern struct cfdriver run_cd;
extern const struct cfattach run_ca;

struct cfdata shim_driver = { &run_ca, &run_cd, NULL };
struct cfdata shim_children[] = { { 0 } };

struct ifnet *shim_ifnet(struct device *d) { return &((struct run_softc *)d)->sc_ic.ic_if; }
struct ieee80211com *shim_wlan(struct device *d) { return &((struct run_softc *)d)->sc_ic; }
