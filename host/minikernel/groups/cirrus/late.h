/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef CIRRUS_LATE_H
#define CIRRUS_LATE_H

/* 1: each of the driver's register scripts waits for a timer before it runs. */
extern int cirrus_late;
/* 1: and it goes on waiting until this is 0 again. */
extern int cirrus_late_hold;
/* The scripts that have waited so far. */
extern unsigned cirrus_late_count;

#endif
