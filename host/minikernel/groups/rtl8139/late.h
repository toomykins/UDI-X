/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See late.c. */
#ifndef LATE_H
#define LATE_H

/* Milliseconds before a register script runs. 0: at once. */
extern unsigned late_ms;
/* Scripts that wait for their time. */
extern int late_waiting;

#endif
