/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The switches between test.c and late.c, which cannot see each other. */
#include "fault.h"

int fwcfg_hold, fwcfg_fault, fwcfg_late_ends;
