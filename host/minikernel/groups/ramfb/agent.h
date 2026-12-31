/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef AGENT_H
#define AGENT_H

/* Suspend or resume the first instance of a driver. Returns its status. */
unsigned agent_power(const char *driver, int resume);

/* Unload a driver, which unbinds it, and load it again. Returns 0 if that
 * went well. */
unsigned agent_reload(const char *driver);

#endif
