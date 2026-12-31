/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* kit_serial_*, over the minikernel's client of udi_x_serial. That has one port. */
#include "kit.h"
#include "mk_serial.h"

int kit_serial_linked(void) { return KIT_HAS_SERIAL; }

int
kit_serial_count(void)
{
	#if KIT_HAS_SERIAL
	return mk_serial_ready();
#else
	return 0;
#endif
}

#if KIT_HAS_SERIAL

int
kit_serial_speed(int port, unsigned baud)
{
	const struct mk_serial_line line = { baud, 8, 0, 0, 0, 0, 0 };
	enum mk_serial_status status;
	int result = KIT_NONE;

	kit_enter("kit_serial_speed");
	if (port == 0 && mk_serial_ready()) {
		result = KIT_BUSY;
		if (mk_serial_set_line(0, &line) == 0) {
			kit_wait_begin("the serial port");
			while (!mk_serial_ctrl_done(0, &status))
				kit_wait_turn();
			/* All but the speed is what each port has. So it is the speed that is wrong. */
			result = status == MK_SERIAL_OK ? 0 :
				 status == MK_SERIAL_TIMEOUT || status == MK_SERIAL_ABORTED ? KIT_FAILED : KIT_BAD;
		}
	}
	kit_leave();
	return result;
}

long
kit_serial_write(int port, const void *data, size_t size)
{
	const char *from = data;
	long result = KIT_NONE;

	kit_enter("kit_serial_write");
	if (port == 0 && mk_serial_ready()) {
		const struct mk_serial_tx *tx = mk_serial_tx();
		unsigned bad = tx->failed + tx->aborted + tx->terminated;
		size_t done = 0;

		kit_wait_begin("the serial port");
		while (mk_serial_ready() && (done < size || tx->waiting != 0)) {
			done += mk_serial_write(from + done, size - done);
			kit_wait_turn();
		}
		result = done < size ? KIT_NONE :
			 tx->failed + tx->aborted + tx->terminated != bad ? KIT_FAILED : (long)size;
	}
	kit_leave();
	return result;
}

long
kit_serial_read(int port, void *data, size_t size)
{
	long result = KIT_NONE;

	kit_enter("kit_serial_read");
	if (port == 0 && mk_serial_ready())
		result = (long)mk_serial_read(data, size);
	kit_leave();
	return result;
}

#else

int
kit_serial_speed(int port, unsigned baud)
{
	(void)port;
	(void)baud;
	return KIT_NONE;
}

long
kit_serial_write(int port, const void *data, size_t size)
{
	(void)port;
	(void)data;
	(void)size;
	return KIT_NONE;
}

long
kit_serial_read(int port, void *data, size_t size)
{
	(void)port;
	(void)data;
	(void)size;
	return KIT_NONE;
}

#endif
