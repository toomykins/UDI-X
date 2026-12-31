/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* build.sh compiles udi_uas so that it calls the two functions here instead of
 * udi_usbdi_xfer_req() and udi_buf_read(). They change what goes to the
 * device, and what the driver sees of its answers. faults.h has the list. */
#define UDI_VERSION		0x101
#define UDI_USBDI_VERSION	0x091
#include <udi.h>
#include <udi_usbdi.h>
#include "faults.h"

#undef udi_usbdi_xfer_req
#undef udi_buf_read
udi_usbdi_xfer_req_op_t udi_usbdi_xfer_req;
void udi_buf_read(udi_buf_t *src_buf, udi_size_t src_off, udi_size_t src_len,
		  void *dst_mem);

#define STATUS_LEN	512		/* only status transfers have this length */
#define TOO_LONG	0x7FFFFFFFUL	/* udi_usbd answers UDI_USB_ERROR */

static int fault, after;	/* after F_TMF_REFUSED */
static udi_usbdi_xfer_cb_t *status;	/* the status pipe's */

static int
is(int which)
{
	if (fault != which)
		return 0;
	fault = F_NONE;
	return 1;
}

static void
changed(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_usbdi_xfer_cb_t *x = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);

	x->data_buf = buf;
	udi_usbdi_xfer_req(x);
}

static void
change(udi_usbdi_xfer_cb_t *x, udi_size_t at, udi_ubit8_t value)
{
	udi_buf_write(changed, UDI_GCB(x), &value, 1, x->data_buf, at, 1,
		      UDI_NULL_BUF_PATH);
}

/* An IU for the device. The CDB is in bytes 16 to 31 of a command. The test
 * uses TEST UNIT READY and READ(10). */
static void
iu_out(udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t iu[32];

	udi_buf_read(x->data_buf, 0, x->length, iu);
	if (iu[0] == 1 && x->length == 32) {
		udi_ubit8_t control = iu[16] == 0x00 ? iu[21] :
				      iu[16] == 0x28 ? iu[25] : 0;

		if (control != F_NONE) {
			fault = control;
			after = control == F_TMF_REFUSED_TWICE ? F_PLUG : F_NONE;
		}
		if (is(F_COMMAND_ERROR))
			x->length = TOO_LONG;
		else if (is(F_COMMAND_STALL)) {
			change(x, 0, 0x99);
			return;
		}
	} else if (iu[0] == 5 && (fault == F_TMF_REFUSED ||
				  fault == F_TMF_REFUSED_TWICE)) {
		fault = fault == F_TMF_REFUSED ? after : F_TMF_REFUSED;
		change(x, 4, 0x7F);
		return;
	}
	udi_usbdi_xfer_req(x);
}

void
uas_fault_xfer_req(udi_usbdi_xfer_cb_t *x)
{
	if (!(x->flags & UDI_USBDI_XFER_IN)) {
		if (x->length == 16 || x->length == 32) {
			iu_out(x);
			return;
		}
	} else if (x->length == STATUS_LEN && x->data_buf == NULL) {
		status = x;
		if (is(F_STATUS_TIMEOUT))
			x->timeout_ms = 20;
	} else if (is(F_DATA_ERROR))
		x->length = TOO_LONG;
	udi_usbdi_xfer_req(x);
}

/* the endpoint of the data-in pipe becomes that of the status pipe */
static void
bad_descriptors(udi_ubit8_t *d, udi_size_t len)
{
	udi_size_t o;

	for (o = 18; o + 7 <= len && d[o] >= 2; o += d[o])
		if (d[o + 1] == 5 && d[o + 2] == 0x83)
			d[o + 2] = 0x82;
}

void
uas_fault_buf_read(udi_buf_t *buf, udi_size_t off, udi_size_t len, void *mem)
{
	static int plugged;
	udi_ubit8_t *d = mem;

	udi_buf_read(buf, off, len, mem);
	if (status != NULL && buf == status->data_buf) {
		if (d[0] == 4 && is(F_TMF_SILENT))
			d[0] = 0x77;
		else if (d[0] == 3 && is(F_SENSE_TAG))
			d[2] = d[3] = 0xFF;
		else if (d[0] == 3 && is(F_SENSE_LENGTH))
			d[14] = d[15] = 0xFF;
		else if (d[0] == 3 && is(F_SENSE_RESPONSE)) {
			d[0] = 4;
			d[7] = 9;
		}
	} else if (fault == F_PLUG && len >= 18 && d[0] == 18 && d[1] == 1) {
		if (plugged++ == 0)
			bad_descriptors(d, len);
	} else if (fault == F_PLUG && plugged == 2) {
		fault = F_NONE;
		d[0] = d[1] = d[2] = 0xFF;	/* the length of the list */
		d[3] = 0xF0;
	}
}
