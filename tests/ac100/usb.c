/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Synthetic F3307 control interfaces. No live device or modem commands. */
#include "fixture.h"

static udi_usbdi_client_ops_t *client;
static unsigned control, wdm, bad_pair, wrong_notice, transfers, responses;
static struct buffer incoming;
static unsigned char payload[96];

static udi_buf_t *input(const unsigned char *data, unsigned length)
{
	assert(!incoming.bytes && length <= sizeof payload);
	memcpy(payload, data, length);
	incoming.bytes = payload;
	incoming.buf.buf_size = length;
	return &incoming.buf;
}

void udi_buf_free(udi_buf_t *buf)
{
	assert(buf == &incoming.buf && incoming.bytes);
	incoming.bytes = NULL;
}

void udi_usbdi_bind_req(udi_usbdi_bind_cb_t *cb)
{
	unsigned char desc[] = {
		18,1,0,2,0,0,0,64,0xdb,0x0b,0x0a,0x19,0,1,0,0,0,1,
		9,2,0,0,1,1,0,0x80,50,
		9,4,control,0,1,2,wdm ? 9 : 2,0,0,
		7,5,0x81,3,8,0,1,
		5,0x24,6,control,bad_pair ? 7 : control+1,
		9,4,control+1,0,2,10,0,0,0,
		7,5,0x82,2,0,2,0,
		7,5,3,2,0,2,0
	};
	unsigned n = wdm ? 43 : sizeof desc;
	desc[20] = n - 18;
	desc[22] = wdm ? 1 : 2;
	assert(cb->meta_version == UDI_USBDI_VERSION);
	cb->desc_buf = input(desc, n);
	cb->intfc_num = control;
	cb->speed = UDI_USB_SPEED_HIGH;
	cb->max_ctrl = cb->max_xfer = 512;
	client->bind_ack_op(cb, UDI_OK);
}

void udi_usbdi_intfc_req(udi_usbdi_intfc_cb_t *cb)
{
	assert(!bad_pair && cb->intfc_num == control + !wdm);
	assert(cb->op == UDI_USBDI_INTFC_OPEN || cb->op == UDI_USBDI_INTFC_CLOSE ||
	       (!wdm && cb->op == UDI_USBDI_INTFC_CLAIM));
	client->intfc_ack_op(cb, UDI_OK);
}

void udi_usbdi_xfer_req(udi_usbdi_xfer_cb_t *cb)
{
	static const unsigned char message[] = {1, 2, 3};
	unsigned char notice[] = {0xa1, 1, 0, 0, control + wrong_notice, 0, 0, 0};
	++transfers;
	assert(cb->timeout_ms == 1000);
	if (cb->ep_addr == 0x81) {
		assert(wdm && cb->length == sizeof notice);
		cb->data_buf = input(notice, sizeof notice);
		cb->actual = sizeof notice;
	} else if (cb->flags & UDI_USBDI_XFER_IN) {
		if (wdm) {
			assert(!cb->ep_addr && cb->setup[1] == 1 && cb->setup[4] == control);
			++responses;
		} else {
			assert(cb->ep_addr == 0x82);
		}
		cb->data_buf = input(message, sizeof message);
		cb->actual = sizeof message;
	} else {
		assert(!wdm && !cb->ep_addr && !cb->length);
		assert(cb->setup[1] == 0x22 && cb->setup[2] == 3 && cb->setup[4] == control);
	}
	client->xfer_ack_op(cb, UDI_OK);
}

void udi_usbdi_unbind_req(udi_usbdi_bind_cb_t *cb) { client->unbind_ack_op(cb); }
void udi_usbdi_event_res(udi_usbdi_event_cb_t *cb) { (void)cb; abort(); }

void test_modem(void)
{
	static const unsigned channels[] = {1, 3, 5, 8, 9};
	unsigned char data[516];
	client = (udi_usbdi_client_ops_t *)modem_init.ops_init_list[0].ops_vector;
	for (unsigned i = 0; i < sizeof channels / sizeof *channels; ++i) {
		control = channels[i];
		wdm = control == 5 || control == 8;
		transfers = responses = 0;
		start(&modem_init, 0, 0, UDI_OK);
		gio_open();
		xfer(UDI_GIO_OP_READ, 0, data, 4, UDI_OK);
		assert(data[0] == control && data[1] == (wdm ? 9 : 2));
		assert(!transfers);
		if (wdm) {
			wrong_notice = 1;
			xfer(UDI_GIO_OP_READ, 8, data, sizeof data, UDI_STAT_HW_PROBLEM);
			assert(!responses);
			wrong_notice = 0;
		} else {
			data[0] = 3;
			xfer(UDI_GIO_OP_WRITE, 4, data, 1, UDI_OK);
		}
		memset(data, 0xff, sizeof data);
		xfer(UDI_GIO_OP_READ, 8, data, sizeof data, UDI_OK);
		assert(responses == wdm && UDI_ATTR32_GET(data) == 3);
		assert(data[4] == 1 && data[5] == 2 && data[6] == 3);
		for (unsigned j = 7; j < sizeof data; ++j)
			assert(!data[j]);
		gio_close();
		stop(UDI_OK);
		assert(!incoming.bytes);
	}
	/* Interface 7 belongs to Ethernet, never to an ACM channel. */
	control = 1;
	wdm = 0;
	bad_pair = 1;
	start(&modem_init, 0, 0, UDI_STAT_CANNOT_BIND);
	assert(!incoming.bytes);
	puts("PASS F3307 ACM and WDM channels, interface isolation and short reads");
}
