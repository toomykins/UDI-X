/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Synchronous fixtures for the public entry points used by these drivers.
 * The bus models supply resources directly, without discovery or scheduling. */
#include "fixture.h"

void *region;
static udi_init_t *module;
static udi_bus_device_ops_t *bus;
static udi_gio_provider_ops_t *gio;
static udi_bus_bind_cb_t parent;
static udi_usbdi_bind_cb_t usb;
static udi_gio_bind_cb_t client;
static udi_ubit32_t address;
static unsigned extent, replies;
static udi_status_t result;

unsigned scratch_capacity(udi_cb_t *cb)
{
	if (cb == UDI_GCB(&parent))
		return module->cb_init_list[0].scratch_requirement;
	/* Only the normal I2C profile uses a separate work CB for PIO. */
	assert(module == &normal_init);
	return module->cb_init_list[1].scratch_requirement;
}

void reply(udi_status_t status)
{
	assert(replies == 0);
	++replies;
	result = status;
}

void expect_reply(udi_status_t expected)
{
	assert(replies == 1 && result == expected);
	replies = 0;
}

void start(udi_init_t *driver, udi_ubit32_t base, unsigned size, udi_status_t expected)
{
	udi_channel_event_cb_t event = {0};
	static unsigned char scratch[8];
	assert(!region && !replies);
	module = driver;
	address = base;
	extent = size;
	region = calloc(1, driver->primary_init_info->rdata_size);
	assert(region);
	UDI_GCB(&event)->context = region;
	event.event = UDI_CHANNEL_BOUND;
	gio = driver == &rtc_init ? NULL :
	      (udi_gio_provider_ops_t *)driver->ops_init_list[1].ops_vector;
	if (driver == &modem_init) {
		udi_usbdi_client_ops_t *ops =
		    (udi_usbdi_client_ops_t *)driver->ops_init_list[0].ops_vector;
		memset(&usb, 0, sizeof usb);
		UDI_GCB(&usb)->context = region;
		event.params.parent_bound.bind_cb = UDI_GCB(&usb);
		ops->channel_event_ind_op(&event);
	} else {
		bus = (udi_bus_device_ops_t *)driver->ops_init_list[0].ops_vector;
		memset(&parent, 0, sizeof parent);
		assert(scratch_capacity(UDI_GCB(&parent)) <= sizeof scratch);
		memset(scratch, 0, sizeof scratch);
		UDI_GCB(&parent)->context = region;
		UDI_GCB(&parent)->scratch = scratch;
		event.params.parent_bound.bind_cb = UDI_GCB(&parent);
		bus->channel_event_ind_op(&event);
	}
	expect_reply(expected);
	if (expected != UDI_OK) {
		free(region);
		region = NULL;
	}
}

void stop(udi_status_t expected)
{
	udi_mgmt_cb_t cb = {0};
	UDI_GCB(&cb)->context = region;
	module->primary_init_info->mgmt_ops->devmgmt_req_op(&cb, UDI_DMGMT_UNBIND, 0);
	expect_reply(expected);
	free(region);
	region = NULL;
}

void gio_open(void)
{
	memset(&client, 0, sizeof client);
	UDI_GCB(&client)->context = region;
	gio->gio_bind_req_op(&client);
	expect_reply(UDI_OK);
}

void gio_close(void)
{
	gio->gio_unbind_req_op(&client);
	expect_reply(UDI_OK);
}

void xfer(unsigned op, unsigned offset, void *data, unsigned size, udi_status_t expected)
{
	udi_gio_xfer_cb_t cb = {0};
	udi_gio_rw_params_t rw = {0};
	struct buffer b = {{size}, data};
	UDI_GCB(&cb)->context = region;
	rw.offset_lo = offset;
	cb.tr_params = &rw;
	cb.op = op;
	cb.data_buf = &b.buf;
	gio->gio_xfer_req_op(&cb);
	expect_reply(expected);
	assert(cb.data_buf == &b.buf);
}

void udi_bus_bind_req(udi_bus_bind_cb_t *cb)
{
	bus->bus_bind_ack_op(cb, NULL, 0, UDI_OK);
}

void udi_bus_unbind_req(udi_bus_bind_cb_t *cb)
{
	bus->bus_unbind_ack_op(cb);
}

void udi_instance_attr_get(udi_instance_attr_get_call_t *done, udi_cb_t *cb,
                           const char *name, udi_ubit32_t id, void *dest, udi_size_t size)
{
	udi_ubit8_t *p = dest;
	assert(!id && size >= 4);
	if (!strcmp(name, "plat_reg0_base")) {
		assert(size >= 8);
		UDI_ATTR32_SET(p, address);
		UDI_ATTR32_SET(p + 4, 0);
		done(cb, UDI_ATTR_ARRAY8, 8);
	} else {
		unsigned value = extent;
		if (!strcmp(name, "plat_clock_frequency"))
			value = address == 0x7000c000 ? 400000 : 100000;
		else
			assert(!strcmp(name, "plat_reg0_size"));
		UDI_ATTR32_SET(p, value);
		done(cb, UDI_ATTR_UBIT32, 4);
	}
}

void udi_cb_alloc(udi_cb_alloc_call_t *done, udi_cb_t *cb, udi_index_t idx,
                  udi_channel_t channel)
{
	size_t size = sizeof(udi_cb_t);
	assert(idx == 2 || (module == &modem_init && idx == 3));
	if (module == &modem_init)
		size = idx == 2 ? sizeof(udi_usbdi_intfc_cb_t) : sizeof(udi_usbdi_xfer_cb_t);
	udi_cb_t *work = calloc(1, size + module->cb_init_list[idx-1].scratch_requirement);
	assert(work);
	work->context = cb->context;
	work->channel = channel;
	work->scratch = (unsigned char *)work + size;
	done(cb, work);
}

void udi_buf_read(udi_buf_t *buf, udi_size_t off, udi_size_t len, void *dst)
{
	assert(off <= buf->buf_size && len <= buf->buf_size - off);
	memcpy(dst, ((struct buffer *)buf)->bytes + off, len);
}

void udi_buf_write(udi_buf_write_call_t *done, udi_cb_t *cb, const void *src,
                   udi_size_t n, udi_buf_t *buf, udi_size_t off, udi_size_t len,
                   udi_buf_path_t path)
{
	assert(!path && n == len && off <= buf->buf_size && len <= buf->buf_size - off);
	memcpy(((struct buffer *)buf)->bytes + off, src, n);
	done(cb, buf);
}

void udi_mem_alloc(udi_mem_alloc_call_t *done, udi_cb_t *cb, udi_size_t n, udi_ubit8_t flags)
{
	assert(!flags);
	done(cb, calloc(1, n));
}

void udi_cb_free(udi_cb_t *cb) { free(cb); }
void udi_mem_free(void *p) { free(p); }
void udi_dma_constraints_free(udi_dma_constraints_t limits) { assert(!limits); }
void *udi_memset(void *p, udi_ubit8_t v, udi_size_t n) { return memset(p, v, n); }
void *udi_memcpy(void *p, const void *q, udi_size_t n) { return memcpy(p, q, n); }
char *udi_strcpy(char *p, const char *q) { return strcpy(p, q); }
udi_sbit8_t udi_memcmp(const void *p, const void *q, udi_size_t n)
{
	int r = memcmp(p, q, n);
	return (r > 0) - (r < 0);
}

void udi_gio_bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t lo, udi_ubit32_t hi,
                      udi_status_t st)
{
	assert(cb == &client && lo && !hi);
	reply(st);
}
void udi_gio_unbind_ack(udi_gio_bind_cb_t *cb) { assert(cb == &client); reply(UDI_OK); }
void udi_gio_xfer_ack(udi_gio_xfer_cb_t *cb) { assert(cb); reply(UDI_OK); }
void udi_gio_xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t st) { assert(cb && st); reply(st); }
void udi_channel_event_complete(udi_channel_event_cb_t *cb, udi_status_t st)
{
	assert(cb && cb->event == UDI_CHANNEL_BOUND);
	reply(st);
}
void udi_devmgmt_ack(udi_mgmt_cb_t *cb, udi_ubit8_t flags, udi_status_t st)
{
	assert(cb && !flags);
	reply(st);
}

/* No enumeration, usage or event delivery is scheduled by this fixture. */
void udi_enumerate_ack(udi_enumerate_cb_t *cb, udi_ubit8_t rc, udi_index_t idx)
{
	(void)cb; (void)rc; (void)idx;
	abort();
}
void udi_usage_res(udi_usage_cb_t *cb) { (void)cb; abort(); }
void udi_final_cleanup_ack(udi_mgmt_cb_t *cb) { (void)cb; abort(); }
void udi_gio_event_res_unused(udi_gio_event_cb_t *cb) { (void)cb; abort(); }

int main(void)
{
	test_platform();
	test_modem();
	assert(!region && !replies);
	return 0;
}
