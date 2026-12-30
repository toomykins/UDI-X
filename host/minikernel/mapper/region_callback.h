/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_REGION_CALLBACK_H
#define MK_REGION_CALLBACK_H

/* Queue cbfn(gcb) to run in the region owning gcb's channel end. */
static void
region_callback(udi_cb_t *gcb, void (*cbfn)(udi_cb_t *))
{
	_udi_region_t *region = ((_udi_channel_t *)gcb->channel)->chan_region;
	_udi_cb_t *_cb = _UDI_CB_TO_HEADER(gcb);

	_cb->cb_flags |= _UDI_CB_CALLBACK;
	_cb->cb_func = (_udi_callback_func_t *)cbfn;
	_cb->op_idx = _UDI_CT_CANCEL;
	REGION_LOCK(region);
	_UDI_REGION_Q_APPEND(region, &_cb->cb_qlink);
	if (!REGION_IS_ACTIVE(region) && !REGION_IN_SCHED_Q(region)) {
		_OSDEP_REGION_SCHEDULE(region);		/* unlocks */
		return;
	}
	REGION_UNLOCK(region);
}

#endif
