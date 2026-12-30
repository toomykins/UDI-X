/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* USB-only boot. The host waits for our serial markers before injecting
 * reports or changing the topology. All observations come from UDI. */
#include <stddef.h>
#include "mk.h"
#include "mk_udi.h"
#include "mk_input.h"
#include "smap_disk.h"

struct reports {
	unsigned keyboard, mouse;
	int key, button, x, y;
};

enum phase { ATTACH, PRESS, RELEASE, DETACH };

static int
receive(struct reports *r, unsigned round, enum phase phase)
{
	struct mk_input e;
	int rc;

	while ((rc = mk_input_read(&e)) > 0) {
		unsigned *id = e.keyboard ? &r->keyboard : &r->mouse;
		if (e.type == MK_ATTACH && phase == ATTACH && !*id) {
			*id = e.id;
		} else if (*id != e.id) {
			return 0;
		} else if (e.type == MK_REMOVE && phase == DETACH) {
			*id = 0;
		} else if (e.type == MK_REPORT && (phase == PRESS || phase == RELEASE)) {
			/* HID keyboard page, buttons, and generic desktop X/Y. */
			if (e.keyboard && e.page == 7 && e.usage == 4 + round)
				r->key = e.value;
			else if (!e.keyboard && e.page == 9 && e.usage == 1)
				r->button = e.value;
			else if (!e.keyboard && e.page == 1 && e.usage == 0x30)
				r->x += e.value;
			else if (!e.keyboard && e.page == 1 && e.usage == 0x31)
				r->y += e.value;
			else
				return 0;
		} else {
			return 0;
		}
	}
	return rc == 0;
}

static int
wait_for(struct reports *r, unsigned round, enum phase phase)
{
	mk_u64 until = mk_ticks + 15000;
	mk_u32 flags;
	int sign = round ? -1 : 1;

	while (mk_ticks < until) {
		mk_udi_run(1);
		if (!receive(r, round, phase))
			break;
		switch (phase) {
		case ATTACH:
			if (r->keyboard && r->mouse && smap_ready(round))
				return 1;
			break;
		case PRESS:
		case RELEASE:
			if (r->key == (phase == PRESS) && r->button == (phase == PRESS) &&
			    r->x == 17 * sign && r->y == -9 * sign)
				return 1;
			break;
		case DETACH:
			if (!r->keyboard && !r->mouse && !smap_ready(round) &&
			    !smap_info(round, NULL, NULL, NULL, &flags) && (flags & SMAP_GONE))
				return 1;
			break;
		}
	}
	mk_printf("FAIL: USB round %u phase %d keyboard %u mouse %u key %d button %d "
		  "motion %d,%d disk ready %d\n", round, phase, r->keyboard,
		  r->mouse, r->key, r->button, r->x, r->y, smap_ready(round));
	return 0;
}

int
mk_usb_tests(unsigned irq)
{
	unsigned round;
	mk_u32 sense;
	mk_u8 sector[512];

	for (round = 0; round < 2; round++) {
		struct reports r = {0};
		if (!wait_for(&r, round, ATTACH))
			return 1;
		mk_udi_report();
		if (!mk_usb_disk(round, 3 + round))
			return 1;
		mk_printf("USB PRESS %u\n", round);
		if (!wait_for(&r, round, PRESS))
			return 1;
		mk_printf("USB RELEASE %u\n", round);
		if (!wait_for(&r, round, RELEASE))
			return 1;
		mk_printf("PASS: USB input %u key and button down/up, motion %d,%d\n",
			  round, r.x, r.y);
		mk_printf("USB REMOVE %u\n", round);
		if (!wait_for(&r, round, DETACH))
			return 1;
		if (smap_read(round, 0, 0, 1, sector, &sense) >= 0) {
			mk_printf("FAIL: stale USB disk %u accepted a read\n", round);
			return 1;
		}
		mk_printf("PASS: USB removed %u keyboard, mouse and disk gone\n", round);
	}
	if (irq >= 16 || !mk_irq_count(irq)) {
		mk_printf("FAIL: no USB interrupt on line %u\n", irq);
		return 1;
	}
	mk_printf("PASS: USB IRQ %u delivered %lu interrupts\n", irq, mk_irq_count(irq));
	mk_printf("MK USB RESULT: 7 passed, 0 failed\n");
	return 0;
}
