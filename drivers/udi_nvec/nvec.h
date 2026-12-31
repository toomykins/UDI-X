/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef UDI_NVEC_CORE_H
#define UDI_NVEC_CORE_H

/* Private, serialized controller interface. Time is microseconds modulo
 * 2^32, including on hosts with a wider unsigned long. The owner supplies clock/reset and an idle-high PV2. */
struct nvec_io {
	unsigned long (*read)(void *, unsigned offset);
	void (*write)(void *, unsigned offset, unsigned value);
	void (*request)(void *, int asserted);
	void (*key)(void *, unsigned hid_usage, int down);
	void (*lid)(void *, int closed);
	void (*pointer)(void *, unsigned buttons, int dx, int dy);
};
#define NVEC_POWER_BYTES 16
struct nvec_power {
	unsigned char query[3], data[NVEC_POWER_BYTES];
	unsigned next, outstanding, first; /* readings left in the first round */
	unsigned long last, sampled[7];
};
enum nvec_led { LED_IDLE, LED_QUEUED, LED_ACTIVE, LED_OK, LED_ERROR, LED_TIMEOUT };
struct nvec {
	enum nvec_led led;
	unsigned char led_cmd[6];
	unsigned long led_start;
	struct nvec_power power;
	const struct nvec_io *io;
	void *arg;
	unsigned char rx[34], held[32];
	unsigned lid_enabled, lid_known, closed, pointer_enabled, reset_ok;
	unsigned buttons, used;
	unsigned char packet[6];
#ifdef NVEC_ELAN
	unsigned fingers, head;
#ifdef NVEC_TOUCH
	unsigned xmax, ymax, first_x, point_x[2], point_y[2];
#endif
	int x, y, first_y, scroll, wheel;
#endif
	unsigned count, step, pos, phase, pending;
	unsigned stalls, tries; /* broken transfers in a row, in this step */
	unsigned unproven; /* set up again, no complete message since */
	unsigned ready, revival; /* started once; full restarts in a row */
	unsigned long pause, input; /* rest before a restart; last input */
	unsigned long started, turnaround, activity;
};
enum nvec_result {
	NVEC_IDLE, NVEC_PROGRESS, NVEC_DELAY, NVEC_READY, NVEC_RESET
};
/* A broken or stalled transfer is dropped, the port set up again and a
 * lost request repeated. The owner resets I2C3 at each write to CONFIG,
 * always with TARGET 0 and the request line released. RESET means that this failed too often
 * during the first start. Once READY the driver never gives up: an EC that stays
 * silent is started from the beginning again, with growing pauses.
 * After RESET call stop, then start again.
 * DELAY needs another service call after the 33 us turnaround. */
void nvec_start(struct nvec *, const struct nvec_io *, void *, unsigned long);
void nvec_stop(struct nvec *);
void nvec_power_snapshot(struct nvec *, unsigned long, unsigned char *);
enum nvec_result nvec_service(struct nvec *, unsigned long);
#endif
