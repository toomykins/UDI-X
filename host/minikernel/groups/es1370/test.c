/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's ES1370 through udi_es1370 and this group's client. The plain boot
 * plays computed patterns into a WAV file. wave_check.py computes them again
 * and compares, so keep the two in step. The capture boot records. The
 * device's registers are read here as well, behind the driver's back. */
#include "group.h"
#include "mk_udi.h"
#include "client.h"

#define PERIOD		1024U		/* frames */
#define PERIODS		8U		/* in the driver's ring */
#define TIMEOUT		5000		/* ms, per request */

enum { DAC1, DAC2, ADC, ENDPOINTS };
enum { MASTER, MASTER_MUTE, DAC1_VOLUME, DAC1_MUTE, DAC2_VOLUME, DAC2_MUTE,
       GAIN, GAIN_MUTE, INPUT, CONTROLS };
#define U8		UDI_X_AUDIO_FMT_U8
#define S16		UDI_X_AUDIO_FMT_S16
#define PLAYBACK	UDI_X_AUDIO_DIR_PLAYBACK
#define CAPTURE		UDI_X_AUDIO_DIR_CAPTURE
#define LAST		UDI_X_AUDIO_DF_LAST
#define DISCONT		UDI_X_AUDIO_DF_DISCONT

/* registers */
#define CONTROL		0x00
#define  RUN(ep)	(0x40U >> (ep))
#define MEM_PAGE	0x0C
#define SERIAL		0x20
#define ADC_RING	0x30		/* on page 13 */

typedef udi_x_audio_stream_cb_t stream_t;

static const mk_pci_dev_t *dev;
static mk_u8 pcm[CLIENT_BUFFERS][PERIOD * 4];

/* ---- signals ------------------------------------------------------------ */

static int
noise(unsigned seed, unsigned frame, unsigned channel)
{
	mk_u32 x = (seed << 20 | frame << 1 | channel) * 0x9E3779B1U;

	x ^= x >> 15;
	x *= 0x85EBCA6BU;
	x ^= x >> 13;
	return ((int)(x & 0x3FFF) - 0x2000) | 1;	/* never 0 */
}

static int
triangle(unsigned frame, unsigned length)
{
	int v = (int)(frame % length * 48000 / length);

	return v < 12000 ? v : v < 36000 ? 24000 - v : v - 48000;
}

/* seed 0: triangle waves. Silence from frame `end' on. 8 bits get the upper
 * half of the noise, and are never 0x80, which is silent. */
static void
fill(mk_u8 *p, const stream_t *st, unsigned seed, unsigned first, unsigned count, unsigned end)
{
	unsigned i, c;
	int v;

	for (i = first; i < first + count; i++)
		for (c = 0; c < st->channels; c++) {
			v = i >= end ? 0 : seed ? noise(seed, i, c) :
			    triangle(i, c ? 63 : 100);
			if (st->format == U8) {
				*p++ = (mk_u8)(0x80 + (v ? (v >> 7) | 1 : 0));
				continue;
			}
			*p++ = (mk_u8)v;
			*p++ = (mk_u8)((unsigned)v >> 8);
		}
}

/* ---- requests ----------------------------------------------------------- */

static void
step(void)
{
	if (!mk_udi_poll())
		mk_idle();
}

/* The driver's answer to a request, which has replaced *cb. */
static udi_status_t
ask(enum client_request kind, void *cb)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	udi_status_t status;

	if (client_send(kind, cb) != 0) {
		mk_printf("es1370: request not accepted\n");
		return UDI_STAT_TIMEOUT;
	}
	while (!client_done(&status)) {
		if (mk_ticks >= until) {
			mk_printf("es1370: request timeout\n");
			return UDI_STAT_TIMEOUT;
		}
		step();
	}
	return status;
}

static udi_status_t
stream_ask(unsigned op, stream_t *st)
{
	st->op = (mk_u8)op;
	return ask(CLIENT_STREAM, st);
}

static int
stream_op(unsigned op, stream_t *st)
{
	udi_status_t status = stream_ask(op, st);

	return status == UDI_OK ||
	       mk_fail("es1370: stream request %u: status %x", op, (unsigned)status);
}

#define OPEN(st)	stream_op(UDI_X_AUDIO_ST_OPEN, (st))
#define START(st)	stream_op(UDI_X_AUDIO_ST_START, (st))
#define STOP(st)	stream_op(UDI_X_AUDIO_ST_STOP, (st))
#define POSITION(st)	stream_op(UDI_X_AUDIO_ST_POSITION, (st))
#define CLOSE(st)	stream_op(UDI_X_AUDIO_ST_CLOSE, (st))

static unsigned long
position(const stream_t *st)
{
	return (unsigned long)st->pos_hi << 32 | st->pos_lo;
}

static stream_t
format(unsigned endpoint, unsigned rate, unsigned fmt, unsigned channels)
{
	stream_t st;

	memset(&st, 0, sizeof st);
	st.endpoint = (mk_u16)endpoint;
	st.format = (mk_u8)fmt;
	st.channels = (mk_u8)channels;
	st.rate = rate;
	st.periods = PERIODS;
	st.period_frames = PERIOD;
	return st;
}

static unsigned
frame_size(const stream_t *st)
{
	return st->channels * (st->format == S16 ? 2U : 1U);
}

/* Queue one whole period from or for pcm[]. */
static int
queue(const stream_t *st, unsigned tag, unsigned index, unsigned flags)
{
	return client_data(st->stream, st->endpoint == ADC ? CAPTURE : PLAYBACK, tag,
			   pcm[index], st->period_frames * frame_size(st), flags) == 0 ||
	       mk_fail("es1370: buffer %u not accepted", tag);
}

static int
wait_returned(struct client_ack *a)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (!client_returned(a)) {
		if (mk_ticks >= until)
			return mk_fail("es1370: no buffer returned");
		step();
	}
	return 1;
}

/* A buffer must have come back in order, done in full and at its position. */
static int
good(const struct client_ack *a, unsigned tag, unsigned frames, unsigned long at)
{
	return (a->tag == tag && a->status == UDI_OK && a->frames == frames &&
		a->flags == 0 && a->position == at) ||
	       mk_fail("es1370: buffer %u: tag %u status %x, %u frames, flags %x, position %lu",
		       tag, a->tag, (unsigned)a->status, a->frames, a->flags, a->position);
}

static udi_status_t
control_from(unsigned op, unsigned id, unsigned first_channel, udi_x_audio_control_cb_t *cb)
{
	cb->op = (mk_u8)op;
	cb->id = (mk_u16)id;
	cb->first_channel = (mk_u8)first_channel;
	return ask(CLIENT_CONTROL, cb);
}

static udi_status_t
control(unsigned op, unsigned id, udi_x_audio_control_cb_t *cb)
{
	return control_from(op, id, 0, cb);
}

/* Set a control, and see what it became. */
static int
set(unsigned id, int left, int right, int want_left, int want_right)
{
	udi_x_audio_control_cb_t c;
	int i;

	memset(&c, 0, sizeof c);
	c.value[0] = left;
	c.value[1] = right;
	for (i = 0; i < 2; i++)
		if (control(i ? UDI_X_AUDIO_CTL_GET : UDI_X_AUDIO_CTL_SET, id, &c) != UDI_OK ||
		    c.value[0] != want_left || c.value[1] != want_right)
			return mk_fail("es1370: control %u, set to %d and %d, is %d and %d", id,
				       left, right, c.value[0], c.value[1]);
	return 1;
}

static mk_u32
reg(unsigned offset)
{
	return mk_inl((mk_u16)(dev->bar[0].base + offset));
}

/* ---- the checks of both boots ------------------------------------------- */

static int
function(void)
{
	static const mk_u16 usage[] = { 0x603, 0x201, 0x603, 0x703, 0x604 };
	const udi_x_audio_bind_cb_t *b = client_bound();
	udi_x_audio_endpoint_cb_t e;
	udi_x_audio_terminal_cb_t t;
	udi_x_audio_control_cb_t c;
	unsigned i, volume, top;

	if (!b || b->n_endpoints != ENDPOINTS || b->n_terminals != 5 ||
	    b->n_controls != CONTROLS || b->function_id != 0x12745000)
		return mk_fail("es1370: not the expected function");
	memset(&e, 0, sizeof e);
	for (i = 0; i < ENDPOINTS; i++) {
		e.id = (mk_u16)i;
		if (ask(CLIENT_ENDPOINT, &e) != UDI_OK ||
		    e.direction != (i == ADC ? CAPTURE : PLAYBACK) ||
		    e.formats != (1U << U8 | 1U << S16) || e.channels_min != 1 ||
		    e.channels_max != 2 || e.period_min != 512 || e.period_max != PERIOD ||
		    e.periods_max != 16 || e.terminals != (i == ADC ? 0x1EU : 1U) ||
		    e.rates != (0x2AU | (i == DAC1 ? 0 : UDI_X_AUDIO_RATE_CONT)) ||
		    e.rate_max != (i == DAC1 ? 0 : 48000U))
			return mk_fail("es1370: endpoint %u is not as expected", i);
	}
	e.id = ENDPOINTS;
	if (ask(CLIENT_ENDPOINT, &e) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("es1370: a fourth endpoint");
	memset(&t, 0, sizeof t);
	for (i = 0; i < 5; i++) {
		t.id = (mk_u16)i;
		if (ask(CLIENT_TERMINAL, &t) != UDI_OK || t.usage != usage[i] ||
		    t.direction != (i ? CAPTURE : PLAYBACK) || t.endpoints != (i ? 4U : 3U))
			return mk_fail("es1370: terminal %u is not as expected", i);
	}
	memset(&c, 0, sizeof c);
	for (i = 0; i < CONTROLS; i++) {
		volume = i != INPUT && i % 2 == 0;
		top = i == MASTER ? 0 : 12 * 256;
		if (control(UDI_X_AUDIO_CTL_INFO, i, &c) != UDI_OK ||
		    c.usage != (i == INPUT ? UDI_X_AUDIO_CU_INPUT_SELECT :
				volume ? UDI_X_AUDIO_CU_VOLUME : UDI_X_AUDIO_CU_MUTE) ||
		    c.n_values != 1 + volume || c.value[0] != (volume ? 0 : 1) ||
		    (volume && (c.max != (int)top || c.min != (int)top - 62 * 256 ||
				c.step != 512)))
			return mk_fail("es1370: control %u is not as expected", i);
	}
	return mk_pass("es1370 has 3 endpoints, 5 terminals and 9 controls");
}

/* Unbind with buffers of all streams and a drain outstanding. In the capture
 * boot a second card is left, which has to go as well. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used(), used;
	int cards = mk_bound("udi_es1370"), left = cards - 1;
	unsigned i, k, running, n = 0;
	stream_t st[ENDPOINTS];
	struct client_ack a;
	udi_status_t status;

	memset(pcm, 0, sizeof pcm);
	for (k = 0; k < ENDPOINTS; k++) {
		st[k] = format(k, 44100, S16, 2);
		if (!OPEN(&st[k]))
			return 0;
		for (i = 0; i < 5; i++)
			if (!queue(&st[k], i, 5 * k + i, 0))
				return 0;
		if (!START(&st[k]))
			return 0;
	}
	st[DAC1].op = UDI_X_AUDIO_ST_DRAIN;
	if (client_send(CLIENT_STREAM, &st[DAC1]) != 0)
		return mk_fail("es1370 unbind: drain not accepted");
	(void)mk_udi_poll();
	running = reg(CONTROL) & 0x70;
	if (!mk_unbind("udi_es1370", TIMEOUT))
		return mk_fail("es1370 unbind did not finish");
	if (!client_done(&status) || status != UDI_STAT_TERMINATED)
		return mk_fail("es1370 unbind: the drain did not come back as terminated");
	for (i = 0; client_returned(&a); i++)
		n += a.status == UDI_STAT_TERMINATED;
	if (i != 15 || n < 12 || running != 0x70 || (reg(CONTROL) & 0x7E) || reg(SERIAL) ||
	    mk_bound("udi_es1370") != left || mk_bound("es1370client") != left ||
	    mk_udi_heap_used() + ENDPOINTS * 65536 > heap)
		return mk_fail("es1370 unbind: %u buffers, %u terminated, control %x -> %x, "
			       "heap %lu -> %lu", i, n, running, reg(CONTROL), heap,
			       mk_udi_heap_used());
	/* The idle card frees no more, unless the busy one leaked. */
	used = mk_udi_heap_used();
	if (left && (!mk_unbind("udi_es1370", TIMEOUT) || mk_bound("udi_es1370") ||
		     used - mk_udi_heap_used() > heap - used))
		return mk_fail("es1370: the second card did not unbind, or the first one leaked: "
			       "heap %lu, %lu, %lu", heap, used, mk_udi_heap_used());
	return mk_pass("es1370 unbound with 3 engines running, %u buffers terminated", n);
}

/* ---- playback ----------------------------------------------------------- */

/* drive.py has QEMU record what the driver writes to the codec, from the start
 * to "done", because the emulated device ignores it. */
static int
codec(void)
{
	udi_x_audio_control_cb_t c;
	unsigned i;

	if (!mk_host("codec initialized", 0, 0) ||
	    !set(MASTER, -2 * 256, -62 * 256, -2 * 256, -62 * 256) ||
	    !set(MASTER_MUTE, 0, 0, 0, 0) ||
	    !set(DAC1_VOLUME, 12 * 256, -50 * 256, 12 * 256, -50 * 256) ||
	    !set(DAC2_VOLUME, 1 * 256 - 1, 99999, 0, 12 * 256) ||	/* rounded, limited */
	    !set(DAC2_MUTE, 0, 0, 0, 0) || !set(GAIN, 2 * 256, 4 * 256, 2 * 256, 4 * 256) ||
	    !set(GAIN_MUTE, 0, 0, 0, 0) || !set(INPUT, 2, 0, 2, 0) || !set(INPUT, 3, 0, 3, 0) ||
	    !set(INPUT, 4, 0, 4, 0) || !set(INPUT, 1, 0, 1, 0))
		return 0;
	memset(&c, 0, sizeof c);
	for (i = 0; i < 2; i++) {		/* no input: the output, 5 */
		c.value[0] = i ? 5 : 0;
		if (control(UDI_X_AUDIO_CTL_SET, INPUT, &c) != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("es1370: input %d accepted", i ? 5 : 0);
	}
	/* The right channel alone. There is no third, and a mute has only one. */
	c.value[0] = 12 * 256;
	if (control_from(UDI_X_AUDIO_CTL_SET, DAC1_VOLUME, 1, &c) != UDI_OK ||
	    c.value[0] != 12 * 256 || c.value[1] != 0 ||
	    control(UDI_X_AUDIO_CTL_GET, DAC1_VOLUME, &c) != UDI_OK ||
	    c.value[0] != 12 * 256 || c.value[1] != 12 * 256 ||
	    !set(DAC1_VOLUME, 0, -50 * 256, 0, -50 * 256) ||
	    control_from(UDI_X_AUDIO_CTL_GET, DAC1_VOLUME, 1, &c) != UDI_OK ||
	    c.value[0] != -50 * 256 ||
	    control_from(UDI_X_AUDIO_CTL_SET, DAC1_VOLUME, 2, &c) != UDI_STAT_NOT_UNDERSTOOD ||
	    control_from(UDI_X_AUDIO_CTL_SET, DAC1_MUTE, 1, &c) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("es1370: controls by channel");
	if (control(UDI_X_AUDIO_CTL_GET, CONTROLS, &c) != UDI_STAT_NOT_UNDERSTOOD ||
	    control(3, 0, &c) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("es1370: bad control request accepted");
	return mk_host("codec done", 0, 0) && mk_pass("es1370 volume, mute and input controls");
}

static int
refused(const char *what, stream_t st, udi_status_t want)
{
	udi_status_t status = stream_ask(UDI_X_AUDIO_ST_OPEN, &st);

	return status == want || mk_fail("es1370: open with %s: status %x, not %x", what,
					 (unsigned)status, (unsigned)want);
}

static int
refusals(void)
{
	static const struct {
		const char *what;
		unsigned endpoint, rate, format, channels, period, periods, flags;
		udi_status_t want;
	} bad[] = {
		{ "48000 Hz on DAC1", DAC1, 48000, S16, 2, PERIOD, 8, 0, UDI_STAT_NOT_SUPPORTED },
		{ "3999 Hz", DAC2, 3999, S16, 2, PERIOD, 8, 0, UDI_STAT_NOT_SUPPORTED },
		{ "48001 Hz", ADC, 48001, S16, 2, PERIOD, 8, 0, UDI_STAT_NOT_SUPPORTED },
		{ "S32", DAC1, 44100, UDI_X_AUDIO_FMT_S32, 2, PERIOD, 8, 0,
		  UDI_STAT_NOT_SUPPORTED },
		{ "3 channels", DAC1, 44100, S16, 3, PERIOD, 8, 0, UDI_STAT_NOT_SUPPORTED },
		{ "a stream flag", DAC1, 44100, S16, 2, PERIOD, 8, 1, UDI_STAT_NOT_SUPPORTED },
		{ "a long period", DAC1, 44100, S16, 2, PERIOD + 1, 8, 0,
		  UDI_STAT_NOT_UNDERSTOOD },
		{ "a short period", DAC1, 44100, S16, 2, 511, 8, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ "half a dword", DAC1, 44100, S16, 1, 1001, 8, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ "17 periods", DAC1, 44100, S16, 2, PERIOD, 17, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ "1 period", DAC1, 44100, S16, 2, PERIOD, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ "a missing endpoint", 3, 44100, S16, 2, PERIOD, 8, 0, UDI_STAT_NOT_UNDERSTOOD }
	};
	stream_t st, in;
	struct client_ack a;
	unsigned i;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		st = format(bad[i].endpoint, bad[i].rate, bad[i].format, bad[i].channels);
		st.period_frames = bad[i].period;
		st.periods = (mk_u16)bad[i].periods;
		st.flags = (mk_u16)bad[i].flags;
		if (!refused(bad[i].what, st, bad[i].want))
			return 0;
	}
	st = format(DAC2, 32000, S16, 2);
	if (stream_ask(UDI_X_AUDIO_ST_START, &st) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("es1370: start of a closed stream accepted");
	/* DAC2 and the ADC share a clock */
	if (!OPEN(&st) || !refused("the endpoint in use", format(DAC2, 32000, S16, 2),
				   UDI_STAT_RESOURCE_UNAVAIL) ||
	    !refused("another rate on the shared clock", format(ADC, 44100, S16, 2),
		     UDI_STAT_RESOURCE_UNAVAIL))
		return 0;
	if (st.rate != 1411200 / 44)
		return mk_fail("es1370: 32000 Hz became %u", st.rate);
	in = format(ADC, 32000, S16, 2);
	if (!OPEN(&in) || !CLOSE(&in))
		return 0;
	st.link_mask = 1U << DAC1;
	if (stream_ask(UDI_X_AUDIO_ST_START_LINKED, &st) != UDI_STAT_NOT_UNDERSTOOD ||
	    (reg(CONTROL) & 0x70))
		return mk_fail("es1370: linked start of a closed stream accepted");
	if (client_data(DAC2, PLAYBACK, 98, pcm[0], sizeof pcm[0] / 2, 0) != 0 ||
	    client_data(DAC2, CAPTURE, 99, pcm[0], sizeof pcm[0], 0) != 0)
		return mk_fail("es1370: test buffers not accepted");
	for (i = 98; i < 100; i++)
		if (!wait_returned(&a) || a.tag != i || a.status != UDI_STAT_NOT_UNDERSTOOD ||
		    a.frames != 0)
			return mk_fail("es1370: bad buffer %u: status %x", i, (unsigned)a.status);
	return CLOSE(&st) && mk_pass("es1370 refuses 16 bad stream requests and 2 bad buffers");
}

/* Close a running stream. The host's file gets silence. */
static int
close_check(void)
{
	stream_t st = format(DAC1, 44100, S16, 2);
	unsigned i, done = 1, aborted = 0;
	struct client_ack a;

	memset(pcm, 0, sizeof pcm);
	if (!OPEN(&st))
		return 0;
	for (i = 0; i < PERIODS; i++)
		if (!queue(&st, i, i, 0))
			return 0;
	if (!START(&st) || !wait_returned(&a) || !good(&a, 0, PERIOD, PERIOD) || !CLOSE(&st))
		return 0;
	for (i = 1; client_returned(&a); i++)
		if (a.tag == i && a.status == UDI_STAT_ABORTED && a.frames == 0)
			aborted++;
		else if (a.tag == i && a.status == UDI_OK && !aborted)
			done++;
	if (i != PERIODS || !aborted || done + aborted != PERIODS || (reg(CONTROL) & 0x70))
		return mk_fail("es1370: close returned %u of %u buffers, %u aborted", i, PERIODS,
			       aborted);
	return mk_pass("es1370 close aborts %u queued buffers", aborted);
}

/* QEMU drops what it still buffers when a stream stops. Each segment
 * therefore ends with several periods of silence. */
struct segment {
	const char *name;
	unsigned endpoint, rate, format, channels, seed;
	unsigned frames, count;		/* signal; periods with the silence */
	unsigned period, periods;
};
static const struct segment plain[] = {
	{ "DAC1 S16 stereo", DAC1, 44100, S16, 2, 1, 30001, 36, PERIOD, 8 },
	{ "DAC2 S16 stereo", DAC2, 44100, S16, 2, 2, 30001, 36, PERIOD, 8 },
	{ "DAC1 S16 mono", DAC1, 44100, S16, 1, 3, 15001, 38, 512, 16 },
	{ "DAC2 S16 mono", DAC2, 44100, S16, 1, 4, 15001, 38, 512, 16 },
	{ "DAC1 U8 stereo", DAC1, 44100, U8, 2, 5, 15001, 21, PERIOD, 8 },
	{ "DAC2 U8 stereo", DAC2, 44100, U8, 2, 6, 15001, 21, PERIOD, 8 },
	{ "DAC1 U8 mono", DAC1, 44100, U8, 1, 7, 15001, 21, PERIOD, 8 },
	{ "DAC2 U8 mono", DAC2, 44100, U8, 1, 8, 15001, 21, PERIOD, 8 },
	{ "DAC1 22050 Hz", DAC1, 22050, S16, 2, 0, 12000, 18, PERIOD, 4 },
	{ "DAC1 11025 Hz", DAC1, 11025, S16, 2, 0, 6000, 18, 512, 4 },
	{ "DAC2 48662 Hz", DAC2, 48000, S16, 2, 0, 30000, 36, PERIOD, 8 },
	{ "DAC2 8018 Hz", DAC2, 8000, S16, 2, 0, 5000, 14, 512, 16 },
};
static const struct segment odd =
	{ "7 periods of 999 frames", DAC1, 44100, S16, 2, 9, 35001, 42, 999, 7 };
static const struct segment polled =
	{ "without interrupts", DAC2, 44100, S16, 2, 10, 20001, 26, PERIOD, 8 };
static const struct segment again =
	{ "with interrupts again", DAC2, 44100, S16, 2, 11, 20001, 26, PERIOD, 8 };

/* Keep two buffers more than the ring holds, or all, then drain. */
static int
stream_segment(const struct segment *s, stream_t *st)
{
	unsigned depth = s->periods + 2 < CLIENT_BUFFERS ? s->periods + 2 : CLIENT_BUFFERS;
	unsigned sent = 0, done = 0, frames;
	int started = 0, draining = 0, last;
	struct client_ack a;
	udi_status_t status;
	mk_u64 until = 0;

	for (;;) {
		while (sent < s->count && sent - done < depth) {
			last = sent == s->count - 1;
			frames = last ? s->period / 2 : s->period;	/* it pads this */
			fill(pcm[sent % depth], st, s->seed, sent * s->period, s->period,
			     s->frames);
			if (client_data(st->stream, PLAYBACK, sent, pcm[sent % depth],
					frames * frame_size(st), last ? LAST : 0) != 0)
				return mk_fail("es1370 %s: buffer %u not accepted", s->name, sent);
			sent++;
		}
		if (!started) {
			if (!START(st))
				return 0;
			started = 1;
			until = mk_ticks + s->count * s->period * 1000UL / s->rate + TIMEOUT;
		}
		if (sent == s->count && !draining) {
			st->op = UDI_X_AUDIO_ST_DRAIN;
			if (client_send(CLIENT_STREAM, st) != 0)
				return mk_fail("es1370 %s: drain not accepted", s->name);
			draining = 1;
		}
		while (client_returned(&a)) {
			frames = done == s->count - 1 ? s->period / 2 : s->period;
			if (!good(&a, done, frames, (done + 1UL) * s->period))
				return 0;
			done++;
		}
		if (draining && client_done(&status))
			break;
		if (mk_ticks >= until)
			return mk_fail("es1370 %s: timeout after %u of %u buffers", s->name, done,
				       s->count);
		step();
	}
	/* The ring runs on, silent, until the driver has stopped it. */
	if (status != UDI_OK || done != s->count || st->xruns ||
	    position(st) < (mk_u64)s->count * s->period ||
	    position(st) > (mk_u64)(s->count + s->periods) * s->period)
		return mk_fail("es1370 %s: drain status %x, %u of %u buffers, %u xruns, "
			       "position %lu", s->name, (unsigned)status, done, s->count,
			       st->xruns, position(st));
	return 1;
}

static int
play(const struct segment *s, int interrupts)
{
	mk_u64 irqs, start, ms, want = s->count * s->period * 1000UL / s->rate;
	stream_t st = format(s->endpoint, s->rate, s->format, s->channels);
	struct client_events before = client_events;

	st.period_frames = s->period;
	st.periods = (mk_u16)s->periods;
	if (!OPEN(&st))
		return 0;
	irqs = mk_irq_count(dev->irq);
	start = mk_ticks;
	if (!stream_segment(s, &st))
		return 0;
	ms = mk_ticks - start;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (!CLOSE(&st))
		return 0;
	/* QEMU takes 10 ms of sound at a time, which may end two periods. */
	if (interrupts ? irqs < s->count / 2 : irqs != 0)
		return mk_fail("es1370 %s: %lu interrupts for %u periods", s->name, irqs, s->count);
	if (ms < want * 8 / 10 || ms > want * 13 / 10)
		return mk_fail("es1370 %s: played in %lu ms, expected %lu", s->name, ms, want);
	if (memcmp(&before, &client_events, sizeof before) != 0)
		return mk_fail("es1370 %s: error events", s->name);
	return mk_pass("es1370 play %s: %u frames in %u periods, %lu interrupts, %lu ms", s->name,
		       s->frames, s->count, irqs, ms);
}

/* Both DACs in different formats, started by one register write. QEMU adds
 * them up, so the file shows whether they began with the same frame. */
static int
linked(void)
{
	stream_t st[2] = { format(DAC1, 44100, U8, 2), format(DAC2, 44100, S16, 2) };
	unsigned sent[2] = { 0, 0 }, done[2] = { 0, 0 }, k;
	struct client_ack a;

	for (k = 0; k < 2; k++) {
		if (!OPEN(&st[k]))
			return 0;
		for (; sent[k] < PERIODS; sent[k]++) {
			fill(pcm[8 * k + sent[k]], &st[k], 12 + k, sent[k] * PERIOD, PERIOD, 20001);
			if (!queue(&st[k], sent[k], 8 * k + sent[k], 0))
				return 0;
		}
	}
	st[DAC2].link_mask = 1U << DAC1;
	if (!stream_op(UDI_X_AUDIO_ST_START_LINKED, &st[DAC2]))
		return 0;
	while (done[0] < 26 || done[1] < 26) {
		if (!wait_returned(&a))
			return 0;
		k = a.stream;
		if (k > 1 || !good(&a, done[k], PERIOD, (done[k] + 1UL) * PERIOD))
			return 0;
		done[k]++;
		fill(pcm[8 * k + sent[k] % 8], &st[k], 12 + k, sent[k] * PERIOD, PERIOD, 20001);
		if (!queue(&st[k], sent[k], 8 * k + sent[k] % 8, 0))
			return 0;
		sent[k]++;
	}
	if (!CLOSE(&st[0]) || !CLOSE(&st[1]))
		return 0;
	while (client_returned(&a))
		;
	if (st[0].xruns || st[1].xruns)
		return mk_fail("es1370 linked: %u and %u xruns", st[0].xruns, st[1].xruns);
	return mk_pass("es1370 plays DAC1 and DAC2 at once, after a linked start");
}

/* Three periods, nothing for a while, then five more and silence. */
static int
underrun(void)
{
	stream_t st = format(DAC2, 44100, S16, 2);
	struct client_events before = client_events;
	unsigned i, xruns = 0;
	unsigned long at = 0;
	struct client_ack a;

	if (!OPEN(&st))
		return 0;
	for (i = 0; i < 14; i++) {
		if (i == 3) {
			if (!START(&st))
				return 0;
			mk_udi_run(150);
			if (!POSITION(&st))
				return 0;
			xruns = st.xruns;
			at = position(&st) / PERIOD;
		}
		fill(pcm[i], &st, 14, i * PERIOD, PERIOD, 8 * PERIOD);
		if (!queue(&st, i, i, i == 13 ? LAST : 0))
			return 0;
	}
	/* 150 ms are 6.5 periods. Those after the third were silent. */
	if (xruns < 3 || xruns > 5 || position(&st) < 6 * PERIOD || position(&st) > 9 * PERIOD ||
	    client_events.xruns == before.xruns)
		return mk_fail("es1370 underrun: %u reported at %lu, %u events", xruns,
			       position(&st), client_events.xruns - before.xruns);
	if (!stream_op(UDI_X_AUDIO_ST_DRAIN, &st))
		return 0;
	/* The card may have been about to begin its next period, so the first late
	 * buffer has to leave that one out. */
	for (i = 0; client_returned(&a); i++)
		if (a.tag != i || a.status != UDI_OK || a.flags != (i == 3 ? DISCONT : 0) ||
		    a.position % PERIOD || (a.position == (i + 1UL) * PERIOD) != (i < 3) ||
		    (i == 3 && a.position < (at + 3) * PERIOD))
			return mk_fail("es1370 underrun: buffer %u: status %x, flags %x, "
				       "position %lu, queued in period %lu", a.tag,
				       (unsigned)a.status, a.flags, a.position, at);
	if (i != 14 || client_events.lost - before.lost != st.xruns * (unsigned long)PERIOD)
		return mk_fail("es1370 underrun: %u buffers returned, %u xruns, %lu frames lost", i,
			       st.xruns, client_events.lost - before.lost);
	return CLOSE(&st) && mk_pass("es1370 underrun: silence, then the late buffers");
}

/* The WAV backend has no input, so the ADC starts and never moves. */
static int
stuck_engine(void)
{
	stream_t st = format(ADC, 44100, S16, 2);
	unsigned i, errors = client_events.errors;
	struct client_ack a;

	if (!OPEN(&st))
		return 0;
	for (i = 0; i < 3; i++)
		if (!queue(&st, i, i, 0))
			return 0;
	if (!START(&st))
		return 0;
	for (i = 0; i < 3; i++)
		if (!wait_returned(&a) || a.tag != i || a.status != UDI_STAT_HW_PROBLEM)
			return mk_fail("es1370 stuck engine: buffer %u: status %x", i,
				       (unsigned)a.status);
	mk_udi_run(10);
	if (client_events.errors != errors + 1 || (reg(CONTROL) & RUN(ADC)))
		return mk_fail("es1370 stuck engine: %u events", client_events.errors - errors);
	return CLOSE(&st) && mk_pass("es1370 engine without progress is stopped and reported");
}

/* With INTx off in the PCI command register, only the timer can tell. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	int ok;

	mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	ok = play(&polled, 0);
	mk_pci_write(dev->bdf, 4, 2, cmd);
	return ok && play(&again, 1);
}

static int
playback(void)
{
	unsigned i;

	if (!codec() || !refusals() || !close_check())
		return 0;
	for (i = 0; i < sizeof plain / sizeof plain[0]; i++)
		if (!play(&plain[i], 1))
			return 0;
	return linked() && underrun() && play(&odd, 1) && no_interrupt() && stuck_engine();
}

/* ---- capture ------------------------------------------------------------ */

static int
record(const stream_t *st, unsigned tag)
{
	memset(pcm[tag % CLIENT_BUFFERS], 0x5A, sizeof pcm[0]);
	return queue(st, tag, tag % CLIENT_BUFFERS, 0);
}

/* QEMU's null backend delivers silence at the right pace: 0, or 0x7F for 8
 * bits, which is what QEMU takes for the middle. That proves nothing in memory
 * that was silent before, so the test fills the driver's ring with something
 * else before the ADC gets there. */
static int
capture(const char *name, unsigned rate, unsigned fmt, unsigned channels, unsigned count,
	unsigned frames, unsigned periods)
{
	stream_t st = format(ADC, rate, fmt, channels);
	mk_u64 irqs = mk_irq_count(dev->irq), start, ms, want = count * frames * 1000UL / rate;
	unsigned i, k, sent = 0, n, past = 0, bytes = frames * frame_size(&st);
	mk_u8 silent = fmt == S16 ? 0 : 0x7F, *ring;
	struct client_ack a;

	st.period_frames = frames;
	st.periods = (mk_u16)periods;
	if (!OPEN(&st))
		return 0;
	while (sent < 10)
		if (!record(&st, sent++))
			return 0;
	start = mk_ticks;
	if (!START(&st))
		return 0;
	mk_outl((mk_u16)(dev->bar[0].base + MEM_PAGE), 13);
	ring = (mk_u8 *)(unsigned long)reg(ADC_RING);
	if (reg(ADC_RING + 4) != periods * bytes / 4 - 1)
		return mk_fail("es1370 capture %s: size and position %x", name, reg(ADC_RING + 4));
	memset(ring, 0xA5, 65536);
	for (i = 0; i < count; i++) {
		if (!wait_returned(&a) || !good(&a, i, frames, (i + 1UL) * frames))
			return 0;
		if (a.bytes != bytes)
			return mk_fail("es1370 capture %s: %lu bytes in buffer %u", name, a.bytes, i);
		for (k = n = 0; k < bytes; k++)
			n += pcm[i % CLIENT_BUFFERS][k] != silent;
		if (n != 0)
			return mk_fail("es1370 capture %s: %u wrong bytes in buffer %u, first %02x",
				       name, n, i, pcm[i % CLIENT_BUFFERS][0]);
		memset(ring + i % periods * bytes, 0xA5, bytes);
		if (sent < count && !record(&st, sent++))
			return 0;
	}
	ms = mk_ticks - start;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (!CLOSE(&st))
		return 0;
	for (k = periods * bytes; k < 65536; k++)
		past += ring[k] != 0xA5;
	if (past != 0)
		return mk_fail("es1370 capture %s: %u bytes written past the ring", name, past);
	if (ms < want * 8 / 10 || ms > want * 13 / 10 || irqs < count / 2 || st.xruns)
		return mk_fail("es1370 capture %s: %lu ms, expected %lu, %lu interrupts, %u xruns",
			       name, ms, want, irqs, st.xruns);
	return mk_pass("es1370 capture %s: %u periods of %u frames, %lu interrupts, %lu ms", name,
		       count, frames, irqs, ms);
}

/* Nobody takes the frames for a while. */
static int
overrun(void)
{
	stream_t st = format(ADC, 44100, S16, 2);
	struct client_events before = client_events;
	unsigned long first = 0;
	struct client_ack a;
	unsigned i, dropped;

	if (!OPEN(&st) || !START(&st))
		return 0;
	mk_udi_run(400);		/* 17.2 periods */
	if (!POSITION(&st))
		return 0;
	dropped = st.xruns;
	if (dropped < 8 || dropped > 12 || position(&st) < 16 * PERIOD ||
	    position(&st) > 20 * PERIOD ||
	    client_events.lost - before.lost != dropped * (unsigned long)PERIOD)
		return mk_fail("es1370 overrun: %u reported at %lu, %lu frames lost", dropped,
			       position(&st), client_events.lost - before.lost);
	for (i = 0; i < 10; i++)
		if (!record(&st, i))
			return 0;
	for (i = 0; i < 10; i++) {
		if (!wait_returned(&a))
			return 0;
		if (i == 0)
			first = a.position;
		if (a.tag != i || a.status != UDI_OK || a.flags != (i == 0 ? DISCONT : 0) ||
		    a.position != first + i * PERIOD)
			return mk_fail("es1370 overrun: buffer %u: status %x, flags %x, "
				       "position %lu", a.tag, (unsigned)a.status, a.flags,
				       a.position);
	}
	/* One more may have gone while the buffers were being queued. */
	i = dropped;
	if (!POSITION(&st))
		return 0;
	dropped = st.xruns;
	if (first != (dropped + 1UL) * PERIOD || dropped > i + 1 ||
	    client_events.lost - before.lost != dropped * (unsigned long)PERIOD)
		return mk_fail("es1370 overrun: %u, then %u periods dropped, then position %lu",
			       i, dropped, first);
	return CLOSE(&st) &&
	       mk_pass("es1370 overrun: %u, then %u periods dropped, then the oldest full ones",
		       i, dropped);
}

/* UDI does not run while the engine goes round its ring twice. The position
 * register looks as if little had happened. The driver has to notice. */
static int
late_driver(unsigned endpoint)
{
	stream_t st = format(endpoint, 44100, S16, 2);
	unsigned i, before = endpoint == ADC ? 0 : PERIODS, start, now;
	unsigned long at, first = 0;
	struct client_ack a;
	mk_u64 until;

	memset(pcm, 0, sizeof pcm);
	if (!OPEN(&st))
		return 0;
	for (i = 0; i < 12; i++)
		if (!queue(&st, i, i, 0))
			return 0;
	if (!START(&st))
		return 0;
	start = (unsigned)mk_ticks;
	for (until = mk_ticks + 420; mk_ticks < until; )	/* 18.1 periods */
		mk_idle();
	if (!POSITION(&st))
		return 0;
	now = (unsigned)mk_ticks;
	at = (now - start) * 44100UL / 1000;
	if (position(&st) + 2 * PERIOD < at || position(&st) > at + 2 * PERIOD || st.xruns == 0)
		return mk_fail("es1370 late driver: position %lu instead of %lu, %u xruns",
			       position(&st), at, st.xruns);
	for (i = 0; i < 12; i++) {
		if (!wait_returned(&a))
			return 0;
		if (i == before)
			first = a.position;
		if (a.tag != i || a.status != UDI_OK || a.flags != (i == before ? DISCONT : 0) ||
		    a.position != (i < before ? (i + 1UL) * PERIOD :
				   first + (i - before) * PERIOD))
			return mk_fail("es1370 late driver: buffer %u: status %x, flags %x, "
				       "position %lu", i, (unsigned)a.status, a.flags, a.position);
	}
	if (first < 11 * PERIOD)
		return mk_fail("es1370 late driver: goes on at %lu", first);
	if (!CLOSE(&st))
		return 0;
	return mk_pass("es1370 %s goes on at %lu after the driver was late",
		       endpoint == ADC ? "capture" : "playback", first);
}

/* Again and again the driver is late by about one ring, less or more. The engine
 * is then found in the period it was in before, often at an earlier place. Nothing
 * is queued, so each period counts as lost. */
static int
laps(unsigned periods)
{
	stream_t st = format(DAC1, 44100, S16, 2);
	unsigned ring = PERIOD * periods * 1000 / 44100, i, rounds = 24;
	unsigned long at, lost = client_events.lost;
	mk_u64 start, until;

	st.periods = (mk_u16)periods;
	if (!OPEN(&st) || !START(&st))
		return 0;
	start = mk_ticks;
	for (i = 0; i < rounds; i++) {
		for (until = mk_ticks + ring * (70 + 3 * i) / 100; mk_ticks < until; )
			mk_idle();
		if (!POSITION(&st))
			return 0;
		at = (unsigned long)(mk_ticks - start) * 44100 / 1000;
		if (position(&st) + PERIOD < at || position(&st) > at + PERIOD)
			return mk_fail("es1370 laps: position %lu instead of %lu in round %u",
				       position(&st), at, i);
	}
	if (!CLOSE(&st))
		return 0;
	mk_udi_run(10);
	lost = client_events.lost - lost;
	if (lost != position(&st) / PERIOD * PERIOD)
		return mk_fail("es1370 laps: %lu frames lost at %lu", lost, position(&st));
	return mk_pass("es1370 counts laps of %u ms while the driver is late %u times", ring,
		       rounds);
}

/* A ring size that the driver has not set, as a broken or foreign position
 * would look. The driver has to stop the engine and report it, and the stream
 * can start again. */
static int
bad_position(unsigned endpoint)
{
	stream_t st = format(endpoint, 44100, S16, 2);
	unsigned i, k, errors = client_events.errors;
	struct client_ack a;

	memset(pcm, 0, sizeof pcm);
	if (!OPEN(&st))
		return 0;
	for (k = 0; k < 2; k++) {
		for (i = 0; i < 6; i++)
			if (!queue(&st, i, i, 0))
				return 0;
		if (!START(&st) || !wait_returned(&a) || !good(&a, 0, PERIOD, PERIOD))
			return 0;
		if (k == 1)
			break;
		mk_outl((mk_u16)(dev->bar[0].base + MEM_PAGE), endpoint == ADC ? 13 : 12);
		mk_outl((mk_u16)(dev->bar[0].base + (endpoint == DAC2 ? 0x3C : 0x34)), 0x00200010);
		for (i = 1; i < 6; i++)
			if (!wait_returned(&a) || a.tag != i || a.status != UDI_STAT_HW_PROBLEM ||
			    a.frames != 0)
				return mk_fail("es1370 bad position: buffer %u: tag %u status %x",
					       i, a.tag, (unsigned)a.status);
		mk_udi_run(10);
		if (client_events.errors != errors + 1 || (reg(CONTROL) & RUN(endpoint)))
			return mk_fail("es1370 bad position: %u events, control %x",
				       client_events.errors - errors, reg(CONTROL));
	}
	if (!CLOSE(&st))
		return 0;
	while (client_returned(&a))
		;
	return mk_pass("es1370 stream %u stops at a bad position and starts again", endpoint);
}

/* STOP keeps what was not played, START goes on with it from position 0. */
static int
stop_start(void)
{
	stream_t st = format(DAC1, 44100, S16, 2);
	unsigned i, before;
	struct client_ack a;
	unsigned long at;

	if (!OPEN(&st))
		return 0;
	for (i = 0; i < 10; i++)
		if (!queue(&st, i, i, i == 9 ? LAST : 0))
			return 0;
	if (!START(&st))
		return 0;
	mk_udi_run(80);			/* 3.4 periods */
	if (!POSITION(&st))
		return 0;
	at = position(&st);
	if (!STOP(&st))
		return 0;
	if (at < 2 * PERIOD || position(&st) < at || position(&st) > 6 * PERIOD ||
	    (reg(CONTROL) & 0x70))
		return mk_fail("es1370 stop: position %lu, then %lu", at, position(&st));
	at = position(&st);
	mk_udi_run(50);
	for (before = 0; client_returned(&a); before++)
		if (!good(&a, before, PERIOD, (before + 1UL) * PERIOD))
			return 0;
	if (before != at / PERIOD)
		return mk_fail("es1370 stop: %u buffers returned at %lu", before, at);
	if (stream_ask(UDI_X_AUDIO_ST_STOP, &st) != UDI_STAT_INVALID_STATE)
		return mk_fail("es1370 stop: accepted twice");
	if (!START(&st) || !stream_op(UDI_X_AUDIO_ST_DRAIN, &st))
		return 0;
	for (i = before; client_returned(&a); i++)
		if (!good(&a, i, PERIOD, (i - before + 1UL) * PERIOD))
			return 0;
	if (i != 10 || st.xruns)
		return mk_fail("es1370 stop: %u of 10 buffers, %u xruns", i, st.xruns);
	return CLOSE(&st) && mk_pass("es1370 stopped after %u buffers, then played the other %u",
				     before, 10 - before);
}

/* All engines at once, each with its own rate or format and periods. */
static int
all_engines(void)
{
	stream_t st[ENDPOINTS] = { format(DAC1, 22050, U8, 1), format(DAC2, 32000, S16, 1),
				   format(ADC, 32000, S16, 2) };
	unsigned sent[ENDPOINTS], done[ENDPOINTS] = { 0, 0, 0 }, k, i;
	struct client_ack a;
	mk_u64 until;

	memset(pcm, 0, sizeof pcm);
	st[DAC2].period_frames = 640;
	st[ADC].period_frames = 1000;
	for (k = 0; k < ENDPOINTS; k++) {
		if (!OPEN(&st[k]))
			return 0;
		for (sent[k] = 0; sent[k] < 5; sent[k]++)
			if (!queue(&st[k], sent[k], 5 * k + sent[k], 0))
				return 0;
		if (!START(&st[k]))
			return 0;
	}
	until = mk_ticks + TIMEOUT;
	while (done[0] < 20 || done[1] < 40 || done[2] < 20) {
		if (mk_ticks >= until)
			return mk_fail("es1370 all engines: %u, %u and %u buffers in time", done[0],
				       done[1], done[2]);
		if (!wait_returned(&a))
			return 0;
		k = a.stream;
		if (!good(&a, done[k], st[k].period_frames,
			  (done[k] + 1UL) * st[k].period_frames))
			return 0;
		done[k]++;
		if (!queue(&st[k], sent[k], 5 * k + sent[k] % 5, 0))
			return 0;
		sent[k]++;
	}
	for (k = 0; k < ENDPOINTS; k++) {
		if (!CLOSE(&st[k]))
			return 0;
		if (st[k].xruns || position(&st[k]) < done[k] * st[k].period_frames)
			return mk_fail("es1370 all engines: stream %u: %u xruns, position %lu", k,
				       st[k].xruns, position(&st[k]));
	}
	for (i = 0; client_returned(&a); i++)
		;
	return mk_pass("es1370 runs 3 engines at once: %u, %u and %u buffers", done[0], done[1],
		       done[2]);
}

/* The second card must share the first one's interrupt line and leave its
 * interrupts alone, which run.sh sees in the count it reports in the end. */
static int
neighbour(void)
{
	const mk_pci_dev_t *other = mk_pci_by_id(0x1274, 0x5000, 1);

	return (other && other->irq == dev->irq && mk_bound("udi_es1370") == 2) ||
	       mk_fail("es1370: no second card on the same interrupt line");
}

static int
recording(void)
{
	return capture("S16 stereo", 44100, S16, 2, 40, PERIOD, PERIODS) &&
	       capture("U8 mono", 8000, U8, 1, 24, 512, 7) &&
	       capture("S16 mono", 48000, S16, 1, 40, 998, 16) &&
	       capture("U8 stereo", 16000, U8, 2, 24, 514, 2) && overrun() &&
	       late_driver(DAC2) && late_driver(ADC) && laps(4) &&
	       laps(2) && bad_position(DAC2) && bad_position(ADC) && stop_start() && all_engines() &&
	       capture("again", 44100, S16, 2, 40, PERIOD, PERIODS);
}

static void
test(void)
{
	mk_udi_report();
	dev = mk_pci_by_id(0x1274, 0x5000, 0);
	if (!dev || !mk_bound("udi_es1370") || !function())
		mk_fail("es1370: no device, driver or function");
	else
		(void)((mk_variant()[0] ? neighbour() && recording() : playback()) && unbind());
}

/* On AArch64 only a poll makes time pass with -icount and sleep=off. */
static void
setup(void)
{
	mk_idle_poll();
}

/* The shared audio client may take functions of any kind. This is ours. */
MK_GROUP = { .name = "es1370", .test = test, .setup = setup, .skip = "audiomap" };
