/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "device.h"

uint64_t pc_clock;
static FILE *script, *out;
static unsigned long n_events;

void pc_fatal(const char *format, ...)
{
	va_list ap;

	va_start(ap, format);
	fprintf(stderr, "portcmp: ");
	vfprintf(stderr, format, ap);
	fprintf(stderr, "\n");
	va_end(ap);
	if (out)
		fflush(out);
	exit(4);
}

/* ---- the log --------------------------------------------------------------- */

const struct pc_trace *pc_trace;
extern const char __executable_start[], etext[];

/* The frames of the callers. Everything is compiled with frame pointers. */
void pc_trace_take(struct pc_trace *t)
{
	uintptr_t *frame = __builtin_frame_address(0), *next;

	for (t->n = 0; t->n < PC_FRAMES; frame = next) {
		next = (uintptr_t *)frame[0];
		if (frame[1] < (uintptr_t)__executable_start || frame[1] >= (uintptr_t)etext)
			break;
		t->pc[t->n++] = frame[1] - 1 - (uintptr_t)__executable_start;
		if (next <= frame || next > frame + 0x20000)
			break;
	}
}

static void finish_line(void)
{
	struct pc_trace own;
	const struct pc_trace *t = pc_trace;
	unsigned i;

	if (!t) {
		pc_trace_take(&own);
		own.data = NULL;
		t = &own;
	}
	fprintf(out, "\t%zx", t->data ? (size_t)((uintptr_t)t->data - (uintptr_t)__executable_start) : 0);
	for (i = 0; i < t->n; i++)
		fprintf(out, " %zx", (size_t)t->pc[i]);
	fputc('\n', out);
	n_events++;
}

void pc_log(const char *format, ...)
{
	va_list ap;

	fprintf(out, "%llu\t", (unsigned long long)pc_clock / 1000);
	va_start(ap, format);
	vfprintf(out, format, ap);
	va_end(ap);
	finish_line();
}

void pc_log_bytes(const char *what, const uint8_t *bytes, size_t n, const char *end)
{
	fprintf(out, "%llu\t%s ", (unsigned long long)pc_clock / 1000, what);
	while (n--)
		fprintf(out, "%02x", *bytes++);
	fprintf(out, "%s", end);
	finish_line();
}

void pc_delay(uint64_t ns)
{
	pc_log("D %llu", (unsigned long long)ns / 1000);
	pc_clock += ns;
}

/* ---- registers --------------------------------------------------------------- */

#define SPACES 8
#define RULES 64
#define CHANGES 256
struct field { int space; uint32_t address; unsigned width; uint32_t mask, value; };
struct space { char name[8]; uint8_t byte[PC_SPACE_SIZE], fixed[PC_SPACE_SIZE], used[PC_SPACE_SIZE]; };
static struct space spaces[SPACES], first[SPACES];
static struct rule { struct field when, then; uint64_t after; } rules[RULES];
static struct change { uint64_t due; struct field f; } changes[CHANGES];
static unsigned n_spaces, n_rules, n_changes;
static uint32_t seed;

/* Contents that depend on the seed and the address: a driver that drops the
 * other bits of a register writes something else than one that keeps them. */
static uint8_t unknown(int space, uint32_t address)
{
	uint32_t x = seed * 2654435761u ^ (uint32_t)space << 24 ^ address * 0x9e3779b1u;

	x ^= x >> 15;
	x *= 0x85ebca77u;
	x ^= x >> 13;
	x *= 0xc2b2ae3du;
	return seed ? (uint8_t)(x >> 16) : 0;
}

int pc_space(const char *name)
{
	unsigned i;
	uint32_t a;

	for (i = 0; i < n_spaces; i++)
		if (!strcmp(spaces[i].name, name))
			return (int)i;
	if (n_spaces == SPACES || strlen(name) >= sizeof spaces[0].name)
		pc_fatal("space %s: one too many, or its name is too long", name);
	strcpy(spaces[n_spaces].name, name);
	for (a = 0; a < PC_SPACE_SIZE; a++)
		spaces[n_spaces].byte[a] = unknown((int)n_spaces, a);
	return (int)n_spaces++;
}

const char *pc_space_name(int space) { return spaces[space].name; }
uint8_t *pc_bytes(int space) { return spaces[space].byte; }

static void check(int space, uint32_t address, unsigned n)
{
	if (space < 0 || space >= (int)n_spaces || address > PC_SPACE_SIZE || n > PC_SPACE_SIZE - address)
		pc_fatal("an access of %u bytes at %x in space %d", n, address, space);
}

static void set_field(const struct field *f, int fix)
{
	unsigned i;

	for (i = 0; i < f->width; i++) {
		uint8_t mask = (uint8_t)(f->mask >> 8 * i), value = (uint8_t)(f->value >> 8 * i);
		uint8_t *b = &spaces[f->space].byte[f->address + i];

		*b = (uint8_t)((*b & ~mask) | (value & mask));
		if (fix)
			spaces[f->space].fixed[f->address + i] |= mask;
	}
}

static void change_later(const struct field *f, uint64_t after)
{
	if (!after) {
		set_field(f, 0);
		return;
	}
	if (n_changes == CHANGES)
		pc_fatal("too many changes are due");
	changes[n_changes].due = pc_clock + after;
	changes[n_changes++].f = *f;
}

/* Apply what is due by now, the earliest first. */
static void settle(void)
{
	unsigned i, k;

	for (;;) {
		for (i = 0, k = n_changes; i < n_changes; i++)
			if (changes[i].due <= pc_clock && (k == n_changes || changes[i].due < changes[k].due))
				k = i;
		if (k == n_changes)
			return;
		set_field(&changes[k].f, 0);
		n_changes--;
		memmove(&changes[k], &changes[k + 1], (n_changes - k) * sizeof changes[0]);
	}
}

static const char *hex(const uint8_t *bytes, unsigned n)
{
	static char text[2 * 64 + 1];
	unsigned i;

	if (n > 64)
		pc_fatal("a register access of %u bytes", n);
	/* Up to four bytes as a little-endian number, more in their order. */
	for (i = 0; i < n; i++)
		sprintf(text + 2 * i, "%02x", bytes[n <= 4 ? n - 1 - i : i]);
	return text;
}

void pc_read(int space, uint32_t address, uint8_t *bytes, unsigned n, int quiet)
{
	check(space, address, n);
	settle();
	if (pc_device_access)
		pc_device_access(space, address, n, PC_BEFORE_READ);
	memcpy(bytes, spaces[space].byte + address, n);
	pc_log("%s %s %04x.%u = %s", quiet ? "r" : "R", spaces[space].name, address, n, hex(bytes, n));
	if (pc_device_access)
		pc_device_access(space, address, n, PC_AFTER_READ);
}

void pc_write(int space, uint32_t address, const uint8_t *bytes, unsigned n, uint64_t enabled, int quiet)
{
	struct space *s = &spaces[space];
	unsigned from, to, i, k;

	check(space, address, n);
	settle();
	for (from = 0; from < n && !(enabled >> from & 1); from++)
		;
	for (to = n; to > from && !(enabled >> (to - 1) & 1); to--)
		;
	for (i = from; i < to; i++)
		if (!(enabled >> i & 1))
			pc_fatal("a write of %u bytes at %x with holes", n, address);
	pc_log("%s %s %04x.%u %s", quiet ? "w" : "W", s->name, address + from, to - from, hex(bytes + from, to - from));
	for (i = from; i < to; i++) {
		uint8_t fixed = s->fixed[address + i];

		s->byte[address + i] = (uint8_t)((s->byte[address + i] & fixed) | (bytes[i] & ~fixed));
		s->used[address + i] = 1;
	}
	for (k = 0; k < n_rules; k++) {
		const struct field *w = &rules[k].when;
		uint32_t v = 0;

		if (w->space != space || w->address + w->width <= address + from || w->address >= address + to)
			continue;
		for (i = 0; i < w->width; i++)
			v |= (uint32_t)s->byte[w->address + i] << 8 * i;
		if ((v & w->mask) == w->value)
			change_later(&rules[k].then, rules[k].after);
	}
	if (pc_device_access)
		pc_device_access(space, address + from, to - from, PC_AFTER_WRITE);
}

/* The bytes that the driver has written so far. letter: F at the end, S at a mark. */
static void written_state(char letter)
{
	unsigned s;
	uint32_t a, end;
	char what[32];

	settle();
	for (s = 0; s < n_spaces; s++)
		for (a = 0; a < PC_SPACE_SIZE; a = end + 1) {
			for (end = a; end < PC_SPACE_SIZE && spaces[s].used[end] && end - a < 4 && (end & ~3u) == (a & ~3u);)
				end++;
			if (end == a)
				continue;
			sprintf(what, "%c %s %04x.%u", letter, spaces[s].name, a, end - a);
			pc_log("%s %s", what, hex(spaces[s].byte + a, end - a));
			end--;
		}
}

/* ---- the script ------------------------------------------------------------------ */

unsigned pc_hex(const char *text, uint8_t *bytes, unsigned room)
{
	unsigned n = 0, v;

	if (!strcmp(text, "-"))
		return 0;
	for (; text[0] && text[1]; text += 2, n++) {
		if (n == room || sscanf(text, "%2x", &v) != 1)
			pc_fatal("bad or long bytes in the script: %.40s", text);
		bytes[n] = (uint8_t)v;
	}
	return n;
}

/* An operation ends when nothing has happened for a while: a driver may sleep
 * and wait in it. The limit is above the longest wait of any driver. */
#define QUIET 60000000ull
static void settle_side(const struct pc_side *side)
{
	uint64_t limit = pc_clock + 60000000000ull;
	unsigned long before;

	do {
		before = n_events;
		side->run(QUIET);
	} while (n_events != before && pc_clock < limit);
}

static uint64_t ms(const char *text) { return (uint64_t)(strtod(text, NULL) * 1e6); }

/* SPACE ADDRESS WIDTH MASK VALUE */
static struct field field(char **word)
{
	struct field f = { pc_space(word[0]), (uint32_t)strtoul(word[1], NULL, 16), (unsigned)atoi(word[2]),
			   (uint32_t)strtoul(word[3], NULL, 16), (uint32_t)strtoul(word[4], NULL, 16) };

	if (!f.width || f.width > 4 || (f.value & ~f.mask))
		pc_fatal("bad field at %s %s", word[0], word[1]);
	check(f.space, f.address, f.width);
	return f;
}

static int register_operation(int n, char **word)
{
	struct field f;

	if (!strcmp(word[0], "seed") && n == 2) {
		seed = (uint32_t)strtoul(word[1], NULL, 0);
	} else if (!strcmp(word[0], "space") && n == 2) {
		pc_space(word[1]);
	} else if ((!strcmp(word[0], "set") || !strcmp(word[0], "fix")) && n == 6) {
		settle();
		f = field(word + 1);
		set_field(&f, word[0][0] == 'f');
	} else if (!strcmp(word[0], "after") && n == 7) {
		f = field(word + 2);
		change_later(&f, ms(word[1]));
	} else if (!strcmp(word[0], "on") && n == 12) {
		if (n_rules == RULES)
			pc_fatal("too many rules");
		rules[n_rules].when = field(word + 1);
		rules[n_rules].after = ms(word[6]);
		rules[n_rules++].then = field(word + 7);
	} else if (!strcmp(word[0], "note")) {
		;			/* for the comparison */
	} else if (!strcmp(word[0], "mark")) {
		written_state('S');
	} else if (!strcmp(word[0], "reset") && n == 1) {
		memcpy(spaces, first, sizeof first);	/* as before the first operation */
		n_changes = 0;
	} else {
		return 0;
	}
	return 1;
}

void pc_open(const char *script_name, const char *log_name)
{
	script = fopen(script_name, "r");
	out = fopen(log_name, "w");
	if (!script || !out)
		pc_fatal("cannot open %s or %s", script_name, log_name);
	setvbuf(out, NULL, _IOLBF, 0);		/* a crash loses nothing */
}

void pc_run(const struct pc_side *side)
{
	static char line[1 << 17];
	char text[sizeof line], *word[64];
	int n, started = 0;

	while (fgets(line, sizeof line, script)) {
		line[strcspn(line, "#\n")] = 0;
		strcpy(text, line);
		for (n = 0, word[0] = strtok(text, " \t"); word[n] && n < 63;)
			word[++n] = strtok(NULL, " \t");
		if (!n)
			continue;
		if (!started && !strcmp(word[0], "start")) {
			started = 1;
			memcpy(first, spaces, sizeof first);
			continue;
		}
		if (started)
			pc_log("= %.100s", line);
		if (!strcmp(word[0], "run") && n == 2)
			side->run(ms(word[1]));
		else if (register_operation(n, word) || pc_bus_operation(n, word))
			continue;		/* no time passes */
		else if (!side->operation(n, word))
			pc_fatal("cannot read: %s", line);
		else
			settle_side(side);
		if (started)
			side->state();
	}
	pc_log("= end");
	written_state('F');
	fclose(out);
	fclose(script);
}
