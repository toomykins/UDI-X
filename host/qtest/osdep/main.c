/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * One case of a test, from start to end: "test CASE DIR". run.py starts it.
 * Exit status 0: passed, 1: a check failed, 3: QEMU was lost, anything else:
 * a crash.
 */
#include <errno.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <unistd.h>
#include <sanitizer/lsan_interface.h>
#include "host.h"

const struct qt_case *qt_case;
static const char *directory;
static unsigned passed, failed;

/* ---- checks -------------------------------------------------------------- */

bool qt_report(bool ok, const char *format, ...)
{
	va_list ap;

	printf(ok ? "PASS " : "FAIL ");
	va_start(ap, format);
	vprintf(format, ap);
	va_end(ap);
	printf("\n");
	*(ok ? &passed : &failed) += 1;
	return ok;
}

void qt_log(const char *format, ...)
{
	va_list ap;

	va_start(ap, format);
	vprintf(format, ap);
	va_end(ap);
	printf("\n");
}

int qt_fatal_status = 1;

/* The kernel ends QEMU with us. */
void qt_fatal(const char *format, ...)
{
	va_list ap;

	printf("FAIL ");
	va_start(ap, format);
	vprintf(format, ap);
	va_end(ap);
	printf(" (at %llu.%06llu ms)\n", (unsigned long long)(qt_now() / 1000000),
	       (unsigned long long)(qt_now() % 1000000));
	fflush(stdout);
	_exit(qt_fatal_status);
}

bool qt_fault(const char *name)
{
	const char *fault = getenv("QT_FAULT");

	return fault && !strcmp(fault, name);
}

/* ---- files ----------------------------------------------------------------- */

const char *qt_path(const char *name)
{
	static char paths[4][512];
	static unsigned next;
	char *path = paths[next++ % 4];

	if (snprintf(path, sizeof paths[0], *name ? "%s/%s" : "%s", directory, name) >= (int)sizeof paths[0])
		qt_fatal("path too long");
	return path;
}

static FILE *open_file(const char *name, const char *mode)
{
	FILE *f = fopen(qt_path(name), mode);

	if (!f)
		qt_fatal("%s: %s", qt_path(name), strerror(errno));
	return f;
}

void qt_save_sparse(const char *name, const void *data, size_t size, uint64_t length)
{
	FILE *f = open_file(name, "wb");

	if (fwrite(data, 1, size, f) != size || fflush(f) || ftruncate(fileno(f), (off_t)length) || fclose(f))
		qt_fatal("cannot write %s", name);
}

void qt_save(const char *name, const void *data, size_t size)
{
	qt_save_sparse(name, data, size, size);
}

void qt_patch(const char *name, uint64_t offset, const void *data, size_t size)
{
	FILE *f = open_file(name, "r+b");

	if (fseeko(f, (off_t)offset, SEEK_SET) || fwrite(data, 1, size, f) != size || fclose(f))
		qt_fatal("cannot write %s", name);
}

void qt_load(const char *name, uint64_t offset, void *data, size_t size)
{
	FILE *f = open_file(name, "rb");

	if (fseeko(f, (off_t)offset, SEEK_SET) || fread(data, 1, size, f) != size)
		qt_fatal("%s is too short", name);
	fclose(f);
}

void qt_pattern(void *data, size_t size, uint32_t seed)
{
	uint32_t x = seed * 2654435761u + 0x9e3779b9u;
	uint8_t *p = data;

	while (size--) {			/* xorshift */
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		*p++ = (uint8_t)(x >> 11);
	}
}

/* ---- the run ------------------------------------------------------------------- */

static off_t setup_errors;

/* Some machines complain while they load their firmware, before the test. */
static void skip_guest_errors(void)
{
	FILE *f = open_file("guest-errors.log", "r");

	fseeko(f, 0, SEEK_END);
	setup_errors = ftello(f);
	fclose(f);
}

/* The model's own complaints, such as an access to a register it has not. */
static void check_guest_errors(void)
{
	FILE *f = open_file("guest-errors.log", "r");
	char line[256];
	unsigned n = 0;

	fseeko(f, setup_errors, SEEK_SET);
	while (fgets(line, sizeof line, f))
		if (n++ < 10)
			printf("model: %s", line);
	fclose(f);
	if (qt_case->guest_errors)
		printf("%u lines from the model are allowed: %s\n", n, qt_case->guest_errors);
	else
		qt_check(n == 0, "the model reports no guest error");
}

static int leaks_checked;
int __lsan_is_turned_off(void);
int __lsan_is_turned_off(void) { return leaks_checked; }	/* not again at the exit */

int main(int argc, char **argv)
{
	const uint16_t probe = 1;
	unsigned long unclaimed;

	setvbuf(stdout, NULL, _IOLBF, 0);
	if (!*(const uint8_t *)&probe) {
		fprintf(stderr, "this host must run on a little-endian machine\n");
		return 2;
	}
	if (argc == 2 && !strcmp(argv[1], "--list")) {
		for (qt_case = qt_cases; qt_case->name; qt_case++)
			printf("%s %s %s\n", qt_case->name, BOARD->qemu, BOARD->machine);
		return 0;
	}
	if (argc != 3) {
		fprintf(stderr, "usage: %s CASE DIR | --list\n", argv[0]);
		return 2;
	}
	for (qt_case = qt_cases; qt_case->name && strcmp(qt_case->name, argv[1]); qt_case++)
		;
	if (!qt_case->name) {
		fprintf(stderr, "no case %s\n", argv[1]);
		return 2;
	}
	prctl(PR_SET_PDEATHSIG, SIGKILL);	/* never outlives run.py */
	directory = argv[2];
	if (qt_case->prepare)
		qt_case->prepare();
	__lsan_disable();		/* the argument strings live as long as the process */
	qt_qemu_start();
	__lsan_enable();
	skip_guest_errors();
	if (BOARD->setup)
		BOARD->setup();
	qt_bus_start();
	qt_dma_start();
	qt_udi_start();
	qt_case->run();
	qt_udi_stop();
	unclaimed = qt_unclaimed();
	qt_check(!unclaimed, "every interrupt was claimed (%lu were not)", unclaimed);
	/* Control blocks, memory and channels: nothing refers to them any more. */
	qt_check(!__lsan_do_recoverable_leak_check(), "no driver or client lost memory");
	leaks_checked = 1;
	check_guest_errors();
	qt_qemu_stop();
	printf("%s: %u passed, %u failed\n", qt_case->name, passed, failed);
	return failed || !passed;
}
