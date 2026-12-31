/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_tpm with both register interfaces, udi_tpm_i2c, and swtpm behind QEMU's
 * devices. host/minikernel/groups/common/tpm_backend.py is between QEMU and
 * swtpm and does what this test tells it. Only PCR 16 is changed, which is
 * there for tests.
 */
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include <udi.h>
#include "qtest.h"
#include "boards/pc.h"
#include "checks/i2c.h"
#include "mk_gio.h"
#include "../udi_tpm/tpm_gio.h"

#define BASE		0xfed40000u
#define SIZE		4096

static bool tis_interrupt(void)
{
	uint32_t enable = (uint32_t)qt_read(BASE + 8, 4, QT_LITTLE);

	return enable >> 31 && (enable & 0x87 & qt_read(BASE + 0x10, 4, QT_LITTLE));
}

static const struct qt_device tis = {
	.name = "tpm", .compatible = { "tcg,tpm-tis-mmio" },
	.regs = { { .base = BASE, .size = 0x5000 } }, .irqs = { QT_ASSERTED(tis_interrupt) },
}, crb = {		/* the driver sees by itself what it is */
	.name = "tpm", .compatible = { "tcg,tpm-tis-mmio" }, .regs = { { .base = BASE, .size = 0x1000 } },
}, on_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "tcg,tpm-tis-i2c@2e")),
	absent = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "infineon,slb9673@2e"));

/* ---- the software TPM --------------------------------------------------------- */

static pid_t backend;
static int control = -1;

/* It ends when QEMU does. Its directory must stay until then. */
static void reap(void)
{
	unsigned i;

	for (i = 0; i < 500; i++) {
		if (waitpid(backend, NULL, WNOHANG) == backend)
			return;
		nanosleep(&(struct timespec){ .tv_nsec = 10000000 }, NULL);
	}
	kill(backend, SIGKILL);
	waitpid(backend, NULL, 0);
}

static void start_tpm(void)
{
	char script[4096];
	unsigned i;

	snprintf(script, sizeof script, "%.*s/../../../host/minikernel/groups/common/tpm_backend.py",
		 (int)(strrchr(__FILE__, '/') - __FILE__), __FILE__);
	fflush(stdout);
	backend = fork();
	if (backend < 0)
		qt_fatal("fork: %s", strerror(errno));
	if (backend == 0) {
		execlp("python3", "python3", "-I", script, qt_path("."), (char *)NULL);
		perror("python3");
		_exit(127);
	}
	atexit(reap);
	for (i = 0; access(qt_path("tpm"), F_OK); i++) {
		if (i == 3000 || waitpid(backend, NULL, WNOHANG) == backend)
			qt_fatal("the software TPM does not start. Is swtpm installed?");
		nanosleep(&(struct timespec){ .tv_nsec = 10000000 }, NULL);
	}
}

/* Tell it something. The answer is valid until the next call. */
static const char *ask(const char *line)
{
	static char answer[4 * SIZE + 100];
	struct sockaddr_un to = { .sun_family = AF_UNIX };
	size_t used = 0;
	ssize_t n;

	if (control < 0) {
		snprintf(to.sun_path, sizeof to.sun_path, "%s", qt_path("control"));
		control = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
		if (control < 0 || connect(control, (struct sockaddr *)&to, sizeof to))
			qt_fatal("control: %s", strerror(errno));
	}
	if (write(control, line, strlen(line)) < 0 || write(control, "\n", 1) != 1)
		qt_fatal("control: %s", strerror(errno));
	while (!used || answer[used - 1] != '\n') {
		n = read(control, answer + used, sizeof answer - used);
		if (n <= 0)
			qt_fatal("the software TPM is gone");
		used += (size_t)n;
	}
	answer[used - 1] = 0;
	return answer;
}

static void tell(const char *line)
{
	if (strcmp(ask(line), "ok"))
		qt_fatal("%s: refused", line);
}

static char *hex(char *to, const uint8_t *data, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		sprintf(to + 2 * i, "%02x", data[i]);
	return to + 2 * n;
}

/* ---- commands --------------------------------------------------------------------- */

struct message {
	unsigned status;
	unsigned long size;		/* of the response */
	uint8_t data[SIZE + 8];
};
static struct message flight[MK_GIO_SLOTS];

/* The length of the command is filled in. */
#define START(slot, limit, ...) \
	start(slot, limit, (const uint8_t[]){ __VA_ARGS__ }, sizeof((const uint8_t[]){ __VA_ARGS__ }))
static void start(int slot, unsigned long limit, const uint8_t *command, unsigned size)
{
	struct message *m = &flight[slot];

	memset(m, 0xee, sizeof *m);
	memcpy(m->data, command, size);
	m->data[2] = m->data[3] = 0;
	m->data[4] = (uint8_t)(size >> 8);
	m->data[5] = (uint8_t)size;
	if (mk_gio_start(0, slot, TPM_GIO_OP_TRANSMIT, limit, m->data, SIZE))
		qt_fatal("slot %d takes no command", slot);
}

static bool ended(int slot)
{
	return mk_gio_done(0, slot, &flight[slot].status, &flight[slot].size);
}

static struct message *finish(int slot)
{
	if (!QT_WAIT(ended(slot), 100000))
		qt_fatal("a command does not end");
	return &flight[slot];
}

/* The response code of the TPM. */
#define NOTHING 0xffffffffu
static uint32_t code(const struct message *m)
{
	return m->status || m->size < 10 ? NOTHING :
	       (uint32_t)m->data[6] << 24 | (uint32_t)m->data[7] << 16 | (uint32_t)m->data[8] << 8 | m->data[9];
}

#define RUN(...)	(START(0, 0, __VA_ARGS__), code(finish(0)))
#define HEAD		0x80, 1, 0, 0, 0, 0, 0, 0
#define RANDOM(n)	HEAD, 1, 0x7b, 0, (n)
#define PCR_READ	HEAD, 1, 0x7e, 0, 0, 0, 1, 0, 11, 3, 0, 0, 1

static bool works(void)
{
	return RUN(RANDOM(8)) == 0 && flight[0].size == 20;
}

/* What the guest side sent and got is what the TPM got and sent. */
static bool same_on_wire(const uint8_t *command, unsigned size)
{
	static char text[4 * SIZE + 2];
	char *end = hex(text, command, size);

	*end++ = ' ';
	hex(end, flight[0].data, flight[0].size);
	return !strcmp(ask("last"), text);
}

static void work(void)
{
	/* SHA-256 of these, by Python's hashlib: 1000 bytes i * 7 % 256, and 32
	 * zero bytes followed by the bytes 0 to 31. */
	static const char digest[] = "89f4ff56a25dd1db06a4ce6033603775d705fb96f30f8693733fef602a1ca532",
			  extended[] = "bb2275c49f28ad52cae6d55e34a974a58c7a3ba26f976e8ecbbe7a536918dc73";
	static const uint8_t zero[32], tail[] = { 0, 11, 0x40, 0, 0, 7 };
	uint8_t command[1018] = { HEAD, 1, 0x7d, 1000 >> 8, 1000 & 0xff }, before[16];
	uint8_t extend[] = { 0x80, 2, 0, 0, 0, 0, 0, 0, 1, 0x82, 0, 0, 0, 16, 0, 0, 0, 9, 0x40, 0, 0, 9, 0, 0, 0, 0, 0,
			     0, 0, 0, 1, 0, 11, [33 + 31] = 0 };
	uint8_t got[32];
	char text[65];
	unsigned i;

	qt_check(RUN(RANDOM(8)) == 0x100, "without its startup the TPM refuses to work");
	qt_check(RUN(HEAD, 1, 0x44, 0, 0) == 0 && RUN(HEAD, 1, 0x43, 1) == 0, "startup and full self test");

	qt_check(RUN(RANDOM(16)) == 0 && flight[0].size == 28, "random numbers");
	command[5] = 0;
	memcpy(before, flight[0].data + 12, 16);
	qt_check(same_on_wire((const uint8_t[]){ 0x80, 1, 0, 0, 0, 12, 0, 0, 1, 0x7b, 0, 16 }, 12),
		 "command and response are those at the TPM");
	qt_check(RUN(RANDOM(16)) == 0 && memcmp(before, flight[0].data + 12, 16), "and others the next time");

	for (i = 0; i < 1000; i++)
		command[12 + i] = (uint8_t)(i * 7);
	memcpy(command + 1012, tail, sizeof tail);
	start(0, 0, command, sizeof command);
	qt_check(code(finish(0)) == 0 && (hex(text, flight[0].data + 12, 32), !strcmp(text, digest)),
		 "SHA-256 of 1000 bytes");
	qt_check(RUN(HEAD, 1, 0x7a, 0, 0, 0, 2, 0, 0, 1, 0x1f, 0, 0, 0, 254) == 0 && flight[0].size > 400,
		 "a response of %lu bytes", flight[0].size);
	qt_check(RUN(HEAD, 0x0b, 0xad) == 0x143, "an error of the TPM is an answer");

	if (qt_fault("changed-response"))
		tell("arm flip 40");
	qt_check(RUN(PCR_READ) == 0 && flight[0].size == 62 && !memcmp(flight[0].data + 30, zero, 32), "PCR 16 is zero");
	for (i = 0; i < 32; i++)
		extend[33 + i] = (uint8_t)i;
	extend[40] ^= qt_fault("changed-digest");
	start(0, 0, extend, sizeof extend);
	qt_check(code(finish(0)) == 0 && RUN(PCR_READ) == 0, "PCR 16 extended");
	memcpy(got, flight[0].data + 30, 32);
	hex(text, got, 32);
	qt_check(!strcmp(text, extended), "it is now the right digest");
	qt_check(strstr(ask("tpm 8001000000140000017e00000001000b03000001"), text) != NULL, "also if the TPM is asked directly");
}

/* ---- requests ------------------------------------------------------------------------ */

static void wait_held(void)
{
	unsigned i;

	for (i = 0; i < 2000; i++) {
		if (!strcmp(ask("held"), "yes"))
			return;
		qt_run(1000);
	}
	qt_fatal("no command reaches the TPM");
}

static void requests(void)
{
	static uint8_t command[SIZE + 8] = { RANDOM(8) };
	unsigned long max = mk_gio_size(0);
	unsigned i, wrong = 0;
	uint64_t since;
	char stats[40];

	strcpy(stats, ask("stats"));
	command[5] = 13;
	wrong += mk_gio(0, TPM_GIO_OP_TRANSMIT, 0, command, 12, 1000) != UDI_STAT_NOT_UNDERSTOOD;
	command[5] = 9;
	wrong += mk_gio(0, TPM_GIO_OP_TRANSMIT, 0, command, 12, 1000) != UDI_STAT_NOT_UNDERSTOOD;
	wrong += mk_gio(0, TPM_GIO_OP_TRANSMIT, 0, command, 9, 1000) != UDI_STAT_NOT_UNDERSTOOD;
	wrong += mk_gio(0, TPM_GIO_OP_TRANSMIT, 0, NULL, 0, 1000) != UDI_STAT_NOT_UNDERSTOOD;
	wrong += mk_gio(0, UDI_GIO_OP_READ, 0, command, 12, 1000) != UDI_STAT_NOT_SUPPORTED;
	command[4] = (uint8_t)((max + 1) >> 8);
	command[5] = (uint8_t)(max + 1);
	wrong += mk_gio(0, TPM_GIO_OP_TRANSMIT, 0, command, sizeof command, 1000) != UDI_STAT_NOT_UNDERSTOOD;
	qt_check(!wrong && !strcmp(stats, ask("stats")), "bad requests do not reach the TPM, which takes %lu bytes", max);

	tell("arm hold");
	for (i = 0; i < TPM_GIO_QUEUE + 2; i++)
		START((int)i, 0, RANDOM((uint8_t)(8 + i)));
	qt_check(finish(TPM_GIO_QUEUE + 1)->status == UDI_STAT_BUSY, "more than the queue holds is refused");
	wait_held();
	qt_check(!ended(0), "the first command waits for the TPM");
	tell("release");
	for (i = 0; i <= TPM_GIO_QUEUE; i++)
		wrong += code(finish((int)i)) != 0 || flight[i].size != 20 + i;
	qt_check(!wrong, "%u commands got their own responses", TPM_GIO_QUEUE + 1);

	tell("arm cancel");
	START(0, 0, RANDOM(8));
	START(1, 0, RANDOM(9));
	wait_held();
	since = qt_now();
	qt_check(mk_gio_start(0, 2, TPM_GIO_OP_CANCEL, 0, NULL, 0) == 0 && finish(2)->status == UDI_OK &&
		 code(finish(0)) == 0x909 &&
		 qt_now() - since < 2000000000, "a command is cancelled");
	qt_check(code(finish(1)) == 0 && flight[1].size == 21, "the one after it is not");

	tell("arm cancel");
	since = qt_now();
	START(0, 300, RANDOM(8));
	finish(0);
	since = (qt_now() - since) / 1000000;
	qt_check(flight[0].status == UDI_STAT_TIMEOUT && since >= 300, "its time limit ends a command, after %u ms",
		 (unsigned)since);
	qt_check(works(), "and the next one is good");

	tell("arm hold");
	START(0, 100, RANDOM(8));
	START(1, 0, RANDOM(8));
	wrong = finish(0)->status != UDI_STAT_TIMEOUT || finish(1)->status != UDI_STAT_HW_PROBLEM;
	qt_check(!wrong, "a TPM that hangs is given up, with all that wait");
	tell("release");
	qt_check(works(), "and works again when it has come back");
}

/* ---- what the registers should never say ------------------------------------------------ */

/* A command whose response is complete in the TPM, before the driver looks. */
static void ready_to_read(void)
{
	tell("arm hold");
	START(0, 0, RANDOM(8));
	wait_held();
	tell("release");
}

static bool gives(unsigned status)
{
	return finish(0)->status == status && !qt_injections_left() && works();
}

/* The bytes of a header from the FIFO, or from a CRB's buffer. */
static void inject_header(unsigned reg, unsigned step, uint32_t size)
{
	const uint8_t header[6] = { 0x80, 1, (uint8_t)(size >> 24), (uint8_t)(size >> 16), (uint8_t)(size >> 8),
				    (uint8_t)size };
	unsigned i;

	for (i = 0; i < 6; i++)
		(i ? qt_inject_also : qt_inject)("tpm", 0, reg + i * step, header[i], 1);
}

static void bad_lengths(unsigned reg, unsigned step)
{
	static const uint32_t sizes[] = { 0, 9, SIZE + 1, 0x10000, 0x80000000, 0xffffffff };
	unsigned i, wrong = 0;

	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		START(0, 0, RANDOM(8));
		inject_header(reg, step, sizes[i]);
		wrong += !gives(UDI_STAT_HW_PROBLEM);
	}
	qt_check(!wrong, "impossible lengths of a response are refused");
}

#define STS		0x18
#define STATUS(low, burst) ((uint32_t)(burst) << 8 | (low))

static void bad_fifo(void)
{
	unsigned long before;

	bad_lengths(0x24, 0);
	START(0, 0, RANDOM(8));
	inject_header(0x24, 0, 25);
	qt_check(gives(UDI_STAT_HW_PROBLEM), "a response that ends too early");
	START(0, 0, RANDOM(8));
	inject_header(0x24, 0, 15);
	qt_check(gives(UDI_STAT_HW_PROBLEM), "or goes on");

	/* A static burst count: zero until as many bytes have been moved. */
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, STS, STATUS(0x40, 64), 1);		/* ready, all but one byte follow */
	qt_inject_also("tpm", 0, STS, STATUS(0x88, 0), 1);	/* one more, please */
	qt_inject_also("tpm", 0, STS, STATUS(0x80, 0), 1);	/* complete */
	before = (unsigned long)(qt_now() / 1000000);
	qt_check(gives(UDI_OK) && qt_now() / 1000000 - before < 1000, "a command to a TPM with a static burst count");
	qt_hold_interrupts(true);				/* the driver takes a long nap */
	ready_to_read();
	while (!(qt_read(BASE + STS, 1, QT_LITTLE) & 0x10))
		qt_qemu_finish();
	qt_inject("tpm", 0, STS, STATUS(0x90, 64), 1);		/* the header follows */
	qt_inject_also("tpm", 0, STS, STATUS(0x90, 0), 1);	/* and the rest */
	qt_inject_also("tpm", 0, STS, STATUS(0x80, 0), 1);
	qt_hold_interrupts(false);
	qt_check(gives(UDI_OK), "a response from one");

	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, STS, STATUS(0x40, 64), 1);
	qt_inject_also("tpm", 0, STS, STATUS(0x80, 64), 1);
	qt_check(gives(UDI_STAT_HW_PROBLEM), "a TPM that wants no more before the end");
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, STS, STATUS(0x40, 64), 1);
	qt_inject_also("tpm", 0, STS, STATUS(0x88, 64), 2);
	qt_check(gives(UDI_STAT_HW_PROBLEM), "or more after it");
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, STS, 0xffffffff, 1);
	qt_check(gives(UDI_STAT_NOT_RESPONDING), "no TPM any more");
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, STS, 0, 1000);
	qt_check(finish(0)->status == UDI_STAT_TIMEOUT && qt_injections_left(), "a TPM that does not get ready");
	qt_inject("tpm", 0, STS, 0, 0);
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, 0, 0x81, 1000);
	qt_check(finish(0)->status == UDI_STAT_BUSY && qt_injections_left(), "one that another locality uses");
	qt_inject("tpm", 0, 0, 0, 0);
	qt_check(works(), "good again after all");
}

static void bad_crb(void)
{
	bad_lengths(0x80, 1);
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, 0x44, 1, 1);
	qt_check(gives(UDI_STAT_HW_PROBLEM), "a fatal error before the command");
	ready_to_read();
	qt_inject("tpm", 0, 0x44, 1, 1);
	qt_check(gives(UDI_STAT_HW_PROBLEM), "or after it");
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, 0, 0xffffffff, 1);
	qt_check(gives(UDI_STAT_NOT_RESPONDING), "no TPM any more");
	START(0, 0, RANDOM(8));
	qt_inject("tpm", 0, 0, 0x86, 1000);
	qt_check(finish(0)->status == UDI_STAT_BUSY && qt_injections_left(), "one that another locality uses");
	qt_inject("tpm", 0, 0x40, 1, 1000);
	START(0, 0, RANDOM(8));
	qt_check(finish(0)->status == UDI_STAT_TIMEOUT && qt_injections_left(), "one that does not get ready");
	qt_inject("tpm", 0, 0x40, 0, 0);
	qt_check(works(), "good again after all");
}

/* Bind with one wrong register. */
static void refused(const char *driver, unsigned reg, uint32_t value)
{
	qt_unbind(driver);
	qt_inject("tpm", 0, reg, value, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "a TPM with 0x%08x in register 0x%02x is refused", value, reg);
	qt_rescan();
}

/* ---- unbind --------------------------------------------------------------------------------- */

static void unbind(const char *driver)
{
	unsigned i, wrong = 0;

	/* First the client alone. Its command must not run on for nobody. */
	tell("arm cancel");
	START(0, 0, RANDOM(8));
	wait_held();
	qt_unbind_start("giomap");
	qt_check(QT_WAIT(qt_unbound(), 5000) && ended(0) && flight[0].status == UDI_STAT_TERMINATED &&
		 qt_bound(driver) == 1, "the client goes during a command, the driver stays");
	for (i = 0; i < 2000 && !strcmp(ask("held"), "yes"); i++)
		qt_run(1000);
	qt_check(i < 2000, "and has the TPM cancel the command");
	qt_unbind(driver);
	qt_rescan();
	qt_check(works(), "with a new client it works");

	tell("arm cancel");
	for (i = 0; i < 3; i++)
		START((int)i, 0, RANDOM(8));
	wait_held();
	qt_unbind(driver);
	for (i = 0; i < 3; i++)
		wrong += !ended((int)i) || flight[i].status != UDI_STAT_TERMINATED;
	qt_check(!wrong, "unbound during a command, all came back as terminated");
	qt_rescan();
	qt_check(works(), "bound again, it works");
}

/* ---- the cases -------------------------------------------------------------------------------- */

static void run_tis(void)
{
	unsigned long before;

	qt_check(qt_bound("udi_tpm") == 1 && mk_gio_units() == 1, "the driver is bound");
	work();
	before = qt_interrupts("tpm");
	qt_check(works() && works() && qt_interrupts("tpm") == before + 2, "an interrupt for each response");
	requests();
	bad_fifo();
	unbind("udi_tpm");
	qt_check(works() && !(qt_read(BASE, 1, QT_LITTLE) & 0x20), "the locality is free when nothing runs");
	refused("udi_tpm", 0x30, 5);
	refused("udi_tpm", 0xf00, 0);
	qt_check(works(), "it works");
	qt_unbind("udi_tpm");
	qt_check(!(qt_read(BASE + 8, 4, QT_LITTLE) & 0x80000087), "the interrupts are off");
}

static void run_crb(void)
{
	qt_check(qt_bound("udi_tpm") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == 3968, "the driver is bound");
	work();
	requests();
	bad_crb();
	unbind("udi_tpm");
	qt_check(works() && !(qt_read(BASE, 4, QT_LITTLE) & 2), "the locality is free when nothing runs");
	refused("udi_tpm", 0x5c, 0x7fff0000);
	refused("udi_tpm", 0x58, 64);
	qt_check(works(), "it works");
	/* swtpm goes away. QEMU then reports a fatal error until its reset. */
	tell("hangup");
	START(0, 1000, RANDOM(8));
	qt_check(finish(0)->status == UDI_STAT_HW_PROBLEM, "a TPM that is lost");
	START(0, 1000, RANDOM(8));
	qt_check(finish(0)->status == UDI_STAT_HW_PROBLEM, "stays lost");
}

/* Every access of the driver, as QEMU's model has seen it. */
static void run_traced(void)
{
	unsigned reads = 0, wrong = 0, size, reg, value, cancelled = 0, cleared = 0, late = 0;
	bool set = false;
	char line[200];
	FILE *f;

	qt_check(RUN(HEAD, 1, 0x44, 0, 0) == 0, "startup");
	tell("arm cancel");
	START(0, 0, RANDOM(8));
	wait_held();
	qt_check(mk_gio_start(0, 2, TPM_GIO_OP_CANCEL, 0, NULL, 0) == 0 && finish(2)->status == UDI_OK &&
		 code(finish(0)) == 0x909 && works(), "a command is cancelled, the next one is not");
	/* It goes on when the TPM is back. */
	tell("arm hold");
	START(0, 100, RANDOM(8));
	qt_check(finish(0)->status == UDI_STAT_TIMEOUT, "a TPM that hangs");
	tell("release");
	qt_check(works(), "works again");

	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no trace");
	while (fgets(line, sizeof line, f)) {
		if (sscanf(line, "tpm_tis_mmio_read read.%u(%x)", &size, &reg) == 2) {
			/* This test polls 8 and 0x10 too. The model has no size for the FIFO. */
			reads += reg != 8 && reg != 0x10;
			wrong += reg != 0x24 && size != (reg == 0 || reg == 0xf04 ? 1 : 4);
		} else if (sscanf(line, "tpm_tis_mmio_write write.%u(%x) = %x", &size, &reg, &value) == 3) {
			wrong += size != (reg == 8 || reg == 0x10 ? 4 : 1);
			if (reg == 0x1b) {
				set = value & 1;
				*(set ? &cancelled : &cleared) += 1;
			}
			late += set && reg == 0x18 && value == 0x20;
		}
	}
	fclose(f);
	qt_check(reads > 100 && !wrong, "%u reads, and no access is longer than its register", reads);
	qt_check(cancelled == 2 && cleared == 2 && !set && !late, "%u cancel requests, each taken back before the next command",
		 cancelled);
}

/* Wait until the driver sends the number of a TPM register. */
static bool selects(unsigned reg)
{
	return QT_WAIT((qt_read(I2C_ASPEED_BUS + 0x20, 4, QT_LITTLE) & 0xff) == reg, 1000);
}

static void run_i2c(void)
{
	unsigned i;

	qt_check(qt_bound("udi_tpm_i2c") == 1 && mk_gio_units() == 1, "the driver is bound");
	work();
	requests();

	/* The interrupt says that the TPM refused the byte. */
	START(0, 0, RANDOM(8));
	qt_check(selects(0x18), "the driver looks at the status");
	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_check(gives(UDI_OK), "a refused transfer is repeated");

	/* Wrong bytes arrive when the driver reads the checksum. */
	for (i = 0; i < 2; i++) {
		START(0, 0, RANDOM(8));
		if (i)
			qt_check(selects(0x44) && selects(0x5d) && selects(0x18), "the checksum of the command is read");
		qt_check(selects(0x44), "the driver reads the checksum of the %s", i ? "response" : "command");
		qt_inject("i2c", 0, 0x20, 0x5a00, 4);
		qt_check(gives(UDI_STAT_DATA_ERROR), "a wrong checksum is noticed");
	}
	unbind("udi_tpm_i2c");
}

/* Nobody acknowledges the address. */
static void run_absent(void)
{
	unsigned long before = qt_interrupts("i2c"), count;
	uint64_t since = qt_now();

	qt_check(qt_bound("i2cbus") == 1 && qt_bound("udi_tpm_i2c") == 0, "the driver refuses a TPM that is not there");
	qt_rescan();
	since = (qt_now() - since) / 1000000;
	count = qt_interrupts("i2c") - before;
	qt_check(since >= 90 && since < 400 && count >= 100, "after %lu interrupts in %u ms", count, (unsigned)since);
}

static void run_empty(void)
{
	qt_check(qt_bound("udi_tpm") == 0 && mk_gio_units() == 0, "the driver refuses an empty address");
}

#define TPM(device) "-chardev", "socket,id=tpm,path={dir}/tpm", "-tpmdev", "emulator,id=tpm0,chardev=tpm", \
	"-device", device
const struct qt_case qt_cases[] = {
	{ .name = "tis", .board = &pc, .devices = QT_DEVICES(&tis), .prepare = start_tpm, .run = run_tis,
	  .args = QT_LIST(TPM("tpm-tis,tpmdev=tpm0")) },
	{ .name = "traced", .board = &pc, .devices = QT_DEVICES(&tis), .prepare = start_tpm, .run = run_traced,
	  .args = QT_LIST(TPM("tpm-tis,tpmdev=tpm0"), "-trace", "tpm_tis_mmio_read", "-trace", "tpm_tis_mmio_write"),
	  .guest_errors = "the trace is in the same file" },
	{ .name = "crb", .board = &pc, .devices = QT_DEVICES(&crb), .prepare = start_tpm, .run = run_crb,
	  .args = QT_LIST(TPM("tpm-crb,tpmdev=tpm0")) },
	{ .name = "i2c", .board = &i2c_ast2600, .devices = QT_DEVICES(&on_i2c), .prepare = start_tpm, .run = run_i2c,
	  .args = QT_LIST(TPM("tpm-tis-i2c,tpmdev=tpm0,bus=aspeed.i2c.bus.15,address=0x2e")) },
	{ .name = "absent", .board = &i2c_ast2600, .devices = QT_DEVICES(&absent), .run = run_absent },
	{ .name = "empty", .board = &pc, .devices = QT_DEVICES(&tis), .run = run_empty,
	  .guest_errors = "nothing is at the TPM's address" },
	{0}
};
