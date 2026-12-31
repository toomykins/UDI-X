/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * One QEMU process under "-accel qtest". No guest instruction runs. This
 * file speaks the qtest protocol (one command, one answer, interrupt lines
 * reported in between) and QMP, both over inherited sockets, and owns the
 * virtual clock.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include "host.h"

/* A wedged QEMU ends the run. Nothing is timed by this. */
#define ANSWER_MS 60000

struct stream {
	const char *name;
	int fd;
	uint8_t *bytes;			/* received and not yet taken */
	size_t used, room;
};
static struct stream qtest = { .name = "qtest" }, qmp = { .name = "qmp" };
static struct stream links[QT_MAX_LINKS];
static unsigned n_links;

static pid_t pid;
static bool big_target;
static uint8_t *ram;
static uint64_t now;
static bool level[QT_LINES], edge[QT_LINES];
#define EVENTS 256
static char *events[EVENTS];		/* QMP events not taken yet */
static unsigned n_events;

uint64_t qt_now(void) { return now; }

bool qt_line_level(unsigned line)
{
	if (line >= QT_LINES)
		qt_fatal("line %u is out of range", line);
	return level[line];
}

bool qt_line_edge(unsigned line)
{
	bool seen = edge[line];
	edge[line] = false;
	return seen;
}

/* The end of QEMU is not the failure of a check. */
static void lost(const char *what) __attribute__((noreturn));
static void lost(const char *what)
{
	qt_fatal_status = 3;
	qt_fatal("QEMU %s, see %s", what, qt_path("qemu.log"));
}

/* ---- streams -------------------------------------------------------------- */

/* Take what has arrived. Reading the links here too keeps QEMU from blocking
 * on a full socket while it owes us an answer. */
static void take(struct stream *s)
{
	ssize_t n;

	if (s->room - s->used < 65536) {
		s->room = s->room * 2 + 65536;
		s->bytes = realloc(s->bytes, s->room);
		if (!s->bytes)
			qt_fatal("out of memory");
	}
	n = recv(s->fd, s->bytes + s->used, s->room - s->used, MSG_DONTWAIT);
	if (n > 0)
		s->used += (size_t)n;
	else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
		if (s == &qtest || s == &qmp)
			lost("exited");
		s->fd = -1;		/* poll ignores it */
	}
}

static void wait_for(struct stream *s)
{
	struct pollfd p[2 + QT_MAX_LINKS];
	struct stream *all[2 + QT_MAX_LINKS];
	unsigned n = 0, i;
	size_t before = s->used;

	all[n++] = &qtest;
	all[n++] = &qmp;
	for (i = 0; i < n_links; i++)
		all[n++] = &links[i];
	for (i = 0; i < n; i++)
		p[i] = (struct pollfd){ .fd = all[i]->fd, .events = POLLIN };
	while (s->used == before) {
		int r = poll(p, n, ANSWER_MS);

		if (r == 0)
			lost("does not answer");
		for (i = 0; r > 0 && i < n; i++)
			if (p[i].revents) {
				take(all[i]);
				p[i].fd = all[i]->fd;
			}
	}
}

static void drop(struct stream *s, size_t n)
{
	s->used -= n;
	memmove(s->bytes, s->bytes + n, s->used);
}

/* The next line, valid until the next call, with waiting allowed or not. */
static char *line_of(struct stream *s, bool wait)
{
	static char *line;
	uint8_t *end;
	size_t n;

	while (!s->used || !(end = memchr(s->bytes, '\n', s->used))) {
		if (!wait)
			return NULL;
		wait_for(s);
	}
	n = (size_t)(end - s->bytes);
	free(line);
	line = strndup((char *)s->bytes, n);
	if (!line)
		qt_fatal("out of memory");
	drop(s, n + 1);
	return line;
}

static void put(int fd, const void *data, size_t size)
{
	const uint8_t *p = data;

	while (size) {
		ssize_t n = send(fd, p, size, MSG_NOSIGNAL);

		if (n < 0 && errno == EINTR)
			continue;
		if (n <= 0)
			lost("closed a socket");
		p += n;
		size -= (size_t)n;
	}
}

/* ---- the qtest protocol ------------------------------------------------------ */

static bool interrupt_line(const char *line)
{
	bool up = !strncmp(line, "IRQ raise ", 10);
	unsigned long n;

	if (!up && strncmp(line, "IRQ lower ", 10))
		return false;
	n = strtoul(line + 10, NULL, 0);
	if (n >= QT_LINES)
		qt_fatal("line %lu is out of range", n);
	if (up && !level[n])
		edge[n] = true;
	level[n] = up;
	return true;
}

static const char *command(const char *format, ...) __attribute__((format(printf, 1, 2)));
static const char *command(const char *format, ...)
{
	char text[512];
	const char *line;
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(text, sizeof text - 1, format, ap);
	va_end(ap);
	if (n < 0 || (size_t)n >= sizeof text - 1)
		qt_fatal("qtest command too long");
	text[n] = '\n';
	put(qtest.fd, text, (size_t)n + 1);
	while (interrupt_line(line = line_of(&qtest, true)))
		;
	if (strncmp(line, "OK", 2))
		qt_fatal("qtest: %.*s: %s", n, text, line);
	return line[2] == ' ' ? line + 3 : line + 2;
}

void qt_clock_step(uint64_t ns)
{
	uint64_t old = now;

	if (!ns)
		return;
	now = strtoull(command("clock_step %llu", (unsigned long long)ns), NULL, 0);
	if (now != old + ns)
		qt_fatal("the clock moved %llu ns instead of %llu", (unsigned long long)(now - old),
			 (unsigned long long)ns);
	mk_ticks = (unsigned long)(now / 1000000);
}

/*
 * qtest gives and takes values as a CPU of the target would see them, so the
 * order of the bytes on the bus follows the target. Undo that here: above
 * this function there are only bytes at increasing addresses.
 */
void qt_bus_access(uint64_t address, bool port, uint8_t *bytes, unsigned width, bool write)
{
	const char *size = width == 1 ? "b" : width == 2 ? "w" : width == 4 ? "l" : "q";
	unsigned long long a = address, v = 0;
	unsigned i;

	if (width != 1 && width != 2 && width != 4 && (width != 8 || port))
		qt_fatal("a bus access of %u bytes", width);
	if (write) {
		for (i = 0; i < width; i++)
			v |= (unsigned long long)bytes[i] << 8 * (big_target ? width - 1 - i : i);
		command(port ? "out%s 0x%llx 0x%llx" : "write%s 0x%llx 0x%llx", size, a, v);
		return;
	}
	v = strtoull(command(port ? "in%s 0x%llx" : "read%s 0x%llx", size, a), NULL, 0);
	for (i = 0; i < width; i++)
		bytes[i] = (uint8_t)(v >> 8 * (big_target ? width - 1 - i : i));
}

static uint64_t from_bytes(const uint8_t *b, unsigned width, enum qt_order order)
{
	uint64_t v = 0;
	unsigned i;

	for (i = 0; i < width; i++)
		v |= (uint64_t)b[i] << 8 * (order == QT_BIG ? width - 1 - i : i);
	return v;
}

static void to_bytes(uint8_t *b, unsigned width, enum qt_order order, uint64_t v)
{
	unsigned i;

	for (i = 0; i < width; i++)
		b[i] = (uint8_t)(v >> 8 * (order == QT_BIG ? width - 1 - i : i));
}

uint64_t qt_read(uint64_t address, unsigned width, enum qt_order order)
{
	uint8_t b[8];

	qt_bus_access(address, false, b, width, false);
	return from_bytes(b, width, order);
}

void qt_write(uint64_t address, unsigned width, enum qt_order order, uint64_t value)
{
	uint8_t b[8];

	to_bytes(b, width, order, value);
	qt_bus_access(address, false, b, width, true);
}

uint32_t qt_in(unsigned port, unsigned width)
{
	uint8_t b[8];

	qt_bus_access(port, true, b, width, false);
	return (uint32_t)from_bytes(b, width, QT_LITTLE);
}

void qt_out(unsigned port, unsigned width, uint32_t value)
{
	uint8_t b[8];

	to_bytes(b, width, QT_LITTLE, value);
	qt_bus_access(port, true, b, width, true);
}

void qt_set_line(const char *path, const char *gpio, unsigned line, bool on)
{
	command("set_irq_in %s %s %u %d", path, gpio ? gpio : "unnamed-gpio-in", line, on);
}

void *qt_ram(uint64_t address, size_t size)
{
	uint64_t off = address - BOARD->ram_base;

	if (!ram || address < BOARD->ram_base || off > BOARD->ram_size ||
	    size > BOARD->ram_size - off)
		qt_fatal("%zu bytes at 0x%llx are not in shared RAM", size, (unsigned long long)address);
	return ram + off;
}

/* ---- QMP ------------------------------------------------------------------------ */

static void note_event(const char *line)
{
	if (!strstr(line, "\"event\": \""))
		return;
	if (n_events == EVENTS)
		qt_fatal("more than %d QMP events that no qt_qmp_event took", EVENTS);
	events[n_events] = strdup(line);
	if (!events[n_events++])
		qt_fatal("out of memory");
}

static const char *qmp_reply(void)
{
	const char *line;

	while (strstr(line = line_of(&qmp, true), "\"event\": \""))
		note_event(line);
	return line;
}

const char *qt_qmp(const char *format, ...)
{
	char text[2048];
	const char *line;
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(text, sizeof text - 1, format, ap);
	va_end(ap);
	if (n < 0 || (size_t)n >= sizeof text - 1)
		qt_fatal("QMP command too long");
	text[n] = '\n';
	put(qmp.fd, text, (size_t)n + 1);
	line = qmp_reply();
	if (strncmp(line, "{\"return\"", 9))
		qt_fatal("QMP: %.*s: %s", n, text, line);
	return line;
}

/* qtest accepts any device as the one to intercept, even without lines. A
 * wrong one would only be noticed as a driver that never sees an interrupt. */
void qt_line_check(unsigned line, const char *user)
{
	const struct qt_intercept *tap = qt_case->intercept.path ? &qt_case->intercept : &BOARD->intercept;
	char want[128];

	if (!tap->path)
		qt_fatal("%s has an interrupt line, but there is no .intercept", user);
	snprintf(want, sizeof want, "\"name\": \"%s[%u]\"", tap->output ? tap->output : "unnamed-gpio-in", line);
	if (line >= QT_LINES ||
	    !strstr(qt_qmp("{\"execute\": \"qom-list\", \"arguments\": {\"path\": \"%s\"}}", tap->path), want))
		qt_fatal("%s: %s has no %s line %u", user, tap->path, tap->output ? tap->output : "input", line);
}

const char *qt_qmp_event(const char *name)
{
	static char *taken;
	char *line, want[64];
	unsigned i;

	qt_qemu_finish();
	take(&qmp);
	while ((line = line_of(&qmp, false)))
		note_event(line);
	snprintf(want, sizeof want, "\"event\": \"%s\"", name);
	for (i = 0; i < n_events; i++)
		if (strstr(events[i], want)) {
			free(taken);
			taken = events[i];
			memmove(events + i, events + i + 1, (--n_events - i) * sizeof *events);
			return taken;
		}
	return NULL;
}

/*
 * QEMU completes disk I/O and takes socket input when its own main loop gets
 * to it. Wait for that before the clock moves, or a loaded host would see
 * drivers time out. A transaction without actions only drains the disks. A
 * main loop that has answered twice since has also polled the sockets.
 */
void qt_qemu_finish(void)
{
	qt_qmp("{\"execute\": \"transaction\", \"arguments\": {\"actions\": []}}");
	command("endianness");
	command("endianness");
}

/* ---- links ------------------------------------------------------------------------ */

static struct stream *find_link(const char *name)
{
	unsigned i;

	for (i = 0; i < n_links; i++)
		if (!strcmp(links[i].name, name))
			return &links[i];
	qt_fatal("no link %s", name);
}

void qt_send(const char *name, const void *data, size_t size)
{
	put(find_link(name)->fd, data, size);
	qt_qemu_finish();		/* it arrives now, not at some later access */
}

size_t qt_available(const char *name)
{
	struct stream *s = find_link(name);

	if (s->fd >= 0)
		take(s);
	return s->used;
}

size_t qt_receive(const char *name, void *data, size_t size, unsigned ms)
{
	struct stream *s = find_link(name);

	QT_WAIT(qt_available(name) >= size, ms);
	if (size > s->used)
		size = s->used;
	if (size) {
		memcpy(data, s->bytes, size);
		drop(s, size);
	}
	return size;
}

void qt_send_frame(const char *name, const void *frame, size_t size)
{
	uint8_t message[4 + 65536];

	if (size > sizeof message - 4)
		qt_fatal("a frame of %zu bytes", size);
	to_bytes(message, 4, QT_BIG, size);
	memcpy(message + 4, frame, size);
	qt_send(name, message, size + 4);
}

static size_t frame_waiting(const struct stream *s)
{
	size_t n;

	if (s->used < 4)
		return 0;
	n = from_bytes(s->bytes, 4, QT_BIG);
	return s->used - 4 >= n ? n : 0;
}

size_t qt_receive_frame(const char *name, void *frame, size_t size, unsigned ms)
{
	struct stream *s = find_link(name);
	size_t n;

	if (!QT_WAIT((qt_available(name), frame_waiting(s)), ms))
		return 0;
	n = frame_waiting(s);
	if (n > size)
		qt_fatal("a frame of %zu bytes on %s", n, name);
	memcpy(frame, s->bytes + 4, n);
	drop(s, n + 4);
	return n;
}

/* ---- the process --------------------------------------------------------------------- */

static int pair(struct stream *s, const char *name)
{
	int fd[2], size = 1 << 20;

	if (socketpair(AF_UNIX, SOCK_STREAM, 0, fd))
		qt_fatal("socketpair: %s", strerror(errno));
	setsockopt(fd[0], SOL_SOCKET, SO_SNDBUF, &size, sizeof size);
	fcntl(fd[0], F_SETFD, FD_CLOEXEC);
	s->name = name;
	s->fd = fd[0];
	return fd[1];
}

static const char *text(const char *format, ...) __attribute__((format(printf, 1, 2)));
static const char *text(const char *format, ...)
{
	va_list ap;
	char *s;

	va_start(ap, format);
	if (vasprintf(&s, format, ap) < 0)
		abort();
	va_end(ap);
	return s;			/* lives as long as the process */
}

/* Replace {dir} and {link:NAME}. */
static const char *expand(const char *arg, const int *far)
{
	const char *open = strchr(arg, '{'), *close = open ? strchr(open, '}') : NULL;
	const char *value = NULL;
	unsigned i;

	if (!close)
		return arg;
	if (!strncmp(open, "{dir}", 5))
		value = qt_path("");
	for (i = 0; i < n_links; i++)
		if (!strncmp(open, "{link:", 6) && strlen(links[i].name) == (size_t)(close - open - 6) &&
		    !strncmp(open + 6, links[i].name, strlen(links[i].name)))
			value = text("%d", far[i]);
	if (!value)
		qt_fatal("cannot expand %s", arg);
	return text("%.*s%s%s", (int)(open - arg), arg, value, expand(close + 1, far));
}

static void share_ram(const char **machine, const char **object)
{
	const struct qt_board *b = BOARD;
	int fd = memfd_create("guest-ram", 0);

	if (fd < 0 || ftruncate(fd, (off_t)b->ram_size))
		qt_fatal("guest RAM: %s", strerror(errno));
	ram = mmap(NULL, b->ram_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	if (ram == MAP_FAILED)
		qt_fatal("mmap of guest RAM: %s", strerror(errno));
	*machine = text("%s,memory-backend=guest-ram", b->machine);
	*object = text("memory-backend-file,id=guest-ram,share=on,size=%llu,mem-path=/proc/self/fd/%d",
		       (unsigned long long)b->ram_size, fd);
}

void qt_qemu_start(void)
{
	const char *argv[128], *machine = BOARD->machine, *object = NULL, *line;
	const char *const *lists[2];
	int far[QT_MAX_LINKS], control, monitor;
	bool has_rtc = false;
	unsigned n = 0, i, k;
	const struct qt_intercept *tap;

	lists[0] = BOARD->args;
	lists[1] = qt_case->args;
	control = pair(&qtest, "qtest");
	monitor = pair(&qmp, "QMP");
	for (i = 0; i < QT_MAX_LINKS && qt_case->links[i]; i++) {
		far[i] = pair(&links[i], qt_case->links[i]);
		n_links++;
	}
	if (BOARD->ram_size)
		share_ram(&machine, &object);

	argv[n++] = text("qemu-system-%s", BOARD->qemu);
	argv[n++] = "-accel";
	argv[n++] = "qtest";
	argv[n++] = "-machine";
	argv[n++] = machine;
	if (object) {
		argv[n++] = "-m";
		argv[n++] = text("%lluK", (unsigned long long)BOARD->ram_size >> 10);
		argv[n++] = "-object";
		argv[n++] = object;
	}
	argv[n++] = "-nodefaults";
	argv[n++] = "-display";
	argv[n++] = "none";
	argv[n++] = "-chardev";
	argv[n++] = text("socket,id=qt-control,fd=%d", control);
	argv[n++] = "-qtest";
	argv[n++] = "chardev:qt-control";
	argv[n++] = "-qtest-log";
	argv[n++] = "none";
	argv[n++] = "-chardev";
	argv[n++] = text("socket,id=qt-monitor,fd=%d", monitor);
	argv[n++] = "-mon";
	argv[n++] = "chardev=qt-monitor,mode=control";
	argv[n++] = "-d";
	argv[n++] = "guest_errors";
	argv[n++] = "-D";
	argv[n++] = text("%s", qt_path("guest-errors.log"));	/* qt_path reuses its buffers */
	for (k = 0; k < 2; k++)
		for (i = 0; lists[k] && lists[k][i]; i++) {
			if (n >= sizeof argv / sizeof *argv - 3)
				qt_fatal("too many QEMU arguments");
			has_rtc |= !strcmp(lists[k][i], "-rtc");
			argv[n++] = expand(lists[k][i], far);
		}
	if (!has_rtc) {
		argv[n++] = "-rtc";	/* no wall clock */
		argv[n++] = "base=2026-01-01T00:00:00,clock=vm";
	}
	argv[n] = NULL;
	printf("qemu:");
	for (i = 0; i < n; i++)
		printf(" %s", argv[i]);
	printf("\n");
	fflush(stdout);

	pid = fork();
	if (pid < 0)
		qt_fatal("fork: %s", strerror(errno));
	if (pid == 0) {
		int log = open(qt_path("qemu.log"), O_WRONLY | O_CREAT | O_TRUNC, 0644);
		int null = open("/dev/null", O_RDONLY);

		prctl(PR_SET_PDEATHSIG, SIGKILL);	/* never outlives the test */
		if (BOARD->private_ram)
			setenv("QT_OVERLAY_RAM", text("0x%llx", (unsigned long long)BOARD->ram_base), 1);
		else
			unsetenv("QT_OVERLAY_RAM");
		if (BOARD->private_ram && BOARD->ram_region)
			setenv("QT_OVERLAY_REGION", BOARD->ram_region, 1);
		else
			unsetenv("QT_OVERLAY_REGION");
		dup2(null, 0);
		dup2(log, 1);
		dup2(log, 2);
		execvp(argv[0], (char *const *)argv);
		perror(argv[0]);
		_exit(127);
	}
	close(control);
	close(monitor);
	for (i = 0; i < n_links; i++)
		close(far[i]);

	line = line_of(&qmp, true);		/* the greeting */
	if (strncmp(line, "{\"QMP\"", 6))
		qt_fatal("QMP: %s", line);
	qt_qmp("{\"execute\": \"qmp_capabilities\"}");
	big_target = !strcmp(command("endianness"), "big");
	tap = qt_case->intercept.path ? &qt_case->intercept : &BOARD->intercept;
	if (tap->path && tap->output && !strcmp(tap->output, "unnamed-gpio-out"))
		command("irq_intercept_out %s", tap->path);	/* qtest wants no name for these */
	else if (tap->path && tap->output)
		command("irq_intercept_out %s %s", tap->path, tap->output);
	else if (tap->path)
		command("irq_intercept_in %s", tap->path);
	qt_clock_step(1000000);			/* tick 0 means "unset" to some code */
}

void qt_qemu_stop(void)
{
	int status, i;

	if (pid <= 0)
		return;
	/* A clean exit writes audio headers and flushes images. */
	put(qmp.fd, "{\"execute\": \"quit\"}\n", 20);
	for (i = 0; i < 1000 && waitpid(pid, &status, WNOHANG) == 0; i++)
		poll(NULL, 0, 10);
	if (i == 1000) {
		kill(pid, SIGKILL);
		waitpid(pid, &status, 0);
	}
	pid = 0;
	qt_check(i < 1000 && WIFEXITED(status) && WEXITSTATUS(status) == 0, "QEMU exits cleanly");
}
