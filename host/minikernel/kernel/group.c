/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Drop-in test groups. run-qemu.sh names the group for this boot in a QEMU
 * fw_cfg file. Without one the boot belongs to the older groups, which are
 * recognised by their devices. */
#include <stdarg.h>
#include "group.h"
#include "mk_udi.h"

#define PREFIX		"opt/org.udi-x/"
#define NAME_MAX	55		/* of a fw_cfg file */
#define HOST_TIMEOUT	30000		/* ms */

/* Every group's MK_GROUP goes in this section. The linker defines its bounds.
 * The empty entry makes sure that it exists. */
extern const mk_group_t __start_mk_groups[], __stop_mk_groups[];
static const mk_group_t none
	__attribute__((section("mk_groups"), used, aligned(8))) = { 0 };

static const mk_group_t *group;
static char variant[32];
static int passes, fails;

/* ---- fw_cfg --------------------------------------------------------------
 * QEMU docs/specs/fw_cfg: select an item, then read it as a byte stream.
 * Item 0 is a signature and item 0x19 the big-endian file directory. */

static void
fw_select(unsigned item)
{
#ifdef MK_VIRT
	mk_io_fence();
	REG16(VIRT_FW_CFG + 8) = (mk_u16)(item >> 8 | item << 8);	/* big-endian */
	mk_io_fence();
#else
	mk_outw(0x510, (mk_u16)item);
#endif
}

static mk_u8
fw_byte(void)
{
#ifdef MK_VIRT
	mk_u8 v = REG8(VIRT_FW_CFG);

	mk_io_fence();
	return v;
#else
	return mk_inb(0x511);
#endif
}

static mk_u32
fw_be(int bytes)
{
	mk_u32 v = 0;

	while (bytes--)
		v = v << 8 | fw_byte();
	return v;
}

static int
same(const char *a, const char *b)
{
	unsigned long n = strlen(a);

	return n == strlen(b) && memcmp(a, b, n) == 0;
}

int
mk_option(const char *name, char *buf, unsigned long size)
{
	char file[NAME_MAX + 1];
	mk_u32 count, len;
	unsigned item, i;

	if (size)
		buf[0] = 0;
	if (mk_standalone)		/* no fw_cfg on a real PC: ask no port */
		return mk_boot_word(name, buf, size);
	fw_select(0);
	if (fw_be(4) != 0x51454D55)	/* "QEMU" */
		return -1;
	fw_select(0x19);
	for (count = fw_be(4); count; count--) {
		len = fw_be(4);
		item = fw_be(2);
		(void)fw_be(2);
		for (i = 0; i < sizeof file; i++)
			file[i] = (char)fw_byte();
		file[NAME_MAX] = 0;
		if (memcmp(file, PREFIX, sizeof PREFIX - 1) != 0 ||
		    !same(file + sizeof PREFIX - 1, name))
			continue;
		fw_select(item);
		for (i = 0; size && i < len && i < size - 1; i++)
			buf[i] = (char)fw_byte();
		if (size)
			buf[i] = 0;
		return (int)len;
	}
	return -1;
}

/* ---- selection ------------------------------------------------------------ */

const mk_group_t *mk_group(void) { return group; }
const char *mk_variant(void) { return variant; }

void
mk_group_init(void)
{
	const mk_group_t *g;
	const mk_isa_dev_t *isa;
	char name[32];

	if (mk_option("group", name, sizeof name) < 0)
		return;
	(void)mk_option("variant", variant, sizeof variant);
	for (g = __start_mk_groups; g < __stop_mk_groups; g++)
		if (g->name && same(g->name, name))
			group = g;
	if (!group)
		mk_panic("group %s is not in this kernel", name);
	mk_printf("mk: group %s%s%s\n", name, variant[0] ? ", variant " : "", variant);
#ifndef MK_VIRT
	if (group->compatible)
		mk_panic("group %s: this machine has no device tree", name);
#endif
	for (isa = group->isa; isa && isa->vendor; isa++)
#ifdef __x86_64__
		mk_isa_add(isa);
#else
		mk_panic("group %s: this machine has no ISA devices", name);
#endif
	if (group->setup)
		group->setup();
}

int
mk_group_run(void)
{
	group->test();
	mk_printf("MK GROUP RESULT: %d passed, %d failed\n", passes, fails);
	return fails;
}

int
mk_word_in(const char *word, const char *list)
{
	unsigned long n = strlen(word);

	while (list && *list) {
		if (memcmp(list, word, n) == 0 && (list[n] == ' ' || !list[n]))
			return 1;
		while (*list && *list != ' ')
			list++;
		while (*list == ' ')
			list++;
	}
	return 0;
}

/* ---- for the tests ---------------------------------------------------------- */

static void
verdict(const char *word, const char *fmt, va_list ap)
{
	char text[256];

	mk_vsnprintf(text, sizeof text, fmt, ap);
	mk_printf("%s: %s\n", word, text);
}

int
mk_pass(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	verdict("PASS", fmt, ap);
	va_end(ap);
	passes++;
	return 1;
}

int
mk_fail(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	verdict("FAIL", fmt, ap);
	va_end(ap);
	fails++;
	return 0;
}

int
mk_host(const char *request, char *reply, unsigned long size)
{
	mk_u64 end = mk_ticks + HOST_TIMEOUT;
	unsigned long n = 0;
	int c;

	while (mk_getc() >= 0)		/* a late answer to an earlier request */
		;
	mk_printf("HOST: %s\n", request);
	while (mk_ticks < end) {
		while ((c = mk_getc()) >= 0 && c != '\n')
			if (n + 1 < size)
				reply[n++] = (char)c;
		if (c == '\n') {
			if (size)
				reply[n] = 0;
			return 1;
		}
		mk_udi_run(1);
	}
	return mk_fail("the host did not answer \"%s\"", request);
}

void
mk_tell(const char *request)
{
	mk_printf("HOST: %s\n", request);
}

const mk_pci_dev_t *
mk_pci_by_id(unsigned vendor, unsigned device, int n)
{
	const mk_pci_dev_t *p;
	int i;

	for (i = 0; (p = mk_pci_dev(i)) != 0; i++)
		if (p->vendor == vendor && p->device == device && n-- == 0)
			return p;
	return 0;
}

int
mk_wait(int (*ready)(void), unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	int r;

	while (!(r = ready()) && mk_ticks < end)
		if (!mk_udi_poll())
			mk_idle();
	return r;
}

int
mk_unbind(const char *driver, unsigned long ms)
{
	return mk_unbind_start(driver) && mk_wait(mk_unbind_done, ms);
}

void
mk_idle_poll(void)
{
#ifdef __aarch64__
	mk_arm64_poll_idle = 1;
#endif
}

mk_u8
mk_pattern(mk_u32 seed, mk_u32 i)
{
	i = (i + seed * 0x9E3779B9U) * 2654435761U;
	i ^= i >> 15;
	return (mk_u8)(i * 2246822507U >> 24);
}
