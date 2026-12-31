/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The TCO watchdog of the q35 board through udi_itco. The launcher's drive.py
 * reads the registers from outside and counts QEMU's WATCHDOG events. */
#define UDI_VERSION		0x101
#define UDI_X_WDT_VERSION	0x091
#include <udi.h>
#include <udi_x_wdt.h>
#include "group.h"
#include "mk_udi.h"
#include "tcomap.h"

#define MS	5000UL
#define SHORT	2400		/* the shortest timeout: two countdowns of 1.2 s */
#define MAX	1227600
#define RUNNING	(UDI_X_WDT_F_RUNNING | UDI_X_WDT_F_TIME_LEFT)

static mk_pci_dev_t *lpc;
static struct tco_result r;

static int variant(const char *name)
{
	return strlen(name) == strlen(mk_variant()) &&
	       memcmp(name, mk_variant(), strlen(name)) == 0;
}

/* A read-only page whose word at 3410h has the No Reboot bit set: the ROM of
 * a PCI function, made by run.sh. It behaves like a chipset with the strap. */
static mk_u64
strap_window(void)
{
	const mk_pci_dev_t *d = mk_pci_by_id(0x1b36, 0x0005, 0);
	mk_u32 rom = d ? mk_pci_read(d->bdf, 0x30, 4) & ~0x7FFU : 0;

	if (!rom)
		mk_panic("no ROM for the strap variant");
	mk_pci_write(d->bdf, 0x30, 4, rom | 1);
	mk_pci_write(d->bdf, 4, 2, mk_pci_read(d->bdf, 4, 2) | 2);
	return rom;
}

/* The host's part of the driver's contract. The bridge has no BARs, so its two
 * windows take the place of BARs 0 and 1. SeaBIOS has set their addresses. */
static void
setup(void)
{
	mk_pci_dev_t *d = lpc = (mk_pci_dev_t *)mk_pci_by_id(0x8086, 0x2918, 0);

	if (!d)
		mk_panic("no ICH9 LPC bridge");
	d->bar[0].io = 1;
	d->bar[0].base = mk_pci_read(d->bdf, 0x40, 4) & 0xFF80;
	d->bar[0].size = 0x80;
	d->bar[1].base = mk_pci_read(d->bdf, 0xF0, 4) & 0xFFFFC000;
	d->bar[1].size = 0x4000;
	mk_printf("tco: I/O window %lx, chipset window %lx\n", d->bar[0].base, d->bar[1].base);
	if (variant("strap"))
		d->bar[1].base = strap_window();
}

/* ---- helpers ------------------------------------------------------------------- */

static int wait_slot;
static int answered(void) { return tco_done(wait_slot, &r); }

/* One request. 1 if it ends with status want and, unless flags is -1, with
 * these flags and timeout. */
static int
ask(const char *what, unsigned op, unsigned ms, unsigned want, int flags, unsigned timeout)
{
	wait_slot = 0;
	if (tco_start(0, op, ms) != 0 || !mk_wait(answered, MS))
		return mk_fail("tco %s: no answer", what);
	if (r.status != want || (flags >= 0 && (r.flags != (unsigned)flags ||
						r.timeout_ms != timeout)))
		return mk_fail("tco %s(%u): status %x flags %x timeout %u, not %x %x %u", what,
			       ms, r.status, r.flags, r.timeout_ms, want, (unsigned)flags, timeout);
	if (!(r.flags & UDI_X_WDT_F_RUNNING) != !r.left_ms &&
	    !(r.flags & UDI_X_WDT_F_RUNNING))
		return mk_fail("tco %s: %u ms left while stopped", what, r.left_ms);
	return 1;
}
#define ASK(op, ms, want, flags, timeout) ask(#op, UDI_X_WDT_##op, ms, want, flags, timeout)

static mk_u16 port(unsigned offset) { return (mk_u16)(lpc->bar[0].base + offset); }
static mk_u16 status2(void) { return mk_inw(port(0x66)); }

/* The ACPI timer in the same window: 3579545 Hz, 24 bits. It keeps time when
 * a busy host makes the kernel miss timer interrupts. Good for 4.6 s. */
static mk_u32 acpi_time(void) { return mk_inl(port(0x08)); }
static unsigned ms_since(mk_u32 t) { return ((acpi_time() - t) & 0xFFFFFF) / 3580; }

static void
run_for(unsigned ms)
{
	mk_u32 t = acpi_time();

	while (ms_since(t) < ms)
		mk_udi_run(1);
}
static int second_timeout(void) { return status2() & 2; }

/* Wait for the timer to run out twice, then for the host's word on whether
 * QEMU's watchdog fired. since: when the count started. */
static int
expires(const char *what, mk_u32 since)
{
	char reply[8];
	unsigned took;

	if (!mk_wait(second_timeout, MS))
		return mk_fail("tco %s: no second timeout in %lu ms", what, MS);
	took = ms_since(since);
	if (!mk_host("fired", reply, sizeof reply))
		return 0;
	if (reply[0] != 'y')
		return mk_fail("tco %s: the watchdog did not fire", what);
	if (took < 2390 || took > 3500)
		return mk_fail("tco %s: fired after %u ms, not %u", what, took, SHORT);
	return mk_pass("tco %s: the watchdog fired after %u ms", what, took);
}

/* ---- the checks, in order -------------------------------------------------------- */

static int
bind_state(void)
{
	struct tco_info i;

	if (!tco_info(&i))
		return mk_fail("tco: no client bound");
	if (i.caps != 0x1F || i.max_req != 8 || i.min_ms != SHORT || i.max_ms != MAX ||
	    i.step_ms != 1200 || i.timeout_ms != 4800 || i.flags != 0 ||
	    i.boot_status != UDI_X_WDT_BOOT_UNKNOWN)
		return mk_fail("tco bind: caps %x, %u requests, %u..%u step %u, now %u, flags %x, boot %u",
			       i.caps, i.max_req, i.min_ms, i.max_ms, i.step_ms, i.timeout_ms,
			       i.flags, i.boot_status);
	return mk_host("stopped 4", 0, 0) && mk_pass("tco bound, stopped, 2.4 to 1227.6 s");
}

static int
timeouts(void)
{
	static const struct { unsigned ms, got; } t[] = {
		{ 1, SHORT }, { SHORT, SHORT }, { SHORT + 1, 3600 }, { 60000, 60000 },
		{ MAX - 1199, MAX }, { MAX, MAX }, { 3600, 3600 }
	};
	unsigned k;

	for (k = 0; k < sizeof t / sizeof t[0]; k++)
		if (!ASK(SET_TIMEOUT, t[k].ms, UDI_OK, 0, t[k].got))
			return 0;
	return mk_host("stopped 3", 0, 0) && mk_pass("tco timeouts round up to steps of 1.2 s");
}

static int
refusals(void)
{
	return ASK(SET_TIMEOUT, 0, UDI_STAT_NOT_UNDERSTOOD, 0, 3600) &&
	       ASK(SET_TIMEOUT, MAX + 1, UDI_STAT_NOT_UNDERSTOOD, 0, 3600) &&
	       ASK(START, MAX + 1, UDI_STAT_NOT_UNDERSTOOD, 0, 3600) &&
	       ASK(START, 0xFFFFFFFF, UDI_STAT_NOT_UNDERSTOOD, 0, 3600) &&
	       ask("op 6", 6, 0, UDI_STAT_NOT_SUPPORTED, 0, 3600) &&
	       mk_host("stopped 3", 0, 0) &&
	       mk_pass("tco bad timeouts and operations refused");
}

/* The host looks at long timeouts only, so that a slow answer does no harm. */
static int
keepalive(void)
{
	unsigned k, gone, late, alive = 0;
	mk_u32 since;

	if (!ASK(START, 0, UDI_OK, RUNNING, 3600) || !ASK(START, MAX, UDI_OK, RUNNING, MAX) ||
	    !mk_host("running 1023", 0, 0))
		return 0;
	since = acpi_time();
	if (!ASK(START, SHORT, UDI_OK, RUNNING, SHORT))
		return 0;
	/* Half of the pings come in the second countdown. */
	for (k = 0; k < 6; k++) {
		run_for(k < 3 ? 900 : 1500);
		gone = ms_since(since);
		if (!ASK(GET_STATUS, 0, UDI_OK, RUNNING, SHORT))
			return 0;
		/* The counter shows whole ticks of 600 ms. */
		late = ms_since(since) + 610;
		if (r.left_ms > SHORT - gone || r.left_ms + late < SHORT)
			return mk_fail("tco keepalive %u: %u ms left after %u ms", k, r.left_ms, gone);
		alive += gone;
		since = acpi_time();
		if (!ASK(PING, 0, UDI_OK, RUNNING, SHORT))
			return 0;
		if (r.left_ms != 1800 && r.left_ms != SHORT)
			return mk_fail("tco ping %u: %u ms left", k, r.left_ms);
	}
	return ASK(STOP, 0, UDI_OK, 0, SHORT) && mk_host("quiet", 0, 0) &&
	       mk_pass("tco kept alive for %u ms by 6 pings", alive);
}

static int
stop(void)
{
	if (!ASK(START, SHORT, UDI_OK, RUNNING, SHORT) || !ASK(STOP, 0, UDI_OK, 0, SHORT) ||
	    !mk_host("stopped 2", 0, 0) || !ASK(PING, 0, UDI_OK, 0, SHORT))
		return 0;
	run_for(3500);
	return ASK(GET_STATUS, 0, UDI_OK, 0, SHORT) && !second_timeout() ?
	       mk_host("quiet", 0, 0) && mk_pass("tco stopped") :
	       mk_fail("tco ran on after STOP, status %x", status2());
}

static int
expiry(void)
{
	mk_u32 since;

	if (!ASK(START, MAX, UDI_OK, RUNNING, MAX))
		return 0;
	run_for(100);
	since = acpi_time();
	return ASK(SET_TIMEOUT, SHORT, UDI_OK, RUNNING, SHORT) &&
	       expires("expiry", since);
}

static void
forget(void)
{
	mk_outw(port(0x66), 2);
	mk_outw(port(0x66), 4);
}

static int
reset_now(void)
{
	mk_u32 since;

	if (!ASK(STOP, 0, UDI_OK, 0, SHORT) || !ASK(SET_TIMEOUT, MAX, UDI_OK, 0, MAX))
		return 0;
	forget();
	since = acpi_time();
	return ASK(RESET_NOW, 0, UDI_OK, RUNNING, SHORT) && expires("reset now", since) &&
	       ASK(STOP, 0, UDI_OK, 0, SHORT);
}

static int
power(void)
{
	unsigned st;

	forget();
	if (!ASK(START, SHORT, UDI_OK, RUNNING, SHORT))
		return 0;
	if ((st = tco_power(0)) != UDI_OK)
		return mk_fail("tco suspend: status %x", st);
	if (tco_start(0, UDI_X_WDT_GET_STATUS, 0) != 0)
		return mk_fail("tco suspend: request not sent");
	run_for(3500);
	if (tco_done(0, &r) || second_timeout())
		return mk_fail("tco suspend: answered or expired, status %x", status2());
	if (!mk_host("stopped 2", 0, 0) || !mk_host("quiet", 0, 0))
		return 0;
	if ((st = tco_power(1)) != UDI_OK)
		return mk_fail("tco resume: status %x", st);
	wait_slot = 0;
	if (!mk_wait(answered, MS) || r.status != UDI_OK || r.flags != RUNNING ||
	    r.timeout_ms != SHORT || r.left_ms <= 1200 || (mk_inw(port(0x68)) & 0x800) ||
	    mk_inw(port(0x72)) != 2)
		return mk_fail("tco resume: held request: status %x flags %x, %u of %u ms left",
			       r.status, r.flags, r.left_ms, r.timeout_ms);
	return ASK(START, MAX, UDI_OK, RUNNING, MAX) && mk_host("running 1023", 0, 0) &&
	       mk_pass("tco suspended without expiring, resumed with a full count");
}

/* While suspended the driver holds 8 requests. Unbind returns them. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st;
	int k;

	if ((st = tco_power(0)) != UDI_OK)
		return mk_fail("tco second suspend: status %x", st);
	for (k = 0; k < TCO_SLOTS; k++)
		if (tco_start(k, UDI_X_WDT_START, SHORT) != 0)
			return mk_fail("tco unbind: request %d not sent", k);
	mk_udi_run(10);
	for (k = 8; k < TCO_SLOTS; k++)
		if (!tco_done(k, &r) || r.status != UDI_STAT_BUSY)
			return mk_fail("tco request %d: status %x, not busy", k, r.status);
	if (tco_done(0, &r) || !mk_unbind("udi_itco", MS))
		return mk_fail("tco unbind did not finish, or no request was held");
	for (k = 0; k < 8; k++)
		if (!tco_done(k, &r) || r.status != UDI_STAT_TERMINATED)
			return mk_fail("tco unbind: request %d: status %x", k, r.status);
	if (mk_bound("udi_itco") || mk_bound("tcomap") || mk_udi_heap_used() >= heap)
		return mk_fail("tco unbind: %d bound, heap %lu -> %lu", mk_bound("udi_itco"),
			       heap, mk_udi_heap_used());
	return mk_host("stopped 1023", 0, 0) && mk_host("quiet", 0, 0) &&
	       mk_pass("tco unbound, 8 held requests terminated and 2 refused");
}

/* ---- variants ------------------------------------------------------------------------ */

/* The client leaves without stopping the watchdog, which resets the machine.
 * The next boot finds the reason. */
static void
reset(void)
{
	struct tco_info i;

	if (!tco_info(&i)) {
		mk_fail("tco: no client bound");
		return;
	}
	if (i.boot_status == UDI_X_WDT_BOOT_WATCHDOG) {
		(void)(ASK(GET_STATUS, 0, UDI_OK, 0, 6000) &&
		       (r.boot_status == UDI_X_WDT_BOOT_WATCHDOG ||
			mk_fail("tco status: boot reason %u", r.boot_status)) &&
		       (status2() == 0 || mk_fail("tco: status %x not cleared", status2())) &&
		       mk_host("stopped 5", 0, 0) &&
		       mk_pass("tco reports the watchdog as the reason of this boot"));
		return;
	}
	if (!ASK(START, 6000, UDI_OK, RUNNING, 6000))
		return;
	if (!mk_unbind("udi_itco", MS)) {
		mk_fail("tco unbind did not finish");
		return;
	}
	if (!mk_host("reset", 0, 0))
		return;
	mk_udi_run(12000);
	mk_fail("tco: no reset within 12 s of a 6 s timeout");
}

static void
strap(void)
{
	if (!ASK(START, SHORT, UDI_STAT_HW_PROBLEM, 0, SHORT) || !mk_host("halted 2", 0, 0) ||
	    !ASK(RESET_NOW, 0, UDI_STAT_HW_PROBLEM, 0, SHORT) || !mk_host("halted 2", 0, 0))
		return;
	run_for(3500);
	if (second_timeout())
		mk_fail("tco: the timer runs in spite of the strap");
	else if (ASK(SET_TIMEOUT, 3600, UDI_OK, 0, 3600) && ASK(STOP, 0, UDI_OK, 0, 3600) &&
		 mk_host("halted 3", 0, 0) && mk_host("quiet", 0, 0))
		mk_pass("tco START and RESET_NOW fail if No Reboot cannot be cleared");
}

/* One failed bind. The driver must notice before it touches the timer. */
static int
refuses(const char *what, unsigned long *grown)
{
	unsigned long heap = mk_udi_heap_used();
	struct tco_info i;
	unsigned st = tco_reload();

	*grown = mk_udi_heap_used() - heap;
	return (st == UDI_STAT_CANNOT_BIND && !mk_bound("udi_itco") && !mk_bound("tcomap") &&
		!tco_info(&i)) || mk_fail("tco with %s: bind status %x", what, st);
}

static void
rebind(void)
{
	mk_u32 acpi = mk_pci_read(lpc->bdf, 0x44, 1), rcba = mk_pci_read(lpc->bdf, 0xF0, 4);
	mk_u64 pm = lpc->bar[0].base;
	unsigned long grown[6], heap;
	struct tco_info i;
	int k, ok;

	heap = mk_udi_heap_used();
	for (k = 0; k < 2; k++)
		if (tco_reload() != UDI_OK || !tco_info(&i) || i.flags != 0) {
			mk_fail("tco did not bind again");
			return;
		}
	if (mk_udi_heap_used() != heap) {
		mk_fail("tco bound again: heap %lu -> %lu", heap, mk_udi_heap_used());
		return;
	}
	mk_pass("tco unloaded and bound again, twice, with the same heap in use");

	for (k = 0; k < 6; k += 3) {
		mk_pci_write(lpc->bdf, 0x44, 1, acpi & ~0x80U);
		ok = refuses("ACPI I/O off", &grown[k]);
		mk_pci_write(lpc->bdf, 0x44, 1, acpi);
		if (!ok)
			return;
		mk_pci_write(lpc->bdf, 0xF0, 4, rcba & ~1U);
		ok = refuses("RCBA off", &grown[k + 1]);
		mk_pci_write(lpc->bdf, 0xF0, 4, rcba);
		if (!ok)
			return;
		lpc->bar[0].base = 0x2000;		/* nothing decodes this */
		ok = refuses("dead ports", &grown[k + 2]);
		lpc->bar[0].base = pm;
		if (!ok)
			return;
	}
	/* grown[0] is different: there the old driver and its client go. */
	for (k = 1; k < 6; k++)
		if (grown[k] != 0) {
			mk_fail("tco failed bind %d: heap grows by %lu", k, grown[k]);
			return;
		}
	mk_pass("tco driver refuses to bind without its registers, and keeps no memory");

	/* Firmware, or an earlier client, may leave the watchdog running. */
	mk_outw(port(0x72), 1023);
	*(volatile mk_u32 *)((mk_u8 *)mk_mmio_map(lpc->bar[1].base, 0x4000) + 0x3410) &= ~0x20U;
	mk_outw(port(0x68), 0);
	if (tco_reload() != UDI_OK || !tco_info(&i) || i.flags != UDI_X_WDT_F_RUNNING ||
	    i.timeout_ms != MAX)
		mk_fail("tco left running: flags %x, timeout %u", i.flags, i.timeout_ms);
	else if (mk_host("running 1023", 0, 0) && ASK(PING, 0, UDI_OK, RUNNING, MAX) &&
		 ASK(STOP, 0, UDI_OK, 0, MAX) && mk_host("stopped 1023", 0, 0))
		mk_pass("tco bound again, to a running watchdog");
}

/* The board has no TCO timer, only the window it would be in. */
static void
absent(void)
{
	struct tco_info i;

	if (mk_bound("udi_itco") || mk_bound("tcomap") || tco_info(&i))
		mk_fail("tco without a timer: %d bound", mk_bound("udi_itco"));
	else if (mk_inl(port(0x08)) == 0xFFFFFFFF)
		mk_fail("tco without a timer: no ACPI window either");
	else
		mk_pass("tco driver refuses a board without the timer");
}

static void
test(void)
{
	mk_udi_report();
	if (variant("reset"))
		reset();
	else if (variant("strap"))
		strap();
	else if (variant("rebind"))
		rebind();
	else if (variant("absent"))
		absent();
	else
		(void)(bind_state() && timeouts() && refusals() && keepalive() && stop() &&
		       expiry() && reset_now() && power() && unbind());
}

MK_GROUP = { .name = "ich9-tco", .test = test, .setup = setup };
