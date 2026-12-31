/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef RTUSB_BOOT_H
#define RTUSB_BOOT_H
#if defined(RT_LISTEN) && !defined(RT_STATION)
#error RT_LISTEN is the station build without its transmitter
#endif
/* Private serialized bootstrap. Bytes are in USB wire order. */
enum rt_result { RT_FAILED = -1, RT_READY, RT_CONTROL, RT_WAIT };
#if defined(RT_WATCH) && (!defined(RT_STATION) || defined(RT_LISTEN))
#error RT_WATCH is the station build that also logs the state of the chip
#endif
#if defined(RT_LISTEN) || defined(RT_WATCH)
#define RT_COUNTERS 16
#else
#define RT_COUNTERS 6
#endif
struct rt_boot {
	const unsigned char *image;
	unsigned indirect, step, command, original, filter, filter_failed;
#ifdef RT_STATION
	unsigned power, running, selected, batch, count, reg[56], val[56];
	/* What the chip counted on the channel being left. */
	unsigned stat[RT_COUNTERS], stats, scan, prepared;
#endif
#ifdef RT_WATCH
	unsigned looking, looked, chip[3];	/* BBP 66 and 68, RF 7 */
#endif
	unsigned stopband, pass, exact, freq, expected;
	unsigned bbp, sample, attempts;
	unsigned phase, offset, retries, autorun, fuse;
	/* The last step, what it read, and what a check wanted, for the log. */
	unsigned at, part, seen, want, differs;
	unsigned delay_ms, input, request, value, index, length;
	unsigned char eeprom[512], data[512];
};
#ifdef RT_STATION
int rt_station(struct rt_boot *, unsigned, unsigned, unsigned, const unsigned char *);
#endif
#if defined(RT_STATION) && !defined(RT_LISTEN)
int rt_restart(struct rt_boot *);
#endif
#ifdef RT_WATCH
int rt_look(struct rt_boot *);
#endif
int rt_tune(struct rt_boot *, unsigned);
int rt_begin(struct rt_boot *, const unsigned char *, unsigned);
int rt_complete(struct rt_boot *, int ok, unsigned actual);
#endif
