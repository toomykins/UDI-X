/* SPDX-License-Identifier: BSD-3-Clause */
static unsigned leap(unsigned y)
{
	return y % 4 == 0 && (y % 100 != 0 || y % 400 == 0);
}

static void calendar(udi_x_rtc_time_t *t, udi_ubit32_t sec, unsigned ms)
{
	static const unsigned char lengths[] = {31,28,31,30,31,30,31,31,30,31,30,31};
	unsigned days = sec / 86400UL, y = 1970, m = 0, span;
	t->wday = (days + 4) % 7;
	t->hour = sec / 3600 % 24;
	t->min = sec / 60 % 60;
	t->sec = sec % 60;
	t->msec = ms;
	while (days >= (span = 365 + leap(y))) {
		days -= span;
		++y;
	}
	while (days >= (span = lengths[m] + (m == 1 && leap(y)))) {
		days -= span;
		++m;
	}
	t->year = y;
	t->month = m + 1;
	t->day = days + 1;
}
