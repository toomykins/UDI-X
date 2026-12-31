/*
 * meta/display/udi_x_display_edid.h -- EDID 1.3 parsing and VESA DMT
 * timings for udi_x_display providers.
 *
 * A header of static functions (C90, no libc): a provider includes it
 * once and gets a private copy, as UDI drivers share no code at run
 * time.  Written from the VESA EDID 1.3 (E-EDID A1) and DMT 1.13
 * standards.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#ifndef _UDI_X_DISPLAY_EDID_H
#define _UDI_X_DISPLAY_EDID_H

#define UDI_X_EDID_LEN	128

/* VESA DMT 1.13 timings (60 Hz) the providers offer without an EDID */
#define UDI_X_DMT_N	9
static const udi_x_display_mode_t udi_x_dmt[UDI_X_DMT_N] = {
	{ 25175, 640, 656, 752, 800, 480, 490, 492, 525,
	  UDI_X_DISPLAY_MODE_NHSYNC | UDI_X_DISPLAY_MODE_NVSYNC,
	  0, 59940, 0, 0, 0 },
	{ 40000, 800, 840, 968, 1056, 600, 601, 605, 628,
	  UDI_X_DISPLAY_MODE_PHSYNC | UDI_X_DISPLAY_MODE_PVSYNC,
	  0, 60317, 0, 0, 0 },
	{ 65000, 1024, 1048, 1184, 1344, 768, 771, 777, 806,
	  UDI_X_DISPLAY_MODE_NHSYNC | UDI_X_DISPLAY_MODE_NVSYNC,
	  0, 60004, 0, 0, 0 },
	{ 74250, 1280, 1390, 1430, 1650, 720, 725, 730, 750,
	  UDI_X_DISPLAY_MODE_PHSYNC | UDI_X_DISPLAY_MODE_PVSYNC,
	  0, 60000, 0, 0, 0 },
	{ 83500, 1280, 1352, 1480, 1680, 800, 803, 809, 831,
	  UDI_X_DISPLAY_MODE_NHSYNC | UDI_X_DISPLAY_MODE_PVSYNC,
	  0, 59810, 0, 0, 0 },
	{ 108000, 1280, 1328, 1440, 1688, 1024, 1025, 1028, 1066,
	  UDI_X_DISPLAY_MODE_PHSYNC | UDI_X_DISPLAY_MODE_PVSYNC,
	  0, 60020, 0, 0, 0 },
	{ 106500, 1440, 1520, 1672, 1904, 900, 903, 909, 934,
	  UDI_X_DISPLAY_MODE_NHSYNC | UDI_X_DISPLAY_MODE_PVSYNC,
	  0, 59887, 0, 0, 0 },
	{ 162000, 1600, 1664, 1856, 2160, 1200, 1201, 1204, 1250,
	  UDI_X_DISPLAY_MODE_PHSYNC | UDI_X_DISPLAY_MODE_PVSYNC,
	  0, 60000, 0, 0, 0 },
	{ 148500, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125,
	  UDI_X_DISPLAY_MODE_PHSYNC | UDI_X_DISPLAY_MODE_PVSYNC,
	  0, 60000, 0, 0, 0 }
};

/* the DMT mode w x h, or NULL */
static const udi_x_display_mode_t *
udi_x_dmt_find(udi_ubit32_t w, udi_ubit32_t h)
{
	int i;

	for (i = 0; i < UDI_X_DMT_N; i++)
		if (udi_x_dmt[i].hdisplay == w && udi_x_dmt[i].vdisplay == h)
			return &udi_x_dmt[i];
	return NULL;
}

/* refresh in mHz (vrefresh_mhz; 59940 for 59.94 Hz), 0 without a clock:
 * clock_khz * 10^6 / (htotal * vtotal), without a 64-bit product */
static udi_ubit32_t
udi_x_mode_vrefresh_mhz(const udi_x_display_mode_t *m)
{
	udi_ubit32_t t = (udi_ubit32_t)m->htotal * m->vtotal, q, r;

	if (t == 0 || m->clock_khz == 0)
		return 0;
	q = m->clock_khz * 1000UL / t;		/* Hz, whole */
	r = m->clock_khz * 1000UL % t;		/* < t */
	/* r * 1000 / t, with r < t < 2^26 for real timings */
	return q * 1000UL + (r * 1000UL + t / 2) / t;
}

/* a timing that makes sense as a modeline */
static int
udi_x_mode_sane(const udi_x_display_mode_t *m)
{
	return m->hdisplay > 0 && m->hdisplay < m->hsync_start &&
	       m->hsync_start < m->hsync_end && m->hsync_end <= m->htotal &&
	       m->vdisplay > 0 && m->vdisplay < m->vsync_start &&
	       m->vsync_start < m->vsync_end && m->vsync_end <= m->vtotal;
}

/* 8-byte header 00 FF FF FF FF FF FF 00 and a zero checksum */
static int
udi_x_edid_valid(const udi_ubit8_t *e)
{
	static const udi_ubit8_t hdr[8] = {
		0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00
	};
	udi_ubit8_t sum = 0;
	int i;

	for (i = 0; i < 8; i++)
		if (e[i] != hdr[i])
			return 0;
	for (i = 0; i < UDI_X_EDID_LEN; i++)
		sum = (udi_ubit8_t)(sum + e[i]);
	return sum == 0;
}

/* one 18-byte detailed timing descriptor; 0 if it is not a timing */
static int
udi_x_edid_dtd(const udi_ubit8_t *d, udi_x_display_mode_t *m,
	       udi_ubit16_t *w_mm, udi_ubit16_t *h_mm)
{
	udi_ubit32_t ha, hb, va, vb, hso, hsw, vso, vsw;

	if (d[0] == 0 && d[1] == 0)
		return 0;		/* a display descriptor */
	if (d[17] & 0x80)
		return 0;		/* interlaced: not offered in v1 */
	ha = d[2] | ((udi_ubit32_t)(d[4] & 0xF0) << 4);
	hb = d[3] | ((udi_ubit32_t)(d[4] & 0x0F) << 8);
	va = d[5] | ((udi_ubit32_t)(d[7] & 0xF0) << 4);
	vb = d[6] | ((udi_ubit32_t)(d[7] & 0x0F) << 8);
	hso = d[8] | ((udi_ubit32_t)(d[11] & 0xC0) << 2);
	hsw = d[9] | ((udi_ubit32_t)(d[11] & 0x30) << 4);
	vso = (d[10] >> 4) | ((udi_ubit32_t)(d[11] & 0x0C) << 2);
	vsw = (d[10] & 0x0F) | ((udi_ubit32_t)(d[11] & 0x03) << 4);
	m->clock_khz = (d[0] | ((udi_ubit32_t)d[1] << 8)) * 10UL;
	m->hdisplay = (udi_ubit16_t)ha;
	m->hsync_start = (udi_ubit16_t)(ha + hso);
	m->hsync_end = (udi_ubit16_t)(ha + hso + hsw);
	m->htotal = (udi_ubit16_t)(ha + hb);
	m->vdisplay = (udi_ubit16_t)va;
	m->vsync_start = (udi_ubit16_t)(va + vso);
	m->vsync_end = (udi_ubit16_t)(va + vso + vsw);
	m->vtotal = (udi_ubit16_t)(va + vb);
	m->flags = 0;
	if ((d[17] & 0x18) == 0x18) {	/* digital separate sync */
		m->flags |= (d[17] & 0x02) ? UDI_X_DISPLAY_MODE_PHSYNC :
			    UDI_X_DISPLAY_MODE_NHSYNC;
		m->flags |= (d[17] & 0x04) ? UDI_X_DISPLAY_MODE_PVSYNC :
			    UDI_X_DISPLAY_MODE_NVSYNC;
	} else
		m->flags |= UDI_X_DISPLAY_MODE_NHSYNC |
			    UDI_X_DISPLAY_MODE_NVSYNC;
	m->hskew = 0;
	m->vrefresh_mhz = udi_x_mode_vrefresh_mhz(m);
	m->vic = 0;
	m->aspect = UDI_X_DISPLAY_ASPECT_NONE;
	m->reserved = 0;
	if (w_mm != NULL && *w_mm == 0) {
		*w_mm = (udi_ubit16_t)(d[12] | ((d[14] & 0xF0) << 4));
		*h_mm = (udi_ubit16_t)(d[13] | ((d[14] & 0x0F) << 8));
	}
	return udi_x_mode_sane(m);
}

static int
udi_x_mode_add(udi_x_display_mode_t *out, int n, int max,
	       const udi_x_display_mode_t *m)
{
	int i;

	if (n >= max)
		return n;
	for (i = 0; i < n; i++)
		if (out[i].hdisplay == m->hdisplay &&
		    out[i].vdisplay == m->vdisplay &&
		    (out[i].vrefresh_mhz + 500) / 1000 ==
		    (m->vrefresh_mhz + 500) / 1000)
			return n;
	out[n] = *m;
	return n + 1;
}

/*
 * The modes of a valid base EDID block: its detailed timings (the first
 * is the preferred mode: EDID 1.3 requires it), then the established and
 * standard 60 Hz timings that are DMT modes.  Physical size in mm from
 * the first DTD, else from bytes 21/22 (cm).  Returns the count.
 */
static int
udi_x_edid_modes(const udi_ubit8_t *e, udi_x_display_mode_t *out, int max,
		 udi_ubit16_t *w_mm, udi_ubit16_t *h_mm)
{
	udi_x_display_mode_t m;
	const udi_x_display_mode_t *d;
	int i, n = 0, first = 1;
	udi_ubit32_t w, h;
	udi_ubit8_t a;

	*w_mm = *h_mm = 0;
	for (i = 0; i < 4; i++) {
		if (!udi_x_edid_dtd(e + 54 + 18 * i, &m, w_mm, h_mm))
			continue;
		if (first)
			m.flags |= UDI_X_DISPLAY_MODE_PREFERRED;
		first = 0;
		n = udi_x_mode_add(out, n, max, &m);
	}
	if (*w_mm == 0) {
		*w_mm = (udi_ubit16_t)(e[21] * 10);
		*h_mm = (udi_ubit16_t)(e[22] * 10);
	}
	/* established timings I/II: 640x480@60, 800x600@60, 1024x768@60 */
	if (e[35] & 0x20)
		n = udi_x_mode_add(out, n, max, &udi_x_dmt[0]);
	if (e[35] & 0x01)
		n = udi_x_mode_add(out, n, max, &udi_x_dmt[1]);
	if (e[36] & 0x08)
		n = udi_x_mode_add(out, n, max, &udi_x_dmt[2]);
	/* standard timings at 60 Hz */
	for (i = 0; i < 8; i++) {
		a = e[38 + 2 * i];
		if (a <= 1 || (e[39 + 2 * i] & 0x3F) != 0)
			continue;	/* unused, or not 60 Hz */
		w = (a + 31UL) * 8;
		switch (e[39 + 2 * i] >> 6) {
		case 0:	h = w * 10 / 16; break;
		case 1:	h = w * 3 / 4; break;
		case 2:	h = w * 4 / 5; break;
		default: h = w * 9 / 16; break;
		}
		d = udi_x_dmt_find(w, h);
		if (d != NULL)
			n = udi_x_mode_add(out, n, max, d);
	}
	return n;
}

#endif /* _UDI_X_DISPLAY_EDID_H */
