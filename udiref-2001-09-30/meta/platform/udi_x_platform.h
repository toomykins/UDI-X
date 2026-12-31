/*
 * meta/platform/udi_x_platform.h -- the UDI platform bus binding,
 * DRAFT 0.91 (UDI_X_PLATFORM_VERSION_CURRENT 0x091) - not stable; see
 * META_CATALOGUE.md Part 1.
 *
 * The "platform" bus is how a UDI driver is bound to a device that is
 * described by firmware tables instead of being found by probing a
 * self-describing bus: a flattened device tree (ARM and RISC-V boards,
 * QEMU `virt') or ACPI (_HID/_CRS, MMIO devices on ARM servers and
 * x86).  The parent of such a driver is an ordinary udi_bridge provider
 * (udi_bus_bind_req, udi_pio_map, udi_intr_attach_req work unchanged);
 * this header defines only what the bridge metalanguage leaves to each
 * bus binding:
 *
 *   1. the enumeration attributes the platform bus gives each child,
 *      which `device' lines in udiprops.txt match (section A);
 *   2. what a register set index and an interrupt index mean (B);
 *   3. a DRAFT resource-request metalanguage for clocks, resets,
 *      regulators, pin states, GPIOs and PHYs (C) -- declared here for
 *      review, NOT implemented yet.
 *
 * What it is (META_CATALOGUE.md): sections A and B are a bus binding,
 * an attribute convention over udi_bridge like UDI 1.01's udi_pci.h:
 * there is no metalanguage library and no udiprops `provides'; drivers
 * `require' udi_bridge and match `bus_type string platform'.  Section C
 * is a channel metalanguage (udi_x_platform, ops index from a driver's
 * udiprops) that is specified here but not implemented: it has no
 * library yet, so its cbs are under #ifdef UDI_X_PLATFORM_DRAFT_CB.
 * Like udi_pci.h, the header needs its user to say which version it is
 * written for: #define UDI_X_PLATFORM_VERSION 0x091 before including it.
 *
 * Changes in 0.91: the version is the user's (it was defined here); the
 * common block; section C follows META_CATALOGUE.md Part 1 (a bind cb
 * with the bind header, the outcome as res_ack's status parameter
 * instead of a cb field, the name as bytes, a flat layout, ownership,
 * return/replay and power rules).
 *
 * Wire format: every value here is a UDI enumeration attribute
 * (udi_instance_attr_list_t: name[32], value[64], length, type), a
 * fixed-size record with no pointers, so a platform node can cross a
 * process boundary as-is (META_CATALOGUE.md 1.11).  Section C's control
 * block is likewise fixed-size and pointer-free.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef UDI_X_PLATFORM_H
#define UDI_X_PLATFORM_H

/* ---- BEGIN udi_x_common 0.91 ---- */
#ifndef _UDI_X_COMMON_BLOCK
#define _UDI_X_COMMON_BLOCK	0x091
/*
 * udi_x_* common block 0.91 (META_CATALOGUE.md Part 1).
 * Versions: a draft is 0x09m; a draft header accepts exactly its own
 * UDI_X_<NAME>_VERSION_CURRENT (no promise between draft minors); any
 * visible/marshal layout or op change bumps the minor.
 * Status: UDI_OK; TERMINATED = completed by unbind/channel close;
 * ABORTED = explicit cancel; NOT_RESPONDING = device gone (and every
 * later request); TIMEOUT = one transaction timed out; BUSY = only when
 * the client exceeds max_req; NOT_SUPPORTED = unknown op/sub-op or
 * capability absent; NOT_UNDERSTOOD = malformed request.
 * Every ack/res-carrying status takes it as its udi_status_t parameter.
 */

/*
 * Bind header: the first fields of the visible part of every udi_x_*
 * bind cb, spelled out in each meta's cb (not nested: env/common sizes
 * nested layouts wrongly).  Layout: UDI_X_BIND_HDR_LAYOUT.
 *   meta_version	req: client's version; ack: provider's (0x09m)
 *   max_req		ack: requests the provider accepts outstanding at
 *			once on this channel (it never answers BUSY below
 *			that); 0 = no stated limit
 *   n_ind		ack: indication cbs the provider will have
 *			outstanding at most (provider-owned events)
 *   instance_flags	ack: UDI_X_INST_*
 */
#define UDI_X_BIND_HDR_LAYOUT \
	UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT32_T

#define UDI_X_INST_WAKE_CAPABLE	0x0001	/* SET_WAKE can arm a wake source */
#define UDI_X_INST_REMOVABLE	0x0002	/* may report GONE (hot-unplug) */
#define UDI_X_INST_SHARED_HW	0x0004	/* firmware/SMM also drives it */
#define UDI_X_INST_SUSPEND_LATE	0x0008	/* suspend after / resume before
					   the other devices */

/*
 * Buffer preserve forms (META_CATALOGUE.md 1.7).  The preserve triple
 * after UDI_DL_BUF is (offset, mask, match): the buffer travels when
 * (visible[offset] & mask) == match; mask 0 means "always".  A buffer
 * that must never travel in an op (a consumed OUT buffer in its ack, an
 * empty IN buffer in its req) uses UDI_X_DL_BUF_NEVER, a test that can
 * never match.  Direction-dependent buffers use the meta's own flag.
 */
#define UDI_X_DL_BUF_ALWAYS	UDI_DL_BUF, 0, 0, 0
#define UDI_X_DL_BUF_NEVER	UDI_DL_BUF, 0, 0x01, 0x02

/*
 * Time.  Monotonic time since an env-defined epoch shared by every
 * process of one machine (META_CATALOGUE.md 1.6).  Layout:
 * UDI_X_MONO_LAYOUT.  Wall-clock (calendar) time is always UTC.
 *
 * udi_x_mono_now (Q2; an env addition outside UDI 1.01) fills *t with
 * the current instant: never backwards, not counting system suspend,
 * at least 1 us resolution.  Any region, interrupt preprocessing
 * included; never blocks or allocates.  {0, 0} still means "unknown"
 * (an env without the clock, a provider with nothing to stamp), and
 * clients must accept it.
 */
typedef struct {
	udi_ubit32_t	sec;
	udi_ubit32_t	nsec;		/* 0..999999999 */
} udi_x_mono_t;
#define UDI_X_MONO_LAYOUT	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T
void udi_x_mono_now(udi_x_mono_t *t);

/*
 * Mapped-region handle (META_CATALOGUE.md 1.7): a ubit32 the env will
 * translate across processes like a channel.  Until the env supports it
 * (open question Q3) it travels as UDI_DL_UBIT32_T and must be 0.
 */
typedef udi_ubit32_t udi_x_region_t;
#define UDI_X_REGION_NONE	0

/*
 * Return and replay table (META_CATALOGUE.md 1.9).  One row per op
 * that hands a cb to the peer; plain data next to udi_meta_info in each
 * meta's .c, named udi_x_<meta>_ret_tbl[] and ended by a row with
 * ops_num 0.  Not on the wire.
 *   ops_num, op_idx	the op (ops vector number and index in it)
 *   ret_ops_num,	the op that returns this cb to the sender; 0, 0 if
 *   ret_idx		the cb is not returned (an ack or res itself)
 *   synth		UDI_X_SYNTH_*: what the env passes when it must
 *			synthesize the return op for a dead peer
 *   replay		UDI_X_REPLAY_*: whether the client env's shadow log
 *			replays this op into a restarted provider
 *   key_off		REPLAY_BY_KEY: byte offset, in the visible part, of
 *			the ubit8 sub-op code that keys "last value"
 *   n_keys, keys	REPLAY_BY_KEY: the state-setting sub-op codes
 *   groups		REPLAY_BY_KEY: NULL (each key is its own state), or
 *			n_keys group ids: keys with the same id set the same
 *			state, so only the last of them is replayed (rtc
 *			SET_ALARM / ALARM_OFF)
 *   inst_off, inst_len	0 bytes, or up to 8 bytes of the visible part that
 *			name the object the op sets (a station slot, a
 *			connector, a clock index): "last value" is then kept
 *			per (key, instance)
 * Rows written with the first nine fields only get no groups and no
 * instance (zero-initialised).
 */
#define UDI_X_SYNTH_NONE	0	/* return op has no status argument */
#define UDI_X_SYNTH_STATUS	1	/* status arg = UDI_STAT_TERMINATED */

#define UDI_X_REPLAY_NEVER	0	/* not state-setting, or unsafe */
#define UDI_X_REPLAY_LAST	1	/* replay the last value of this op */
#define UDI_X_REPLAY_BY_KEY	2	/* last value per listed sub-op code */

typedef struct {
	udi_index_t		ops_num;
	udi_index_t		op_idx;
	udi_index_t		ret_ops_num;
	udi_index_t		ret_idx;
	udi_ubit8_t		synth;
	udi_ubit8_t		replay;
	udi_ubit16_t		key_off;
	udi_ubit8_t		n_keys;
	const udi_ubit8_t	*keys;
	const udi_ubit8_t	*groups;
	udi_ubit16_t		inst_off;
	udi_ubit8_t		inst_len;
} udi_x_ret_entry_t;

#endif /* _UDI_X_COMMON_BLOCK */
/* ---- END udi_x_common ---- */

#ifndef UDI_X_PLATFORM_VERSION
#error "UDI_X_PLATFORM_VERSION must be defined."
#endif
#define UDI_X_PLATFORM_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_PLATFORM_VERSION != UDI_X_PLATFORM_VERSION_CURRENT
#error "Unsupported UDI_X_PLATFORM_VERSION: this draft header is UDI_X_PLATFORM_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

/* ======================================================================
 * A. Enumeration attributes
 *
 * Names are at most 31 characters, values at most 64 bytes
 * (UDI_MAX_ATTR_NAMELEN, UDI_MAX_ATTR_SIZE).  "%u" is a decimal index.
 * An attribute that does not apply is absent, not zero.
 * ====================================================================== */

/* STRING "platform": the udi_x_platform binding (UDI 1.01's "system"
 * binding, udi_sysbus.h, used absolute addresses as register offsets;
 * this one does not, see B) */
#define UDI_X_PLAT_BUS_TYPE		"platform"

/* STRING "dt" or "acpi": which firmware table described the node */
#define UDI_X_PLAT_A_FIRMWARE		"plat_firmware"

/*
 * Identity.  `compatible' is the node's most specific identifier: the
 * first DT `compatible' string, or for ACPI the _HID (or, for _HID
 * PRP0001, the first _DSD "compatible").  `compatible1' ...
 * `compatible7' are the rest, in the node's order (most specific first).
 * A string longer than 63 bytes is left out and counted in
 * plat_ncompatible only.  A `device' line names just `compatible'; an
 * environment matching it also tries compatible1..7 and prefers the
 * earliest position.
 */
#define UDI_X_PLAT_A_COMPATIBLE		"compatible"
#define UDI_X_PLAT_A_COMPATIBLE_N	"compatible%u"	/* 1..7 */
#define UDI_X_PLAT_MAX_COMPATIBLE	8
#define UDI_X_PLAT_A_NCOMPATIBLE	"plat_ncompatible"	/* UBIT32 */
/* ACPI only (STRING): the _HID, first _CID, and _UID as read */
#define UDI_X_PLAT_A_ACPI_HID		"acpi_hid"
#define UDI_X_PLAT_A_ACPI_CID		"acpi_cid"
#define UDI_X_PLAT_A_ACPI_UID		"acpi_uid"

/* UDI generic attributes (core spec 1.01, 15.x), as for PCI: */
/* identifier: = compatible.  address_locator: the unit address
 * ("10000000" of serial@10000000; ACPI: the _UID).  physical_locator:
 * the node path, truncated to 63 bytes. */

/*
 * Register sets.  plat_nreg is how many `reg' entries (DT) or memory
 * descriptors in _CRS order (ACPI) the node has; register set N of
 * udi_pio_map IS entry N, offsets relative to its start and bounded by
 * its size.  plat_reg%u_base is informational (a CPU physical address,
 * 8 bytes little-endian, ARRAY8); drivers never need it, and an
 * environment that hides physical addresses may omit it.
 */
#define UDI_X_PLAT_A_NREG		"plat_nreg"		/* UBIT32 */
#define UDI_X_PLAT_A_REG_SIZE		"plat_reg%u_size"	/* UBIT32 */
#define UDI_X_PLAT_A_REG_BASE		"plat_reg%u_base"	/* ARRAY8[8] */
#define UDI_X_PLAT_MAX_REG		6	/* entries described */

/* ACPI I/O port descriptors (x86 only): register set
 * UDI_X_PLAT_IO_REGSET(n) is the nth one */
#define UDI_X_PLAT_IO_REGSET(n)		(16 + (n))
#define UDI_X_PLAT_A_NIO		"plat_nio"		/* UBIT32 */

/*
 * Interrupts.  plat_nirq is how many `interrupts' /
 * `interrupts-extended' entries (DT) or Interrupt/GpioInt descriptors
 * (ACPI) the node has; interrupt_idx N of udi_intr_attach_req IS entry
 * N.  The controller, specifier cells, trigger type and polarity are
 * the bus's business: the driver never sees them.
 */
#define UDI_X_PLAT_A_NIRQ		"plat_nirq"		/* UBIT32 */

/* Register access conventions (DT properties of the same name;
 * ACPI: _DSD properties of the same name) */
#define UDI_X_PLAT_A_REG_SHIFT		"plat_reg_shift"	/* UBIT32 */
#define UDI_X_PLAT_A_REG_IO_WIDTH	"plat_reg_io_width"	/* UBIT32 */
/* BOOLEAN TRUE: registers are big-endian (DT "big-endian"); absent or
 * FALSE: little-endian.  DT "native-endian" is resolved by the bus to
 * TRUE or FALSE for the CPU it runs on. */
#define UDI_X_PLAT_A_BIG_ENDIAN		"plat_big_endian"

/* UBIT32 Hz: the device's functional clock, from `clock-frequency', or
 * the rate of its first `clocks' entry as the bus knows it (fixed-clock
 * nodes; a clock driver's current rate) */
#define UDI_X_PLAT_A_CLOCK_FREQUENCY	"plat_clock_frequency"

/* BOOLEAN: device DMA is cache-coherent.  Always present: the bus
 * decides from `dma-coherent' / `dma-noncoherent' on the node or its
 * buses and the architecture's default (ARM: not coherent; RISC-V:
 * coherent), ACPI: _CCA.  Drivers do not branch on it (udi_dma_sync is
 * always required); it tells the environment
 * and the reader. */
#define UDI_X_PLAT_A_DMA_COHERENT	"plat_dma_coherent"

/* UBIT32: how many entries of each resource list the node has (section
 * C addresses them by index or by name) */
#define UDI_X_PLAT_A_NCLOCKS		"plat_nclocks"
#define UDI_X_PLAT_A_NRESETS		"plat_nresets"
#define UDI_X_PLAT_A_NPHYS		"plat_nphys"
/* BOOLEAN TRUE: the bus enabled every clock, deasserted every reset,
 * switched on every *-supply and applied pinctrl state "default"
 * before enumerating the node.  Always TRUE in this draft. */
#define UDI_X_PLAT_A_RES_READY		"plat_resources_ready"

/* the most attributes a platform child carries (enumeration attribute
 * list length of a platform bus) */
#define UDI_X_PLAT_MAX_ATTRS		48

/* ======================================================================
 * B. Register sets and interrupts: see A.  In short:
 *    udi_pio_map(..., regset_idx = N, offset, length, ...)  -> reg[N]
 *    udi_intr_attach_req(interrupt_idx = N)                 -> irq[N]
 * There is no configuration space: UDI_PCI_CONFIG_SPACE is refused.
 * Drivers get register layout quirks (reg-shift, reg-io-width,
 * endianness) from A and build their PIO trans lists for them; the
 * environment does not rewrite accesses.
 * ====================================================================== */

/* ======================================================================
 * C. DRAFT (not implemented): udi_x_platform resource requests
 *
 * The original host uses one service per controller instead
 * (meta/clk/udi_x_clk.h, meta/reset/udi_x_reset.h);
 * this request would at most be a facade forwarding to those services.
 *
 * A child may bind a second, optional channel to its platform parent
 * (meta "udi_x_platform", ops index from its udiprops) and send
 * udi_x_plat_res_req; the parent answers udi_x_plat_res_ack.  The
 * parent is the platform bus; who actually owns the clock controller,
 * reset controller, PMIC, pin controller or PHY (the OS kernel, a
 * firmware interface such as SCMI or the Raspberry Pi mailbox, or a UDI
 * provider driver bound elsewhere) is hidden behind it.  A resource is
 * named the way the node names it: by index in its list, or by the
 * matching `*-names' string (name[0] != 0 takes precedence).
 * ====================================================================== */

#define UDI_X_PLAT_RES_CLOCK		1	/* clocks / clock-names */
#define UDI_X_PLAT_RES_RESET		2	/* resets / reset-names */
#define UDI_X_PLAT_RES_SUPPLY		3	/* <name>-supply */
#define UDI_X_PLAT_RES_PINCTRL		4	/* pinctrl-N / pinctrl-names */
#define UDI_X_PLAT_RES_GPIO		5	/* <name>-gpios */
#define UDI_X_PLAT_RES_PHY		6	/* phys / phy-names */

#define UDI_X_PLAT_OP_ENABLE		1	/* clock, supply, phy power on */
#define UDI_X_PLAT_OP_DISABLE		2
#define UDI_X_PLAT_OP_SET_RATE		3	/* clock: value = Hz */
#define UDI_X_PLAT_OP_GET_RATE		4	/* clock: -> value */
#define UDI_X_PLAT_OP_ASSERT		5	/* reset */
#define UDI_X_PLAT_OP_DEASSERT		6
#define UDI_X_PLAT_OP_SET_VOLTAGE	7	/* supply: value = microvolts */
#define UDI_X_PLAT_OP_SELECT_STATE	8	/* pinctrl: name = state */
#define UDI_X_PLAT_OP_GPIO_SET		9	/* value = 0/1 (logical) */
#define UDI_X_PLAT_OP_GPIO_GET		10	/* -> value */
#define UDI_X_PLAT_OP_PHY_INIT		11	/* phy: value = mode */
#define UDI_X_PLAT_OP_PHY_EXIT		12

#define UDI_X_PLAT_RES_NAMELEN		16

/*
 * Ownership (META_CATALOGUE.md 1.10):
 *   op           cb allocated by   returned by
 *   bind_req     child (bind cb)   bind_ack (status)
 *   unbind_req   child (bind cb)   unbind_ack
 *   res_req      child (res cb)    res_ack (status); one outstanding at
 *                                  a time unless bind_ack's max_req says
 *                                  more
 * No buffers, no indications (n_ind 0): a resource never changes by
 * itself.  Outcome: res_ack's status parameter: UDI_OK; NOT_SUPPORTED
 * (unknown res_type or op, or an op the resource cannot do);
 * NOT_UNDERSTOOD (no such index or name; a value out of range);
 * HW_PROBLEM, TIMEOUT (the owner failed); TERMINATED (unbind, dead
 * peer).  The parent holds what the child set until the child's unbind,
 * then returns the node to its tier-1 default state.
 *
 * Return and replay (META_CATALOGUE.md 1.9; for the library to come):
 *   bind_req -> bind_ack, SYNTH_STATUS, NEVER
 *   unbind_req -> unbind_ack, SYNTH_NONE, NEVER
 *   res_req -> res_ack, SYNTH_STATUS, REPLAY_BY_KEY: key = `op' (offset
 *     1 of the res cb), keys ENABLE, DISABLE, SET_RATE, ASSERT,
 *     DEASSERT, SET_VOLTAGE, SELECT_STATE, GPIO_SET, PHY_INIT, PHY_EXIT.
 *     (Open: "last value per op" is too coarse when a driver sets two
 *     clocks; the key should be (res_type, op, index/name).)
 *
 * Power (META_CATALOGUE.md 1.8): system suspend is udi_devmgmt_req,
 * children first.  After a child has acked SUSPEND, the parent may turn
 * the node's resources off; before RESUME reaches the child it restores
 * the tier-1 default state.  Tier-2 state does not survive: the child
 * sends its state-setting res_reqs again on RESUME (the bus has no
 * indication to say STATE_LOST, so it is always assumed).
 *
 * Gone: platform devices are not hot-unplugged (instance_flags has no
 * REMOVABLE); a device-tree overlay removal is an ordinary unbind.
 * Time: no events, nothing to stamp.
 * Internationalisation: `name' is a device-tree identifier (bytes,
 * ASCII by the DT spec), never user-visible text.
 */
#define UDI_X_PLATFORM_OPS_NUM		1	/* parent (provider) */
#define UDI_X_PLATFORM_CHILD_OPS_NUM	2
#define UDI_X_PLAT_BIND_CB_NUM		1
#define UDI_X_PLAT_RES_CB_NUM		2

#ifdef UDI_X_PLATFORM_DRAFT_CB
/* bind cb; layout { UDI_X_BIND_HDR_LAYOUT, UDI_DL_END } */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	meta_version;	/* req: child's; ack: parent's */
	udi_ubit8_t	max_req;	/* ack: res_reqs outstanding, >= 1 */
	udi_ubit8_t	n_ind;		/* ack: 0 */
	udi_ubit32_t	instance_flags;	/* ack: 0 */
} udi_x_plat_bind_cb_t;

/*
 * The resource request cb: no pointers, fixed size.  Layout (flat,
 * META_CATALOGUE.md 1.11):
 *   { UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T,
 *     UDI_DL_UBIT8_T x 16, UDI_DL_UBIT32_T, UDI_DL_END }
 * for both res_req and res_ack.
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	res_type;	/* UDI_X_PLAT_RES_* */
	udi_ubit8_t	op;		/* UDI_X_PLAT_OP_*; offset 1 */
	udi_ubit16_t	index;		/* in the node's list (name[0] == 0) */
	udi_ubit8_t	name[UDI_X_PLAT_RES_NAMELEN];	/* or by its
					   `*-names' string, NUL-padded */
	udi_ubit32_t	value;		/* req: Hz, uV, 0/1, mode;
					   ack: the value now in effect */
} udi_x_plat_res_cb_t;

typedef void udi_x_plat_bind_req_op_t(udi_x_plat_bind_cb_t *cb);
typedef void udi_x_plat_bind_ack_op_t(udi_x_plat_bind_cb_t *cb,
				      udi_status_t status);
typedef void udi_x_plat_unbind_req_op_t(udi_x_plat_bind_cb_t *cb);
typedef void udi_x_plat_unbind_ack_op_t(udi_x_plat_bind_cb_t *cb);
typedef void udi_x_plat_res_req_op_t(udi_x_plat_res_cb_t *cb);
typedef void udi_x_plat_res_ack_op_t(udi_x_plat_res_cb_t *cb,
				     udi_status_t status);

/* parent (platform bus) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_plat_bind_req_op_t	*bind_req_op;
	udi_x_plat_unbind_req_op_t	*unbind_req_op;
	udi_x_plat_res_req_op_t		*res_req_op;
} udi_x_plat_ops_t;

/* child ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_plat_bind_ack_op_t	*bind_ack_op;
	udi_x_plat_unbind_ack_op_t	*unbind_ack_op;
	udi_x_plat_res_ack_op_t		*res_ack_op;
} udi_x_plat_child_ops_t;
#endif /* UDI_X_PLATFORM_DRAFT_CB */

#endif /* UDI_X_PLATFORM_H */
