/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The "-accel qtest" module that Debian and Ubuntu leave out of their QEMU
 * packages. Their binaries look for it and contain the rest of the feature:
 * the clock_step and clock_set commands, the stepped clock itself and a
 * vCPU thread that never executes. This file only connects those exported
 * functions to the two types that -accel looks up. No QEMU header or source
 * is used. The class layouts are QEMU 8.2's on LP64, checked against the
 * offsets that the installed binaries use (see ../README.md).
 *
 * ../run.py builds it for one QEMU build: STAMP is the symbol by which that
 * build recognizes its own modules.
 */
#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

typedef void fn_t(void);

struct type_info {
	const char *name, *parent;
	size_t instance_size, instance_align;
	fn_t *instance_init, *instance_post_init, *instance_finalize;
	bool abstract;
	size_t class_size;
	void (*class_init)(void *klass, void *data);
	void (*class_base_init)(void *klass, void *data);
	void *class_data;
	void *interfaces;
};

/* The words of struct AccelClass and struct AccelOpsClass, after the
 * twelve of struct ObjectClass. */
enum { OBJECT_CLASS = 12 };
struct accel_class {
	void *object[OBJECT_CLASS];
	const char *name;
	int (*init_machine)(void *machine);
	fn_t *setup_post, *has_memory, *cpu_realize, *cpu_unrealize, *sstep_flags;
	bool *allowed;
	void *compat_props;
};
struct accel_ops_class {
	void *object[OBJECT_CLASS];
	fn_t *ops_init, *cpus_are_resettable, *cpu_reset_hold;
	void (*create_vcpu_thread)(void *cpu);
	fn_t *kick_vcpu_thread, *cpu_thread_is_idle;
	fn_t *synchronize[5];
	fn_t *handle_interrupt;
	int64_t (*get_virtual_clock)(void);
};
_Static_assert(offsetof(struct accel_class, init_machine) == 0x68, "AccelClass");
_Static_assert(offsetof(struct accel_class, allowed) == 0x98, "AccelClass");
_Static_assert(offsetof(struct accel_ops_class, create_vcpu_thread) == 0x78, "AccelOpsClass");
_Static_assert(offsetof(struct accel_ops_class, get_virtual_clock) == 0xc0, "AccelOpsClass");

/* From the QEMU binary. */
extern bool qtest_allowed;
void dummy_start_vcpu_thread(void *cpu);
int64_t qtest_get_virtual_clock(void);
void *type_register_static(const struct type_info *info);
void register_dso_module_init(fn_t *init, int type);
enum { MODULE_INIT_QOM = 3 };
struct notifier {
	void (*notify)(struct notifier *n, void *data);
	void *node[2];
};
void qemu_add_machine_init_done_notifier(struct notifier *n);
void *object_get_objects_root(void);
void *object_resolve_path_component(void *parent, const char *part);
void *object_resolve_path(const char *path, bool *ambiguous);
void *host_memory_backend_get_memory(void *backend);
void *get_system_memory(void);
void memory_region_add_subregion_overlap(void *region, uint64_t offset, void *subregion, int priority);

/* Some machines, such as sun4u, ignore memory-backend= and allocate private
 * RAM. For them the host asks to have the shared memory laid over it: over an
 * address, or over the RAM's own region, for devices that do not reach it
 * through the address space of the CPU. */
static void overlay_ram(struct notifier *n, void *data)
{
	void *backend = object_resolve_path_component(object_get_objects_root(), "guest-ram");
	const char *path = getenv("QT_OVERLAY_REGION");
	void *region = path ? object_resolve_path(path, NULL) : get_system_memory();
	uint64_t offset = path ? 0 : strtoull(getenv("QT_OVERLAY_RAM"), NULL, 0);

	(void)n, (void)data;
	if (!region) {
		fprintf(stderr, "no memory region %s\n", path);
		exit(1);
	}
	if (backend)
		memory_region_add_subregion_overlap(region, offset, host_memory_backend_get_memory(backend), 1);
}

static int init_machine(void *machine)
{
	static struct notifier done = { .notify = overlay_ram };

	(void)machine;
	if (getenv("QT_OVERLAY_RAM"))
		qemu_add_machine_init_done_notifier(&done);
	return 0;
}

static void accel_init(void *klass, void *data)
{
	struct accel_class *a = klass;
	(void)data;
	a->name = "QTest";
	a->init_machine = init_machine;
	a->allowed = &qtest_allowed;
}

static void ops_init(void *klass, void *data)
{
	struct accel_ops_class *o = klass;
	(void)data;
	o->create_vcpu_thread = dummy_start_vcpu_thread;
	o->get_virtual_clock = qtest_get_virtual_clock;
}

static const struct type_info accel = {
	.name = "qtest-accel", .parent = "accel", .class_init = accel_init
};
static const struct type_info ops = {
	.name = "qtest-accel-ops", .parent = "accel-ops", .class_init = ops_init, .abstract = true
};

static void register_types(void)
{
	type_register_static(&accel);
	type_register_static(&ops);
}

void STAMP(void);
void STAMP(void) {}

static void __attribute__((constructor)) load(void)
{
	register_dso_module_init(register_types, MODULE_INIT_QOM);
}
