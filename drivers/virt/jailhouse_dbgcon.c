/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Console driver for running over the Jailhouse partitioning hypervisor
 *
 * Copyright (c) Siemens AG, 2016-2018
 *
 * Authors:
 *  Jan Kiszka <jan.kiszka@siemens.com>
 */

#include <linux/console.h>
#include <linux/hypervisor.h>
#include <linux/module.h>
#include <linux/serial_core.h>
#ifdef CONFIG_X86
#include <asm/alternative.h>
#include <asm/cpufeature.h>
#endif
#ifdef CONFIG_ARM
#include <asm/opcodes-virt.h>
#endif

#define JAILHOUSE_HC_DEBUG_CONSOLE_PUTC		8

static void hypervisor_putc(char c)
{
#if defined(CONFIG_X86)
	int result;

	asm volatile(
		ALTERNATIVE(".byte 0x0f,0x01,0xc1", ".byte 0x0f,0x01,0xd9",
			    X86_FEATURE_VMMCALL)
		: "=a" (result)
		: "a" (JAILHOUSE_HC_DEBUG_CONSOLE_PUTC), "D" (c)
		: "memory");
#elif defined(CONFIG_ARM)
	register u32 num_res asm("r0") = JAILHOUSE_HC_DEBUG_CONSOLE_PUTC;
	register u32 arg1 asm("r1") = c;

	asm volatile(
		__HVC(0x4a48)
		: "=r" (num_res)
		: "r" (num_res), "r" (arg1)
		: "memory");
#elif defined(CONFIG_ARM64)
	register u64 num_res asm("x0") = JAILHOUSE_HC_DEBUG_CONSOLE_PUTC;
	register u64 arg1 asm("x1") = c;

	asm volatile(
		"hvc #0x4a48\n\t"
		: "=r" (num_res)
		: "r" (num_res), "r" (arg1)
		: "memory");
#else
#error Unsupported architecture.
#endif
}

static void jailhouse_dbgcon_write(struct console *con, const char *s,
				   unsigned count)
{
	while (count > 0) {
		hypervisor_putc(*s);
		count--;
		s++;
	}
}

#ifdef CONFIG_X86
/*
 * Earlycon can write before alternatives have patched the instruction.
 * Select the hypercall instruction once during earlycon setup.
 */
static void jailhouse_dbgcon_early_write_vmcall(struct console *con,
						const char *s,
						unsigned int count)
{
	while (count > 0) {
		int result;

		asm volatile(
			".byte 0x0f,0x01,0xc1"
			: "=a" (result)
			: "a" (JAILHOUSE_HC_DEBUG_CONSOLE_PUTC), "D" (*s)
			: "memory");
		count--;
		s++;
	}
}

static void jailhouse_dbgcon_early_write_vmmcall(struct console *con,
						const char *s,
						unsigned int count)
{
	while (count > 0) {
		int result;

		asm volatile(
			".byte 0x0f,0x01,0xd9"
			: "=a" (result)
			: "a" (JAILHOUSE_HC_DEBUG_CONSOLE_PUTC), "D" (*s)
			: "memory");
		count--;
		s++;
	}
}
#endif

static int __init early_jailhouse_dbgcon_setup(struct earlycon_device *device,
					       const char *options)
{
#ifdef CONFIG_X86
	if (boot_cpu_has(X86_FEATURE_VMMCALL))
		device->con->write = jailhouse_dbgcon_early_write_vmmcall;
	else
		device->con->write = jailhouse_dbgcon_early_write_vmcall;
#else
	device->con->write = jailhouse_dbgcon_write;
#endif

	return 0;
}

EARLYCON_DECLARE(jailhouse, early_jailhouse_dbgcon_setup);

static struct console jailhouse_dbgcon = {
	.name = "jailhouse",
	.write = jailhouse_dbgcon_write,
	.flags = CON_PRINTBUFFER | CON_ANYTIME,
	.index = -1,
};

static int __init jailhouse_dbgcon_init(void)
{
	if (!jailhouse_paravirt())
		return -ENODEV;

	register_console(&jailhouse_dbgcon);
	return 0;
}

static void __exit jailhouse_dbgcon_exit(void)
{
	unregister_console(&jailhouse_dbgcon);
}

module_init(jailhouse_dbgcon_init);
module_exit(jailhouse_dbgcon_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Jailhouse debug console driver");
MODULE_AUTHOR("Jan Kiszka <jan.kiszka@siemens.com>");
