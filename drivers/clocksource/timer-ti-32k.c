// SPDX-License-Identifier: GPL-2.0-only
/*
 * timer-ti-32k.c - OMAP2 32k Timer Support
 *
 * Copyright (C) 2009 Nokia Corporation
 *
 * Update to use new clocksource/clockevent layers
 * Author: Kevin Hilman, MontaVista Software, Inc. <source@mvista.com>
 * Copyright (C) 2007 MontaVista Software, Inc.
 *
 * Original driver:
 * Copyright (C) 2005 Nokia Corporation
 * Author: Paul Mundt <paul.mundt@nokia.com>
 *         Juha Yrjölä <juha.yrjola@nokia.com>
 * OMAP Dual-mode timer framework support by Timo Teras
 *
 * Some parts based off of TI's 24xx code:
 *
 * Copyright (C) 2004-2009 Texas Instruments, Inc.
 *
 * Roughly modelled after the OMAP1 MPU timer code.
 * Added OMAP4 support - Santosh Shilimkar <santosh.shilimkar@ti.com>
 *
 * Copyright (C) 2015 Texas Instruments Incorporated - https://www.ti.com
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/time.h>
#include <linux/sched_clock.h>
#include <linux/clocksource.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/syscore_ops.h>

/*
 * 32KHz clocksource ... always available, on pretty most chips except
 * OMAP 730 and 1510.  Other timers could be used as clocksources, with
 * higher resolution in free-running counter modes (e.g. 12 MHz xtal),
 * but systems won't necessarily want to spend resources that way.
 */

#define OMAP2_32KSYNCNT_REV_OFF		0x0
#define OMAP2_32KSYNCNT_REV_SCHEME	(0x3 << 30)
#define OMAP2_32KSYNCNT_CR_OFF_LOW	0x10
#define OMAP2_32KSYNCNT_CR_OFF_HIGH	0x30
#define OMAP2_32KSYNCNT_SYSC_OFF	0x4
#define OMAP2_32KSYNCNT_SIDLE_FORCE	(0x0 << 3)
#define OMAP2_32KSYNCNT_SIDLE_NO	(0x1 << 3)

struct ti_32k {
	void __iomem		*base;
	void __iomem		*counter;
	struct clocksource	cs;
};

static inline struct ti_32k *to_ti_32k(struct clocksource *cs)
{
	return container_of(cs, struct ti_32k, cs);
}

static u64 notrace ti_32k_read_cycles(struct clocksource *cs)
{
	struct ti_32k *ti = to_ti_32k(cs);

	return (u64)readl_relaxed(ti->counter);
}

static struct ti_32k ti_32k_timer = {
	.cs = {
		.name		= "32k_counter",
		.rating		= 250,
		.read		= ti_32k_read_cycles,
		.mask		= CLOCKSOURCE_MASK(32),
		.flags		= CLOCK_SOURCE_IS_CONTINUOUS,
	},
};

/*
 * With ti,no-idle on the target module the counter runs in no-idle, see
 * ti_32k_timer_module_init(). Keep suspend as before: force-idle. These
 * syscore ops are registered before timekeeping's and sched_clock's, so
 * they run after those on suspend and before them on resume.
 */
static int ti_32k_suspend(void *data)
{
	writel_relaxed(OMAP2_32KSYNCNT_SIDLE_FORCE,
		       ti_32k_timer.base + OMAP2_32KSYNCNT_SYSC_OFF);
	return 0;
}

static void ti_32k_resume(void *data)
{
	writel_relaxed(OMAP2_32KSYNCNT_SIDLE_NO,
		       ti_32k_timer.base + OMAP2_32KSYNCNT_SYSC_OFF);
	readl_relaxed(ti_32k_timer.base + OMAP2_32KSYNCNT_SYSC_OFF);
	/*
	 * Erratum i103: wait 2 interface + 1 functional clock cycles after
	 * the interface clock restarts before reading 32KSYNCNT_CR.
	 */
	udelay(62);
}

static const struct syscore_ops ti_32k_syscore_ops = {
	.suspend	= ti_32k_suspend,
	.resume		= ti_32k_resume,
};

static struct syscore ti_32k_syscore = {
	.ops = &ti_32k_syscore_ops,
};

static u64 notrace omap_32k_read_sched_clock(void)
{
	return ti_32k_read_cycles(&ti_32k_timer.cs);
}

static void __init ti_32k_timer_enable_clock(struct device_node *np,
					     const char *name)
{
	struct clk *clock;
	int error;

	clock = of_clk_get_by_name(np->parent, name);
	if (IS_ERR(clock)) {
		/* Only some SoCs have a separate interface clock */
		if (PTR_ERR(clock) == -EINVAL && !strncmp("ick", name, 3))
			return;

		pr_warn("%s: could not get clock %s %li\n",
			__func__, name, PTR_ERR(clock));
		return;
	}

	error = clk_prepare_enable(clock);
	if (error) {
		pr_warn("%s: could not enable %s: %i\n",
			__func__, name, error);
		return;
	}
}

static void __init ti_32k_timer_module_init(struct device_node *np,
					    void __iomem *base)
{
	void __iomem *sysc = base + 4;

	if (!of_device_is_compatible(np->parent, "ti,sysc"))
		return;

	ti_32k_timer_enable_clock(np, "fck");
	ti_32k_timer_enable_clock(np, "ick");

	/*
	 * In force-idle the interface clock can gate between reads, and a
	 * read right after it restarts may be wrong (erratum i103). Where
	 * the wkup domain is not kept active with the MPU, the DT marks the
	 * module ti,no-idle: keep it in no-idle and force-idle only in
	 * suspend. ti-sysc then leaves the module alone.
	 */
	if (of_property_read_bool(np->parent, "ti,no-idle")) {
		writel_relaxed(OMAP2_32KSYNCNT_SIDLE_NO, sysc);
		register_syscore(&ti_32k_syscore);
		return;
	}

	/*
	 * Force idle module as wkup domain is active with MPU.
	 * No need to tag the module disabled for ti-sysc probe.
	 */
	writel_relaxed(0, sysc);
}

static int __init ti_32k_timer_init(struct device_node *np)
{
	int ret;

	ti_32k_timer.base = of_iomap(np, 0);
	if (!ti_32k_timer.base) {
		pr_err("Can't ioremap 32k timer base\n");
		return -ENXIO;
	}

	/*
	 * The counter is 32 bits at 32768 Hz: it wraps every 36.4 hours, and
	 * timekeeping measures a suspend as the counter's delta modulo that,
	 * so a longer suspend loses whole wraps (or nothing is injected when
	 * the counter ends below its start). OMAP4 boards have the PMIC's RTC
	 * as rtc0, which rtc_resume() uses when no suspend clocksource is
	 * there: 1 s resolution, but no limit on the length of a suspend.
	 */
	if (!of_machine_is_compatible("ti,am43") &&
	    !of_machine_is_compatible("ti,omap4"))
		ti_32k_timer.cs.flags |= CLOCK_SOURCE_SUSPEND_NONSTOP;

	ti_32k_timer.counter = ti_32k_timer.base;
	ti_32k_timer_module_init(np, ti_32k_timer.base);

	/*
	 * 32k sync Counter IP register offsets vary between the highlander
	 * version and the legacy ones.
	 *
	 * The 'SCHEME' bits(30-31) of the revision register is used to identify
	 * the version.
	 */
	if (readl_relaxed(ti_32k_timer.base + OMAP2_32KSYNCNT_REV_OFF) &
			OMAP2_32KSYNCNT_REV_SCHEME)
		ti_32k_timer.counter += OMAP2_32KSYNCNT_CR_OFF_HIGH;
	else
		ti_32k_timer.counter += OMAP2_32KSYNCNT_CR_OFF_LOW;

	pr_info("OMAP clocksource: 32k_counter at 32768 Hz\n");

	ret = clocksource_register_hz(&ti_32k_timer.cs, 32768);
	if (ret) {
		pr_err("32k_counter: can't register clocksource\n");
		return ret;
	}

	sched_clock_register(omap_32k_read_sched_clock, 32, 32768);

	return 0;
}
TIMER_OF_DECLARE(ti_32k_timer, "ti,omap-counter32k",
		ti_32k_timer_init);
