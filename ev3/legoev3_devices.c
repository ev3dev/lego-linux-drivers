// SPDX-License-Identifier: GPL-2.0-only
/*
 * Devices for LEGO MINDSTORMS EV3 that are not in the device tree
 *
 * Copyright (C) 2014-2016,2026 David Lechner <david@lechnology.com>
 */

#include <linux/err.h>
#include <linux/gpio/machine.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include "legoev3-fiq.h"
#include "legoev3_i2c.h"

/* Number of a GPIO on the GPIO controller, not a Linux GPIO number */
#define GPIO_TO_PIN(bank, gpio)	(16 * (bank) + (gpio))

/* The interrupts are numbers on the interrupt controller, not Linux IRQs. */
static const struct legoev3_fiq_platform_data legoev3_fiq_pdata __initconst = {
	.intc_mem_base = 0xfffee000,
	.intc_mem_size = SZ_8K,
	.gpio_mem_base = 0x01e26000,
	.gpio_mem_size = SZ_4K,
	.ehrpwm_mem_base = 0x01f00000,
	.ehrpwm_mem_size = SZ_8K,
	.timer_mem_base = 0x01c21000,
	.timer_mem_size = SZ_4K,
	.timer_irq = 24, /* TINT34_1 */
	.ehrpwm_irq = 63, /* EHRPWM0 */
	.notify_irq = 29, /* CHIPINT1 */
};

/* SDA is pin 6 of the input port. */
static const struct i2c_legoev3_platform_data legoev3_i2c_pdata[] __initconst = {
	{
		.port_id = EV3_PORT_IN1,
		.sda_pin = GPIO_TO_PIN(0, 15),
		.scl_pin = GPIO_TO_PIN(1, 0),
	},
	{
		.port_id = EV3_PORT_IN2,
		.sda_pin = GPIO_TO_PIN(0, 13),
		.scl_pin = GPIO_TO_PIN(8, 3),
	},
	{
		.port_id = EV3_PORT_IN3,
		.sda_pin = GPIO_TO_PIN(1, 14),
		.scl_pin = GPIO_TO_PIN(1, 12),
	},
	{
		.port_id = EV3_PORT_IN4,
		.sda_pin = GPIO_TO_PIN(1, 15),
		.scl_pin = GPIO_TO_PIN(1, 11),
	},
};

#define LEGOEV3_I2C_SCL_LOOKUP(_name, _dev_id, _pin)			\
	GPIO_LOOKUP_SINGLE(_name, _dev_id, "1e26000.gpio", _pin, "scl",	\
			   GPIO_ACTIVE_HIGH)

LEGOEV3_I2C_SCL_LOOKUP(legoev3_in1_scl, "i2c-legoev3.3", GPIO_TO_PIN(1, 0));
LEGOEV3_I2C_SCL_LOOKUP(legoev3_in2_scl, "i2c-legoev3.4", GPIO_TO_PIN(8, 3));
LEGOEV3_I2C_SCL_LOOKUP(legoev3_in3_scl, "i2c-legoev3.5", GPIO_TO_PIN(1, 12));
LEGOEV3_I2C_SCL_LOOKUP(legoev3_in4_scl, "i2c-legoev3.6", GPIO_TO_PIN(1, 11));

static struct gpiod_lookup_table *legoev3_i2c_scl_lookups[] = {
	&legoev3_in1_scl,
	&legoev3_in2_scl,
	&legoev3_in3_scl,
	&legoev3_in4_scl,
};

static int __init legoev3_devices_init(void)
{
	struct platform_device *pdev;
	int i;

	if (!of_machine_is_compatible("lego,ev3"))
		return 0;

	pdev = platform_device_register_data(NULL, "legoev3-fiq",
					     PLATFORM_DEVID_NONE,
					     &legoev3_fiq_pdata,
					     sizeof(legoev3_fiq_pdata));
	if (IS_ERR(pdev))
		pr_warn("legoev3: registering the FIQ backend failed: %ld\n",
			PTR_ERR(pdev));

	gpiod_add_lookup_tables(legoev3_i2c_scl_lookups,
				ARRAY_SIZE(legoev3_i2c_scl_lookups));

	for (i = 0; i < ARRAY_SIZE(legoev3_i2c_pdata); i++) {
		/* The number is also the I2C bus number, see ev3dev,i2c-adapter. */
		pdev = platform_device_register_data(NULL, "i2c-legoev3", i + 3,
						     &legoev3_i2c_pdata[i],
						     sizeof(legoev3_i2c_pdata[i]));
		if (IS_ERR(pdev))
			pr_warn("legoev3: registering I2C for input port %d failed: %ld\n",
				i + 1, PTR_ERR(pdev));
	}

	return 0;
}
arch_initcall(legoev3_devices_init);
