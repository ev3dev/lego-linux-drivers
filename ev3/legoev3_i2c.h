/*
 * i2c-legoev3 interface to platform code
 *
 * Copyright (C) 2013-2015 David Lechner <david@lechnology.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef _LINUX_I2C_LEGOEV3_H
#define _LINUX_I2C_LEGOEV3_H

enum legoev3_input_port_id {
	EV3_PORT_IN1,
	EV3_PORT_IN2,
	EV3_PORT_IN3,
	EV3_PORT_IN4,
	NUM_EV3_PORT_IN,
};

/**
 * struct i2c_legoev3_platform_data - Platform-dependent data for i2c-legoev3
 * @sda_pin: Number of the SDA pin on the GPIO controller.
 * @scl_pin: Number of the SCL pin on the GPIO controller.
 * @irq_pin: GPIO pin ID to use for triggering an IRQ from the FIQ context.
 * 	We can use the other pin 5 gpio on the input port since we know
 * 	it is not being used as long as we are using I2C.
 * @port_id: The input port identifier.
 */
struct i2c_legoev3_platform_data {
	unsigned int sda_pin;
	unsigned int scl_pin;
	enum legoev3_input_port_id port_id;
};

#endif /* _LINUX_I2C_LEGOEV3_H */
