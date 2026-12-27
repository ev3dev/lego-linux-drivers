/*
 * HID Driver for LEGO WeDo
 *
 * Copyright (C) 2014 Ralph Hempel <rhemple@hempeldesigngroup.com>
 * Copyright (C) 2014 David Lechner <david@lechnology.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.

 * This program is distributed "as is" WITHOUT ANY WARRANTY of any
 * kind, whether express or implied; without even the implied warranty
 * of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/bitops.h>
#include <linux/hid.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/usb.h>
#include <linux/workqueue.h>

#include <lego.h>
#include <lego_port_class.h>
#include <lego_sensor_class.h>

#include "wedo.h"

/*
 * Version Information
 */
#define DRIVER_VERSION "v2.0"
#define DRIVER_AUTHOR "Ralph Hempel <rhempel@hempeldesigngroup.com>"
#define DRIVER_DESC "LEGO WeDo USB Hub Driver"
#define DRIVER_LICENSE "GPL"

#define WEDO_STATUS_DEBOUNCE	8

/* table of devices that work with this driver */
static const struct hid_device_id wedo_table[] = {
	{ HID_USB_DEVICE(0x0694, 0x0003) },
	{ }
};

MODULE_DEVICE_TABLE(hid, wedo_table);

#define WEDO_REPORT_SIZE		8

#define WEDO_HUB_CTL_BIT_ECHO		BIT(0)
#define WEDO_HUB_CTL_BIT_RESET		BIT(3)
#define WEDO_HUB_CTL_BIT_SHUTDOWN	BIT(4)
#define WEDO_HUB_CTL_BIT_LOW_POWER	BIT(5)
#define WEDO_HUB_CTL_BIT_HIGH_POWER	BIT(6)
#define WEDO_HUB_CTL_BIT_ERROR		BIT(7)

enum wedo_hub_mode {
	WEDO_HUB_MODE_HUB,
	NUM_WEDO_HUB_MODES
};

enum wedo_hub_command {
	WEDO_HUB_CMD_OUTPUT_OFF,
	WEDO_HUB_CMD_OUTPUT_ON,
	WEDO_HUB_CMD_CLEAR_ERROR,
	NUM_WEDO_HUB_CMDS
};


struct wedo_hub_sensor_info {
	struct lego_sensor_mode_info mode_info[NUM_WEDO_HUB_MODES];
	struct lego_sensor_cmd_info cmd_info[NUM_WEDO_HUB_CMDS];
};

static const struct wedo_hub_sensor_info wedo_hub_sensor_defs[] = {
	[0] = {
		/**
		 * @vendor_name: LEGO
		 * @vendor_part_name: WeDo USB Hub
		 * @vendor_part_number: 9581
		 * @vendor_website: https://education.lego.com/en-us/products/wedo-usb-hub/9581
		 * @name: wedo-hub
		 * @num_modes: 1
		 * @num_commands: 3
		 * @module: wedo
		 */
		.mode_info = {
			[WEDO_HUB_MODE_HUB] = {
				/**
				 * .. [#wedo-hub-mode0-value0] Status Bits:
				 *
				 *    =====  =============
				 *     Bit    Description
				 *    =====  =============
				 *     0      Echo
				 *     1
				 *     2
				 *     3
				 *     4
				 *     5
				 *     6      High Power
				 *     7      Outputs Off
				 *    =====  =============
				 *
				 * @description: Hub status
				 * @value0: Status bits
				 * @value0_footnote: [#wedo-hub-mode0-value0]_
				 * @value1: Voltage (millivolts)
				 */
				.name		= "HUB",
				.data_sets	= 2,
				.data_type	= LEGO_SENSOR_DATA_U16,
			},
		},
		.cmd_info = {
			[WEDO_HUB_CMD_OUTPUT_OFF] = {
				/**
				 * @description: Turns off the outputs of the ports.
				 */
				.name	= "OUT-OFF",
			},
			[WEDO_HUB_CMD_OUTPUT_ON] = {
				/**
				 * @description: Turns on the outputs of the ports.
				 */
				.name	= "OUT-ON",
			},
			[WEDO_HUB_CMD_CLEAR_ERROR] = {
				/**
				 * @description: Clears error.
				 */
				.name	= "CLEAR-ERR",
			},
		},
	},
};

/*
 * struct wedo_hub_data: Structure to hold all of our device specific stuff
 * @hdev: The HID device
 * @address: The address of the hub
 * @wedo_hub: The LEGO sensor device that represents the WeDo hub itself
 * @wedo_hub_info: Sensor info used by wedo_hub
 * @wedo_ports: The LEGO port devices for the 2 ports on the WeDo hub
 * @output_work: Sends the output report
 * @out_buf: The report number (always 0), followed by the output report
 * @io_lock: Protects the members below
 * @status_debounce: Status debounce count after output change
 * @output_bits: Control bits sent to hub during output change
 * @update_output: Output module requested an output change
 * @output_pending: The output report is being sent
 */
struct wedo_hub_data {
	struct hid_device *hdev;
	char address[LEGO_NAME_SIZE + 1];
	struct lego_sensor_device wedo_hub;
	struct wedo_hub_sensor_info wedo_hub_info;
	struct wedo_port_data *wedo_ports[WEDO_PORT_MAX];
	struct work_struct output_work;
	u8 *out_buf;
	spinlock_t io_lock;
	unsigned status_debounce;
	u8 output_bits;
	bool update_output;
	bool output_pending;
};

/* The output report is sent after the next input report. */
void wedo_hub_request_output_update(struct hid_device *hdev)
{
	struct wedo_hub_data *wedo = hid_get_drvdata(hdev);
	unsigned long flags;

	spin_lock_irqsave(&wedo->io_lock, flags);
	wedo->update_output = true;
	spin_unlock_irqrestore(&wedo->io_lock, flags);
}

static int wedo_hub_set_mode(void *context, u8 mode)
{
	/* We only have one mode, so nothing to do */
	return 0;
}

static int wedo_hub_send_command(void *context, u8 command)
{
	struct wedo_hub_data *wedo = context;
	unsigned long flags;
	int err = 0;

	spin_lock_irqsave(&wedo->io_lock, flags);

	switch (command) {
	case WEDO_HUB_CMD_OUTPUT_OFF:
		wedo->output_bits |= WEDO_HUB_CTL_BIT_SHUTDOWN;
		break;
	case WEDO_HUB_CMD_OUTPUT_ON:
		wedo->output_bits &= ~WEDO_HUB_CTL_BIT_SHUTDOWN;
		break;
	case WEDO_HUB_CMD_CLEAR_ERROR:
		wedo->output_bits |= WEDO_HUB_CTL_BIT_ERROR;
		break;
	default:
		err = -EINVAL;
		break;
	}

	if (!err)
		wedo->update_output = true;

	spin_unlock_irqrestore(&wedo->io_lock, flags);

	return err;
}

static int wedo_raw_event(struct hid_device *hdev, struct hid_report *report,
			  u8 *data, int size)
{
	struct wedo_hub_data *wedo = hid_get_drvdata(hdev);
	struct lego_sensor_device *hub = &wedo->wedo_hub;
	struct wedo_port_data *wpd1 = wedo->wedo_ports[WEDO_PORT_1];
	struct wedo_port_data *wpd2 = wedo->wedo_ports[WEDO_PORT_2];
	u16 *hub_raw_data = (u16 *)hub->mode_info[hub->mode].raw_data;
	unsigned long flags;

	if (size != WEDO_REPORT_SIZE)
		return 0;

	hub_raw_data[0] = data[0];
	/* multiplying by 49 scales the raw value to millivolts */
	hub_raw_data[1] = data[1] * 49;
	wpd1->input = data[2];
	wpd1->id = data[3];
	/* WEDO_HUB_CTL_BIT_ERROR indicates that outputs are turned off */
	if (!wpd1->output || (data[0] & WEDO_HUB_CTL_BIT_ERROR))
		wedo_port_update_status(wpd1);
	wpd2->input = data[4];
	wpd2->id = data[5];
	/* WEDO_HUB_CTL_BIT_ERROR indicates that outputs are turned off */
	if (!wpd2->output || (data[0] & WEDO_HUB_CTL_BIT_ERROR))
		wedo_port_update_status(wpd2);

	spin_lock_irqsave(&wedo->io_lock, flags);

	if (data[0] & WEDO_HUB_CTL_BIT_ECHO)
		wedo->output_bits &= ~WEDO_HUB_CTL_BIT_ECHO;
	else
		wedo->output_bits |= WEDO_HUB_CTL_BIT_ECHO;

	if (wedo->status_debounce < WEDO_STATUS_DEBOUNCE) {
		wedo->status_debounce++;
	} else if (wedo->status_debounce == WEDO_STATUS_DEBOUNCE) {
		/*
		 * Some of the hub output control bits need to be reset
		 * after an output attempt
		 */
		wedo->output_bits &= ~WEDO_HUB_CTL_BIT_ERROR;
		wedo->output_bits &= ~WEDO_HUB_CTL_BIT_RESET;

		wedo->status_debounce++;
	}

	if (wedo->update_output && !wedo->output_pending) {
		wedo->update_output = false;
		wedo->output_pending = true;
		schedule_work(&wedo->output_work);
	}

	spin_unlock_irqrestore(&wedo->io_lock, flags);

	return 0;
}

static void wedo_output_work(struct work_struct *work)
{
	struct wedo_hub_data *wedo =
		container_of(work, struct wedo_hub_data, output_work);
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&wedo->io_lock, flags);
	/* The first byte is the report number, which is always 0. */
	wedo->out_buf[0] = 0;
	wedo->out_buf[1] = wedo->output_bits;
	wedo->out_buf[2] = wedo->wedo_ports[WEDO_PORT_1]->output;
	wedo->out_buf[3] = wedo->wedo_ports[WEDO_PORT_2]->output;
	spin_unlock_irqrestore(&wedo->io_lock, flags);

	ret = hid_hw_raw_request(wedo->hdev, 0, wedo->out_buf,
				 WEDO_REPORT_SIZE + 1, HID_OUTPUT_REPORT,
				 HID_REQ_SET_REPORT);
	if (ret < 0)
		hid_dbg(wedo->hdev, "sending the output report failed: %d\n",
			ret);

	spin_lock_irqsave(&wedo->io_lock, flags);
	wedo->output_pending = false;
	if (ret < 0)
		wedo->update_output = true;
	else
		wedo->status_debounce = 0;
	spin_unlock_irqrestore(&wedo->io_lock, flags);
}

static int wedo_probe(struct hid_device *hdev, const struct hid_device_id *id)
{
	struct device *parent = hdev->dev.parent;
	struct wedo_hub_data *wedo;
	int ret;

	wedo = devm_kzalloc(&hdev->dev, sizeof(*wedo), GFP_KERNEL);
	if (!wedo)
		return -ENOMEM;

	wedo->out_buf = devm_kzalloc(&hdev->dev, WEDO_REPORT_SIZE + 1,
				     GFP_KERNEL);
	if (!wedo->out_buf)
		return -ENOMEM;

	wedo->hdev = hdev;
	spin_lock_init(&wedo->io_lock);
	INIT_WORK(&wedo->output_work, wedo_output_work);
	hid_set_drvdata(hdev, wedo);

	/*
	 * Make sure that we have have enough power for motors. If we are not
	 * high-power, then we can still use sensors.
	 */
	if (hid_is_usb(hdev) &&
	    interface_to_usbdev(to_usb_interface(parent))->bus_mA >= 500)
		wedo->output_bits = WEDO_HUB_CTL_BIT_HIGH_POWER;

	memcpy(&wedo->wedo_hub_info, wedo_hub_sensor_defs,
	       sizeof (struct wedo_hub_sensor_info));
	wedo->wedo_hub.name = "wedo-hub";
	/* The parent is the USB interface. */
	snprintf(wedo->address, LEGO_NAME_SIZE, "usb%s", dev_name(parent));
	wedo->wedo_hub.address = wedo->address;
	wedo->wedo_hub.num_modes = NUM_WEDO_HUB_MODES;
	wedo->wedo_hub.num_view_modes = NUM_WEDO_HUB_MODES;
	wedo->wedo_hub.mode_info = wedo->wedo_hub_info.mode_info;
	wedo->wedo_hub.num_commands = NUM_WEDO_HUB_CMDS;
	wedo->wedo_hub.cmd_info = wedo->wedo_hub_info.cmd_info;
	wedo->wedo_hub.set_mode = wedo_hub_set_mode;
	wedo->wedo_hub.send_command = wedo_hub_send_command;
	wedo->wedo_hub.context = wedo;

	ret = hid_parse(hdev);
	if (ret)
		return ret;

	ret = hid_hw_start(hdev, HID_CONNECT_HIDRAW);
	if (ret)
		return ret;

	ret = register_lego_sensor(&wedo->wedo_hub, &hdev->dev);
	if (ret) {
		hid_err(hdev, "Failed to register the WeDo hub sensor (%d)\n",
			ret);
		goto err_hw_stop;
	}

	wedo->wedo_ports[WEDO_PORT_1] = register_wedo_port(hdev, WEDO_PORT_1);
	if (IS_ERR(wedo->wedo_ports[WEDO_PORT_1])) {
		ret = PTR_ERR(wedo->wedo_ports[WEDO_PORT_1]);
		hid_err(hdev, "Failed to register WeDo port 1 (%d)\n", ret);
		goto err_unregister_hub;
	}
	wedo->wedo_ports[WEDO_PORT_2] = register_wedo_port(hdev, WEDO_PORT_2);
	if (IS_ERR(wedo->wedo_ports[WEDO_PORT_2])) {
		ret = PTR_ERR(wedo->wedo_ports[WEDO_PORT_2]);
		hid_err(hdev, "Failed to register WeDo port 2 (%d)\n", ret);
		goto err_unregister_port_1;
	}

	ret = hid_hw_open(hdev);
	if (ret)
		goto err_unregister_port_2;

	return 0;

err_unregister_port_2:
	unregister_wedo_port(wedo->wedo_ports[WEDO_PORT_2]);
err_unregister_port_1:
	unregister_wedo_port(wedo->wedo_ports[WEDO_PORT_1]);
err_unregister_hub:
	unregister_lego_sensor(&wedo->wedo_hub);
err_hw_stop:
	hid_hw_stop(hdev);

	return ret;
}

static void wedo_remove(struct hid_device *hdev)
{
	struct wedo_hub_data *wedo = hid_get_drvdata(hdev);

	/* There are no more input reports here, so nothing starts the work. */
	hid_hw_close(hdev);
	cancel_work_sync(&wedo->output_work);

	unregister_wedo_port(wedo->wedo_ports[WEDO_PORT_2]);
	unregister_wedo_port(wedo->wedo_ports[WEDO_PORT_1]);
	unregister_lego_sensor(&wedo->wedo_hub);
	hid_hw_stop(hdev);
}

static struct hid_driver wedo_driver = {
	.name = "wedo",
	.id_table = wedo_table,
	.probe = wedo_probe,
	.remove = wedo_remove,
	.raw_event = wedo_raw_event,
};
module_hid_driver(wedo_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_LICENSE(DRIVER_LICENSE);
