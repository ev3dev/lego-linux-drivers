/*
 * I2C bus driver for LEGO MINDSTORMS EV3
 * Copyright (C) 2013-2015 David Lechner <david@lechnology.com>
 *
 * Based on i2c-gpio.c:
 * Copyright (C) 2007 Atmel Corporation
 *
 * and davinci_iic.c from lms2012
 * the file does not contain a copyright, but comes from the LEGO Group
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/i2c.h>
#include <linux/gpio.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/completion.h>
#include <linux/platform_device.h>

#include "legoev3-fiq.h"
#include "legoev3_i2c.h"

struct i2c_legoev3_algo_data {
	struct i2c_legoev3_platform_data *pdata;
	struct completion done;
	int xfer_result;
};

static void i2c_legoev3_complete(int xfer_result, void *context)
{
	struct i2c_legoev3_algo_data *adata = context;

	adata->xfer_result = xfer_result;
	complete(&adata->done);
}

static int i2c_legoev3_xfer(struct i2c_adapter *i2c_adap,
			    struct i2c_msg *msgs, int num)
{
	struct i2c_legoev3_algo_data *adata = i2c_adap->algo_data;
	struct i2c_msg fiq_msgs[2];
	int i, ret;

	if (num > ARRAY_SIZE(fiq_msgs))
		return -EINVAL;

	/*
	 * The FIQ cannot handle a page fault, so it must not use buffers in
	 * vmalloc memory, such as the stack. What is safe for DMA is also safe
	 * for the FIQ.
	 */
	for (i = 0; i < num; i++) {
		fiq_msgs[i] = msgs[i];
		fiq_msgs[i].buf = i2c_get_dma_safe_msg_buf(&msgs[i], 1);
		if (!fiq_msgs[i].buf && msgs[i].len) {
			ret = -ENOMEM;
			goto out;
		}
	}

	reinit_completion(&adata->done);
	ret = legoev3_fiq_start_xfer(adata->pdata->port_id, fiq_msgs, num,
				     i2c_legoev3_complete, adata);
	if (ret < 0)
		goto out;

	if (wait_for_completion_timeout(&adata->done, i2c_adap->timeout)) {
		ret = adata->xfer_result;
	} else {
		legoev3_fiq_cancel_xfer(adata->pdata->port_id);
		ret = -ETIMEDOUT;
	}

out:
	while (i--)
		i2c_put_dma_safe_msg_buf(fiq_msgs[i].buf, &msgs[i], ret > 0);

	return ret;
}

static u32 i2c_legoev3_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL |
	       I2C_FUNC_SMBUS_READ_BLOCK_DATA |
	       I2C_FUNC_SMBUS_BLOCK_PROC_CALL;
}

const struct i2c_algorithm i2c_legoev3_algo = {
	.master_xfer	= i2c_legoev3_xfer,
	.functionality	= i2c_legoev3_func,
};
EXPORT_SYMBOL_GPL(i2c_legoev3_algo);

static int i2c_legoev3_probe(struct platform_device *pdev)
{
	struct i2c_legoev3_platform_data *pdata;
	struct i2c_legoev3_algo_data *adata;
	struct i2c_adapter *adap;
	int ret;

	pdata = pdev->dev.platform_data;
	if (!pdata)
		return -ENXIO;

	/* The input port driver requests the SDA pin, so only request SCL here. */
	ret = devm_gpio_request_one(&pdev->dev, pdata->scl_pin,
				    GPIOF_OUT_INIT_HIGH, "i2c-scl");
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Requesting SCL pin failed\n");

	ret = gpio_direction_output(pdata->sda_pin, 1);
	if (ret)
		return ret;

	ret = -ENOMEM;
	adap = kzalloc(sizeof(struct i2c_adapter), GFP_KERNEL);
	if (!adap)
		goto err_alloc_adap;
	adata = kzalloc(sizeof(struct i2c_legoev3_algo_data), GFP_KERNEL);
	if (!adata)
		goto err_alloc_adata;

	adata->pdata = pdata;

	adap->owner = THIS_MODULE;
	adap->class = pdata->class;
	adap->algo = &i2c_legoev3_algo;
	adap->algo_data = adata;
	adap->timeout = HZ; /* 1 second */
	adap->dev.parent = &pdev->dev;
	adap->dev.platform_data = pdata;
	adap->nr = pdev->id;
	snprintf(adap->name, sizeof(adap->name), "i2c-legoev3%d", pdev->id);

	init_completion(&adata->done);

	ret = legoev3_fiq_request_port(pdata->port_id, pdata->sda_pin,
				       pdata->scl_pin);
	if (ret) {
		if (ret != -EPROBE_DEFER)
			dev_err(&pdev->dev, "Requesting FIQ port failed\n");
		goto err_legoev3_fiq_request_port;
	}

	ret = i2c_add_numbered_adapter(adap);
	if (ret)
		goto err_i2c_add_numbered_adapter;

	platform_set_drvdata(pdev, adap);

	dev_info(&pdev->dev, "registered on input port %d\n", pdata->port_id + 1);

	return 0;

err_i2c_add_numbered_adapter:
	legoev3_fiq_release_port(pdata->port_id);
err_legoev3_fiq_request_port:
	kfree(adata);
err_alloc_adata:
	kfree(adap);
err_alloc_adap:
	return ret;
}

static void i2c_legoev3_remove(struct platform_device *pdev)
{
	struct i2c_adapter *adap = platform_get_drvdata(pdev);
	struct i2c_legoev3_algo_data *adata = adap->algo_data;
	struct i2c_legoev3_platform_data *pdata = pdev->dev.platform_data;

	i2c_del_adapter(adap);
	legoev3_fiq_release_port(pdata->port_id);
	platform_set_drvdata(pdev, NULL);
	kfree(adata);
	kfree(adap);
}

static struct platform_driver i2c_legoev3_driver = {
	.driver		= {
		.name	= "i2c-legoev3",
	},
	.probe		= i2c_legoev3_probe,
	.remove		= i2c_legoev3_remove,
};
module_platform_driver(i2c_legoev3_driver);

MODULE_AUTHOR("David Lechner <david@lechnology.com>");
MODULE_DESCRIPTION("LEGO Mindstorms EV3 I2C driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:i2c-legoev3");
