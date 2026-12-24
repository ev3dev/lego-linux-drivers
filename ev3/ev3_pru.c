// SPDX-License-Identifier: GPL-2.0
/*
 * PRU Driver for LEGO MINDSTORMS EV3
 *
 * Copyright (C) 2018 David Lechner <david@lechnology.com>
 */

#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/trigger.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/preempt.h>
#include <linux/rcupdate.h>
#include <linux/rpmsg.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#include "ev3_pru.h"

/*
 * Every sample wakes a thread, and 500 of them per second use about a quarter
 * of the CPU. So only take samples while a motor is under control. The motor
 * driver reads the position and speed of the others when something asks for
 * them.
 */
#define EV3_PRU_TACHO_PERIOD	ns_to_ktime(NSEC_PER_SEC / 500)

/* from PRU */

#define EV3_PRU_TACHO_RING_BUF_SIZE 256 /* must be power of 2! */

enum ev3_pru_tacho_msg_type {
	/* Host >< PRU: request memory map address of ring buffer data */
	EV3_PRU_TACHO_MSG_DATA_ADDR,
};

struct ev3_pru_tacho_msg {
	uint32_t type;
	uint32_t value;
};

enum ev3_pru_tacho {
	EV3_PRU_TACHO_A,
	EV3_PRU_TACHO_B,
	EV3_PRU_TACHO_C,
	EV3_PRU_TACHO_D,
	NUM_EV3_PRU_TACHO
};

enum ev3_pru_pwm {
	EV3_PRU_PWM_0,
	EV3_PRU_PWM_1,
	EV3_PRU_PWM_2,
	EV3_PRU_PWM_3,
	NUM_EV3_PRU_PWM
};

struct ev3_pru_tacho_remote_data {
	uint32_t position[NUM_EV3_PRU_TACHO][EV3_PRU_TACHO_RING_BUF_SIZE];
	uint32_t timestamp[NUM_EV3_PRU_TACHO][EV3_PRU_TACHO_RING_BUF_SIZE];
	uint32_t head[NUM_EV3_PRU_TACHO];
	uint8_t pwm[NUM_EV3_PRU_PWM];
};

/* end from PRU */

struct ev3_pru_led {
	struct led_classdev cdev;
	char name[30];
	u8 idx;
};

struct ev3_tacho_rpmsg_data {
	__iomem void *remote_data;
	struct iio_dev *indio_dev;
	struct iio_trigger *trig;
	struct hrtimer timer;
	struct ev3_pru_led led[NUM_EV3_PRU_PWM];
	struct rpmsg_device *rpdev;
	struct completion completion;
	u32 last_value;
	/* protects busy_channels and trigger_enabled */
	spinlock_t busy_lock;
	u32 busy_channels;
	bool trigger_enabled;
};

static enum hrtimer_restart ev3_pru_tacho_timer(struct hrtimer *timer)
{
	struct ev3_tacho_rpmsg_data *priv =
		container_of(timer, struct ev3_tacho_rpmsg_data, timer);

	hrtimer_forward_now(timer, EV3_PRU_TACHO_PERIOD);
	iio_trigger_poll(priv->trig);

	return HRTIMER_RESTART;
}

static int ev3_pru_tacho_set_trigger_state(struct iio_trigger *trig, bool state)
{
	struct ev3_tacho_rpmsg_data *priv = iio_trigger_get_drvdata(trig);
	unsigned long flags;

	spin_lock_irqsave(&priv->busy_lock, flags);
	priv->trigger_enabled = state;
	if (state && priv->busy_channels)
		hrtimer_start(&priv->timer, EV3_PRU_TACHO_PERIOD,
			      HRTIMER_MODE_REL_HARD);
	spin_unlock_irqrestore(&priv->busy_lock, flags);

	if (!state)
		hrtimer_cancel(&priv->timer);

	return 0;
}

static const struct iio_trigger_ops ev3_pru_tacho_trigger_ops = {
	.set_trigger_state = ev3_pru_tacho_set_trigger_state,
	/* Another device could keep the timer running after remove. */
	.validate_device = iio_trigger_validate_own_device,
};

/**
 * ev3_pru_tacho_set_busy - tell if a motor needs samples
 * @indio_dev: The tacho IIO device.
 * @channel: The motor channel.
 * @busy: True while the motor driver controls the motor.
 *
 * The device only takes samples while at least one channel is busy.
 */
void ev3_pru_tacho_set_busy(struct iio_dev *indio_dev, unsigned int channel,
			    bool busy)
{
	struct ev3_tacho_rpmsg_data *priv = iio_priv(indio_dev);
	unsigned long flags;
	bool was_busy;

	spin_lock_irqsave(&priv->busy_lock, flags);

	was_busy = priv->busy_channels;
	if (busy)
		priv->busy_channels |= BIT(channel);
	else
		priv->busy_channels &= ~BIT(channel);

	/* The timer stays off when the PRU stops before the motor is gone. */
	if (priv->trigger_enabled && was_busy != !!priv->busy_channels) {
		if (was_busy)
			hrtimer_try_to_cancel(&priv->timer);
		else
			hrtimer_start(&priv->timer, EV3_PRU_TACHO_PERIOD,
				      HRTIMER_MODE_REL_HARD);
	}

	spin_unlock_irqrestore(&priv->busy_lock, flags);
}
EXPORT_SYMBOL_GPL(ev3_pru_tacho_set_busy);

static struct ev3_pru_tacho_remote_data __rcu *ev3_pru_tacho_data;

/**
 * ev3_pru_tacho_get_count - read the position of a motor in any context
 * @channel: The motor channel.
 * @count: The position. It counts the edges of both tacho signals.
 *
 * Return: false when the PRU does not run.
 */
bool ev3_pru_tacho_get_count(unsigned int channel, s32 *count)
{
	struct ev3_pru_tacho_remote_data *data;

	guard(rcu)();

	data = rcu_dereference(ev3_pru_tacho_data);
	if (!data)
		return false;

	*count = data->position[channel][data->head[channel]];

	return true;
}
EXPORT_SYMBOL_GPL(ev3_pru_tacho_get_count);

static int ev3_tacho_rpmsg_cb(struct rpmsg_device *rpdev, void *data, int len,
			      void *p, u32 src)
{
	struct ev3_tacho_rpmsg_data *priv = dev_get_drvdata(&rpdev->dev);
	struct ev3_pru_tacho_msg *msg = data;

	if (len < sizeof(*msg))
		return -EINVAL;

	switch (msg->type) {
	case EV3_PRU_TACHO_MSG_DATA_ADDR:
		priv->last_value = msg->value;
		complete(&priv->completion);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void ev3_pru_led_brightness_set(struct led_classdev *led_cdev,
				       enum led_brightness value)
{
	struct ev3_pru_led *led =
		container_of(led_cdev, struct ev3_pru_led, cdev);
	struct ev3_tacho_rpmsg_data *priv =
		container_of(led, struct ev3_tacho_rpmsg_data, led[led->idx]);
	struct ev3_pru_tacho_remote_data *data = priv->remote_data;

	data->pwm[led->idx] = value;
}

static void ev3_pru_led_init_one(struct ev3_tacho_rpmsg_data *priv,
				 enum ev3_pru_pwm pwm)
{
	struct device *dev = &priv->rpdev->dev;
	int ret;

	snprintf(priv->led[pwm].name, 30, "led%d:%s:brick-status",
		 pwm < 2 ? 0 : 1,
		 ((pwm & 0x1) ^ ((pwm & 0x2) >> 1)) ? "green" : "red");
	priv->led[pwm].idx = pwm;
	priv->led[pwm].cdev.name = priv->led[pwm].name;
	priv->led[pwm].cdev.default_trigger = "mmc0";
	priv->led[pwm].cdev.brightness_set = ev3_pru_led_brightness_set;

	ret = devm_led_classdev_register(dev, &priv->led[pwm].cdev);
	if (ret < 0) {
		dev_warn(dev, "Failed to register led %d (%d)\n", pwm, ret);
	}
}

static int ev3_pru_tacho_get_freq(struct ev3_pru_tacho_remote_data *data,
				  enum ev3_pru_tacho index)
{
	s32 head = data->head[index];
	s32 tail;
	s32 head_pos, tail_pos;
	u32 head_time, tail_time;
	u32 x = 0;

	head_pos = data->position[index][head];
	head_time = data->timestamp[index][head];

	do {
		/*
		 * tacho counts are not equidistant, so we need to use multiple
		 * of 4 to get accurate values
		 */
		x += 4;

		tail = (head - x) & (EV3_PRU_TACHO_RING_BUF_SIZE - 1);

		tail_pos = data->position[index][tail];
		tail_time = data->timestamp[index][tail];

		if (head_pos == tail_pos)
			return 0;

		/*
		 * we need delta_t to be >= 20ms to be reasonably accurate.
		 * timer is 24MHz, thus * 3 / 125 converts to ns
		 */
		if (head_time - tail_time >= 20 * NSEC_PER_MSEC * 3 / 125)
			break;
	} while (x < 64);

	/* avoid divide by 0 - motor probably hasn't moved yet */
	if (head_time == tail_time)
		return 0;

	/* timer is 24MHz */
	return div_s64((s64)(head_pos - tail_pos) * 24000000,
			head_time - tail_time);
	
}

static irqreturn_t ev3_pru_tacho_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct ev3_tacho_rpmsg_data *priv = iio_priv(indio_dev);
	struct ev3_pru_tacho_remote_data *data = priv->remote_data;
	s32 buffer[8];
	unsigned long scan_mask = indio_dev->active_scan_mask ?
				 *indio_dev->active_scan_mask : 0;
	int i = 0;

	if (scan_mask & BIT(0))
		buffer[i++] = data->position[0][data->head[0]];
	if (scan_mask & BIT(1))
		buffer[i++] = ev3_pru_tacho_get_freq(data, 0);
	if (scan_mask & BIT(2))
		buffer[i++] = data->position[1][data->head[1]];
	if (scan_mask & BIT(3))
		buffer[i++] = ev3_pru_tacho_get_freq(data, 1);
	if (scan_mask & BIT(4))
		buffer[i++] = data->position[2][data->head[2]];
	if (scan_mask & BIT(5))
		buffer[i++] = ev3_pru_tacho_get_freq(data, 2);
	if (scan_mask & BIT(6))
		buffer[i++] = data->position[3][data->head[3]];
	if (scan_mask & BIT(7))
		buffer[i++] = ev3_pru_tacho_get_freq(data, 3);

	iio_push_to_buffers(indio_dev, buffer);
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static int ev3_pru_tacho_read_raw(struct iio_dev *indio_dev,
				  const struct iio_chan_spec *chan,
				  int *val, int *val2, long mask)
{
	struct ev3_tacho_rpmsg_data *priv = iio_priv(indio_dev);
	struct ev3_pru_tacho_remote_data *data = priv->remote_data;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		switch (chan->type) {
		case IIO_COUNT:
			*val = data->position[chan->channel][data->head[chan->channel]];
			return IIO_VAL_INT;
		default:
			break;
		}
		break;
	case IIO_CHAN_INFO_PROCESSED:
		switch (chan->type) {
		case IIO_FREQUENCY:
			/*
			 * During a long preemption, the PRU would overwrite the
			 * older entries.
			 */
			scoped_guard(preempt)
				*val = ev3_pru_tacho_get_freq(data, chan->channel);
			return IIO_VAL_INT;
		default:
			break;
		}
		break;
	}

	return -EINVAL;
}

#define EV3_PRU_IIO_MOTOR(n) {						\
		.type = IIO_COUNT,					\
		.indexed = 1,						\
		.channel = EV3_PRU_TACHO_##n,				\
		.scan_index = EV3_PRU_TACHO_##n * 2,			\
		.scan_type = {						\
			.sign = 's',					\
			.realbits = 32,					\
			.storagebits = 32,				\
		},							\
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
		.datasheet_name = "Motor##n",				\
	},								\
	{								\
		.type = IIO_FREQUENCY,					\
		.indexed = 1,						\
		.channel = EV3_PRU_TACHO_##n,				\
		.scan_index = EV3_PRU_TACHO_##n * 2 + 1,		\
		.scan_type = {						\
			.sign = 's',					\
			.realbits = 32,					\
			.storagebits = 32,				\
		},							\
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),	\
		.datasheet_name = "Motor##n",				\
	}

static const struct iio_chan_spec ev3_tacho_rpmsg_channels[] = {
	EV3_PRU_IIO_MOTOR(A),
	EV3_PRU_IIO_MOTOR(B),
	EV3_PRU_IIO_MOTOR(C),
	EV3_PRU_IIO_MOTOR(D),
};

static const struct iio_info ev3_pru_tacho_iio_info = {
	.read_raw = ev3_pru_tacho_read_raw,
};

static void ev3_tacho_rpmsg_put_node(void *data)
{
	struct device *dev = data;
	struct device_node *np = dev->of_node;

	device_set_node(dev, NULL);
	of_node_put(np);
}

/*
 * The PRU announces this channel at runtime, so the rpmsg core does not link it
 * to the device tree. The output ports and motors look up their IIO channels
 * through the node, and the node has the LED GPIOs.
 */
static int ev3_tacho_rpmsg_set_node(struct device *dev)
{
	struct device_node *np;

	if (dev->of_node)
		return 0;

	np = of_find_compatible_node(NULL, NULL, "ev3dev,ev3-pru-tacho");
	if (!np)
		return -ENODEV;

	device_set_node(dev, of_fwnode_handle(np));

	return devm_add_action_or_reset(dev, ev3_tacho_rpmsg_put_node, dev);
}

static int ev3_tacho_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct ev3_pru_tacho_msg msg = { .type = EV3_PRU_TACHO_MSG_DATA_ADDR };
	struct device *dev = &rpdev->dev;
	struct iio_dev *indio_dev;
	struct ev3_tacho_rpmsg_data *priv;
	struct gpio_descs *pwm_gpios;
	int i, ret;

	dev_info(dev, "new channel: 0x%x -> 0x%x!\n", rpdev->src, rpdev->dst);

	ret = ev3_tacho_rpmsg_set_node(dev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "no device tree node\n");

	indio_dev = devm_iio_device_alloc(dev, sizeof(*priv));
	if (!indio_dev)
		return -ENOMEM;

	priv = iio_priv(indio_dev);
	priv->indio_dev = indio_dev;
	priv->rpdev = rpdev;

	indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
	indio_dev->name = "ev3-tacho";
	indio_dev->dev.parent = dev;
	indio_dev->info = &ev3_pru_tacho_iio_info;
	indio_dev->channels = ev3_tacho_rpmsg_channels;
	indio_dev->num_channels = ARRAY_SIZE(ev3_tacho_rpmsg_channels);

	init_completion(&priv->completion);
	spin_lock_init(&priv->busy_lock);

	dev_set_drvdata(dev, priv);

	ret = rpmsg_send(rpdev->ept, &msg, sizeof(msg));
	if (ret < 0)
		return ret;

	ret = wait_for_completion_timeout(&priv->completion,
					  msecs_to_jiffies(1000));
	if (ret == 0)
		return dev_err_probe(dev, -ETIMEDOUT, "no reply from PRU\n");

	priv->remote_data = devm_ioremap(dev, priv->last_value,
					 sizeof(struct ev3_pru_tacho_remote_data));
	if (!priv->remote_data)
		return -ENOMEM;

	memset_io(priv->remote_data, 0, sizeof(struct ev3_pru_tacho_remote_data));

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev, NULL,
					&ev3_pru_tacho_trigger_handler, NULL);
	if (ret) {
		dev_err(dev, "Failed to setup triggered buffer.\n");
		return ret;
	}

	hrtimer_setup(&priv->timer, ev3_pru_tacho_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD);

	priv->trig = devm_iio_trigger_alloc(dev, "%s", dev_name(dev));
	if (!priv->trig)
		return -ENOMEM;

	priv->trig->ops = &ev3_pru_tacho_trigger_ops;
	iio_trigger_set_drvdata(priv->trig, priv);

	ret = devm_iio_trigger_register(dev, priv->trig);
	if (ret < 0)
		return ret;

	/* Consumers start the buffer as soon as the device is registered. */
	ret = iio_trigger_set_immutable(indio_dev, priv->trig);
	if (ret < 0)
		return ret;

	ret = iio_device_register(indio_dev);
	if (ret < 0)
		return ret;

	pwm_gpios = devm_gpiod_get_array(dev, "pwm", GPIOD_OUT_LOW);
	if (IS_ERR(pwm_gpios))
		dev_warn(dev, "Failed to get pwm gpios (%ld)\n",
			 PTR_ERR(pwm_gpios));
	else
		for (i = 0; i < NUM_EV3_PRU_PWM; i++)
			ev3_pru_led_init_one(priv, i);

	rcu_assign_pointer(ev3_pru_tacho_data, priv->remote_data);

	return 0;
}

static void ev3_tacho_rpmsg_remove(struct rpmsg_device *rpdev)
{
	struct device *dev = &rpdev->dev;
	struct ev3_tacho_rpmsg_data *priv = dev_get_drvdata(dev);

	RCU_INIT_POINTER(ev3_pru_tacho_data, NULL);
	synchronize_rcu();

	/*
	 * Need to manually call this now to prevent crash. If we don't rproc
	 * device can be removed before iio device while we are still receiving
	 * rpmsg callbacks. By forcing iio removal here, all buffers will be
	 * removed and the PRU will be instructed to stop sending messages. This
	 * also stops the timer.
	 */
	iio_device_unregister(priv->indio_dev);

	dev_info(&rpdev->dev, "rpmsg sample client driver is removed\n");
}

static struct rpmsg_device_id ev3_tacho_rpmsg_id_table[] = {
	{ .name	= "ev3-tacho-rpmsg" },
	{ },
};
MODULE_DEVICE_TABLE(rpmsg, ev3_tacho_rpmsg_id_table);

static struct of_device_id ev3_tacho_of_id_table[] = {
	{ .compatible = "ev3dev,ev3-pru-tacho" },
	{ },
};
MODULE_DEVICE_TABLE(of, ev3_tacho_of_id_table);

/*
 * The channel is created in the interrupt thread that handles messages from the
 * PRU. Probe waits for such a message, so it has to run in another thread.
 */
static struct rpmsg_driver ev3_tacho_rpmsg_client = {
	.drv.probe_type		= PROBE_PREFER_ASYNCHRONOUS,
	.drv.name		= KBUILD_MODNAME,
	.drv.of_match_table	= ev3_tacho_of_id_table,
	.id_table		= ev3_tacho_rpmsg_id_table,
	.probe			= ev3_tacho_rpmsg_probe,
	.callback		= ev3_tacho_rpmsg_cb,
	.remove			= ev3_tacho_rpmsg_remove,
};
module_rpmsg_driver(ev3_tacho_rpmsg_client);

MODULE_DESCRIPTION("PRU driver for LEGO MINDSTORMS EV3");
MODULE_AUTHOR("David Lechner <david@lechnology.com>");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("rpmsg:ev3-tacho-rpmsg");
