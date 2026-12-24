/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __EV3_PRU_H
#define __EV3_PRU_H

#include <linux/kconfig.h>
#include <linux/types.h>

struct iio_dev;

#if IS_REACHABLE(CONFIG_LEGOEV3_PRU)
void ev3_pru_tacho_set_busy(struct iio_dev *indio_dev, unsigned int channel,
			    bool busy);
bool ev3_pru_tacho_get_count(unsigned int channel, s32 *count);
#else
static inline void ev3_pru_tacho_set_busy(struct iio_dev *indio_dev,
					  unsigned int channel, bool busy)
{
}

static inline bool ev3_pru_tacho_get_count(unsigned int channel, s32 *count)
{
	return false;
}
#endif

#endif /* __EV3_PRU_H */
