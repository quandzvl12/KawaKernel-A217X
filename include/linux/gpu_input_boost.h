/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_GPU_INPUT_BOOST_H
#define _LINUX_GPU_INPUT_BOOST_H

#include <linux/types.h>

int gpex_clock_input_boost(bool enable, unsigned int target_khz);

#endif /* _LINUX_GPU_INPUT_BOOST_H */
