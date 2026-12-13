/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __KGSL_LEGACY_BUS_H
#define __KGSL_LEGACY_BUS_H

#include <linux/types.h>

struct device;
struct device_node;
struct icc_path;

int kgsl_legacy_ddr_levels(struct device_node *node, u32 *levels,
		size_t capacity);
struct icc_path *kgsl_legacy_ddr_path_get(struct device *dev);
int kgsl_legacy_ddr_vote(struct icc_path *path, u32 avg, u32 peak);
int kgsl_legacy_a630_tcs(struct device *dev, bool cnoc, const u32 *levels,
		size_t level_count, u32 *addresses, size_t capacity, u32 *commands,
		u32 *wait_mask);

#endif
