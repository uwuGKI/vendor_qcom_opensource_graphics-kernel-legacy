// SPDX-License-Identifier: GPL-2.0-only
/*
 * SDM845 routing and BCM conversion based on the 5.15 KGSL RPMh builder.
 * Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <asm/unaligned.h>
#include <linux/device.h>
#include <linux/interconnect.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <platform/soc/qcom/cmd-db.h>
#include <soc/qcom/of_common.h>
#include <platform/soc/qcom/tcs.h>

#include "kgsl_bus.h"

static int read_ddr_levels(struct device_node *node, const char *name,
		u32 *levels, size_t capacity)
{
	int count = of_property_count_u32_elems(node, name);
	int ret;

	if (count < 0)
		return count;
	if (count < 2 || count > capacity)
		return -EINVAL;

	ret = of_property_read_u32_array(node, name, levels, count);
	if (ret)
		return ret;
	if (levels[0] || !levels[1])
		return -EINVAL;

	return count;
}

int kgsl_legacy_ddr_levels(struct device_node *node, u32 *levels,
		size_t capacity)
{
	int ddr = of_fdt_get_ddrtype();
	char name[32];

	if (ddr >= 0) {
		snprintf(name, sizeof(name), "qcom,bus-table-ddr%d", ddr);
		if (of_find_property(node, name, NULL))
			return read_ddr_levels(node, name, levels, capacity);
	}

	return read_ddr_levels(node, "qcom,bus-table-ddr", levels, capacity);
}

struct icc_path *kgsl_legacy_ddr_path_get(struct device *dev)
{
	struct icc_path *path = of_icc_get(dev, "gpu_icc_path");

	return path ? path : ERR_PTR(-ENODEV);
}

int kgsl_legacy_ddr_vote(struct icc_path *path, u32 avg, u32 peak)
{
	if (IS_ERR_OR_NULL(path))
		return path ? PTR_ERR(path) : -ENODEV;

	/* The GPU bandwidth properties and the ICC API both use kB/s. */
	return icc_set_bw(path, avg, peak);
}

struct bcm_route {
	const char *name;
	u8 bus_width;
	bool acv;
};

/* GFX3D -> LLCC -> EBI and GFX3D -> MEM_NOC_SNOC -> SNOC_CNOC. */
static const struct bcm_route a630_ddr[] = {
	{ .name = "SH0", .bus_width = 16 },
	{ .name = "MC0", .bus_width = 4 },
	{ .name = "ACV", .bus_width = 4, .acv = true },
};

static const struct bcm_route a630_cnoc[] = {
	{ .name = "SH2", .bus_width = 8 },
	{ .name = "SN15", .bus_width = 8 },
	{ .name = "SN3", .bus_width = 8 },
};

struct bcm_aux {
	__le32 unit;
	__le16 width;
	u8 vcd;
	u8 reserved;
};

struct bcm_vote {
	u32 address;
	u32 unit;
	u16 width;
	u8 vcd;
	const struct bcm_route *route;
};

static int bcm_lookup(struct device *dev, const struct bcm_route *route,
		struct bcm_vote *vote)
{
	const struct bcm_aux *aux;
	size_t len;

	aux = cmd_db_read_aux_data(route->name, &len);
	if (IS_ERR(aux))
		return dev_err_probe(dev, PTR_ERR(aux), "%s cmd-db lookup\n",
				route->name);
	if (!aux || len < sizeof(*aux) ||
			cmd_db_read_slave_id(route->name) != CMD_DB_HW_BCM)
		return dev_err_probe(dev, -EINVAL, "%s BCM metadata\n", route->name);

	vote->address = cmd_db_read_addr(route->name);
	vote->unit = get_unaligned_le32(&aux->unit);
	vote->width = get_unaligned_le16(&aux->width);
	vote->vcd = aux->vcd;
	vote->route = route;

	if (!vote->address || (vote->address & 3) || vote->vcd >= 16 ||
			(!route->acv && (!vote->unit || !vote->width)))
		return dev_err_probe(dev, -EINVAL, "%s BCM parameters\n",
				route->name);
	return 0;
}

static u32 bcm_command(const struct bcm_vote *vote, bool commit, u32 peak)
{
	u64 value;

	if (vote->route->acv)
		return BCM_TCS_CMD(commit, !!peak, 0, peak ? BIT(3) : 0);
	if (!peak)
		return BCM_TCS_CMD(commit, false, 0, 0);

	/* GMU tables carry peak bandwidth only. Convert to bytes/s first. */
	value = div_u64((u64)peak * 1000 * vote->width, vote->route->bus_width);
	value = div_u64(value, vote->unit);
	value = clamp_t(u64, value, 1, BCM_TCS_CMD_VOTE_MASK);

	return BCM_TCS_CMD(commit, true, 0, (u32)value);
}

int kgsl_legacy_a630_tcs(struct device *dev, bool cnoc, const u32 *levels,
		size_t level_count, u32 *addresses, size_t capacity, u32 *commands,
		u32 *wait_mask)
{
	const struct bcm_route *route = cnoc ? a630_cnoc : a630_ddr;
	const size_t count = cnoc ? ARRAY_SIZE(a630_cnoc) : ARRAY_SIZE(a630_ddr);
	struct bcm_vote votes[ARRAY_SIZE(a630_ddr)];
	size_t i, j;
	int ret;

	static_assert(ARRAY_SIZE(a630_cnoc) <= ARRAY_SIZE(a630_ddr), "BCM capacity");
	if (capacity < count || !level_count || levels[0])
		return -EINVAL;

	/* Preserve the topology order within each VCD. */
	for (i = 0; i < count; i++) {
		struct bcm_vote vote;

		ret = bcm_lookup(dev, &route[i], &vote);
		if (ret)
			return ret;
		for (j = i; j && votes[j - 1].vcd > vote.vcd; j--)
			votes[j] = votes[j - 1];
		votes[j] = vote;
	}

	*wait_mask = 0;
	for (i = 0; i < count; i++) {
		bool commit = i == count - 1 || votes[i].vcd != votes[i + 1].vcd;

		if (commit)
			*wait_mask |= BIT(i);
		addresses[i] = votes[i].address;
		for (j = 0; j < level_count; j++)
			commands[j * capacity + i] = bcm_command(&votes[i], commit, levels[j]);
	}

	return count;
}
