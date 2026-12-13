/*
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Adapted from governor_gpubw_mon.c:
 * Copyright (c) 2014-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/math64.h>
#include <linux/msm_adreno_devfreq.h>
#include <linux/of.h>
#include <linux/slab.h>
#include "governor.h"
#include "adreno_tz.h"

#define HIST 5
#define TARGET 80
#define CAP 75
#define WAIT_THRESHOLD 10
#define BW_STEP 160
#define LONG_FLOOR 50000

static unsigned int norm_ab_max = 300;

static void gpubw_update_cutoff(struct devfreq_msm_adreno_tz_data *priv,
		unsigned int maximum)
{
	unsigned int i;

	priv->bus.max = maximum;
	for (i = 0; i < priv->bus.num; i++) {
		priv->bus.up[i] = div_s64((s64)priv->bus.p_up[i] * maximum, 100);
		priv->bus.down[i] = div_s64((s64)priv->bus.p_down[i] * maximum, 100);
	}
}

static ssize_t cur_ab_show(struct device *dev, struct device_attribute *attr,
		char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *profile = container_of(df->profile,
			struct msm_busmon_extended_profile, profile);

	return sysfs_emit(buf, "%lu\n", profile->ab_mbytes);
}

static ssize_t sampling_interval_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *profile = container_of(df->profile,
			struct msm_busmon_extended_profile, profile);

	return sysfs_emit(buf, "%u\n", profile->sampling_ms);
}

static ssize_t sampling_interval_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *profile = container_of(df->profile,
			struct msm_busmon_extended_profile, profile);
	u32 value;
	int ret = kstrtou32(buf, 0, &value);

	if (ret)
		return ret;
	mutex_lock(&df->lock);
	profile->sampling_ms = value;
	mutex_unlock(&df->lock);
	return count;
}

static DEVICE_ATTR_RW(sampling_interval);
static DEVICE_ATTR_RO(cur_ab);

static struct attribute *gpubw_attrs[] = {
	&dev_attr_sampling_interval.attr,
	&dev_attr_cur_ab.attr,
	NULL,
};

static const struct attribute_group gpubw_attr_group = {
	.attrs = gpubw_attrs,
};

static void gpubw_reset(struct devfreq_msm_adreno_tz_data *priv)
{
	priv->bus.total_time = 0;
	priv->bus.gpu_time = 0;
	priv->bus.ram_time = 0;
	priv->bus.ram_wait = 0;
}

static int gpubw_target(struct devfreq *df, unsigned long *freq)
{
	struct devfreq_msm_adreno_tz_data *priv = df->data;
	struct msm_busmon_extended_profile *profile = container_of(df->profile,
			struct msm_busmon_extended_profile, profile);
	struct devfreq_dev_status *stats = &df->last_status;
	struct xstats bus = {};
	u64 maximum, cycles, wait, gpu, ab;
	unsigned int level;
	int ret, active;

	if (!priv)
		return -ENODEV;
	stats->private_data = &bus;
	ret = devfreq_update_stats(df);
	stats->private_data = NULL;
	if (ret)
		return ret;
	*freq = stats->current_frequency;
	for (level = 0; level < df->profile->max_state; level++)
		if (df->profile->freq_table[level] == *freq)
			break;
	if (level == df->profile->max_state)
		return -EINVAL;

	priv->bus.total_time += stats->total_time;
	priv->bus.gpu_time += stats->busy_time;
	priv->bus.ram_time += bus.ram_time;
	priv->bus.ram_wait += bus.ram_wait;
	if (!priv->bus.total_time || priv->bus.total_time < profile->sampling_ms)
		return 0;

	maximum = div64_u64(priv->bus.ram_time, priv->bus.total_time);
	cycles = div64_u64(priv->bus.ram_time + priv->bus.ram_wait,
			priv->bus.total_time);
	wait = !priv->bus.ram_wait ? 0 : !priv->bus.ram_time ? 100 :
		div64_u64(priv->bus.ram_wait * 100, priv->bus.ram_time);
	gpu = div64_u64(priv->bus.gpu_time * 100, priv->bus.total_time);

	if (maximum > priv->bus.max && priv->bus.floating) {
		gpubw_update_cutoff(priv, min_t(u64, maximum, U32_MAX));
		profile->flag = DEVFREQ_FLAG_FAST_HINT;
	} else {
		cycles = div64_u64(cycles * 100, TARGET);
		active = clamp_t(int, priv->bus.index[level] + bus.mod,
				0, priv->bus.num - 1);
		if ((cycles > priv->bus.up[active] || wait > WAIT_THRESHOLD) && gpu > CAP)
			profile->flag = DEVFREQ_FLAG_FAST_HINT;
		else if (cycles < priv->bus.down[active] && level)
			profile->flag = DEVFREQ_FLAG_SLOW_HINT;
	}

	ab = div64_u64(priv->bus.ram_time, priv->bus.total_time);
	if (priv->bus.width) {
		profile->ab_mbytes = roundup((ab * priv->bus.width * 1000000ULL) >> 20,
				(u64)BW_STEP);
	} else if (profile->flag) {
		norm_ab_max = max_t(u64, norm_ab_max, ab);
		profile->percent_ab = div64_u64(ab * 100, norm_ab_max);
	}
	gpubw_reset(priv);
	return 0;
}

static void gpubw_free(struct devfreq_msm_adreno_tz_data *priv)
{
	kfree(priv->bus.up);
	priv->bus.up = NULL;
	kfree(priv->bus.down);
	priv->bus.down = NULL;
	kfree(priv->bus.p_up);
	priv->bus.p_up = NULL;
	kfree(priv->bus.p_down);
	priv->bus.p_down = NULL;
}

static int gpubw_start(struct devfreq *df)
{
	struct msm_busmon_extended_profile *profile = container_of(df->profile,
			struct msm_busmon_extended_profile, profile);
	struct devfreq_msm_adreno_tz_data *priv = profile->private_data;
	u32 previous = 2 * HIST;
	unsigned int i;
	int ret;

	if (!priv || !priv->bus.num || !priv->bus.ib[priv->bus.num - 1])
		return -EINVAL;
	priv->bus.up = kcalloc(priv->bus.num, sizeof(*priv->bus.up), GFP_KERNEL);
	priv->bus.down = kcalloc(priv->bus.num, sizeof(*priv->bus.down), GFP_KERNEL);
	priv->bus.p_up = kcalloc(priv->bus.num, sizeof(*priv->bus.p_up), GFP_KERNEL);
	priv->bus.p_down = kcalloc(priv->bus.num, sizeof(*priv->bus.p_down), GFP_KERNEL);
	if (!priv->bus.up || !priv->bus.down || !priv->bus.p_up || !priv->bus.p_down) {
		ret = -ENOMEM;
		goto free;
	}
	for (i = 0; i < priv->bus.num; i++) {
		u32 percent = div64_u64(100 * priv->bus.ib[i], priv->bus.ib[priv->bus.num - 1]);

		priv->bus.p_up[i] = max_t(int, (int)percent - HIST, 0);
		priv->bus.p_down[i] = max_t(int, (int)previous - 2 * HIST, 0);
		previous = percent;
	}
	priv->bus.p_down[0] = 0;
	if (priv->bus.num > 1)
		priv->bus.p_down[1] = max_t(s32, priv->bus.p_down[1], 2 * HIST);
	priv->bus.p_up[priv->bus.num - 1] = 100;
	gpubw_update_cutoff(priv, priv->bus.max);
	gpubw_reset(priv);
	norm_ab_max = 300;
	profile->sampling_ms = LONG_FLOOR;
	ret = sysfs_create_group(&df->dev.kobj, &gpubw_attr_group);
	if (ret)
		goto free;
	df->data = priv;
	return 0;
free:
	gpubw_free(priv);
	return ret;
}

static int gpubw_event(struct devfreq *df, unsigned int event, void *data)
{
	if (!of_device_is_compatible(df->dev.parent->of_node, "qcom,kgsl-busmon"))
		return -EINVAL;
	switch (event) {
	case DEVFREQ_GOV_START:
		return gpubw_start(df);
	case DEVFREQ_GOV_STOP:
		if (df->data) {
			sysfs_remove_group(&df->dev.kobj, &gpubw_attr_group);
			gpubw_free(df->data);
			df->data = NULL;
		}
		return 0;
	case DEVFREQ_GOV_SUSPEND:
		if (df->data)
			gpubw_reset(df->data);
		return 0;
	default:
		return 0;
	}
}

static struct devfreq_governor gpubw_gov = {
	.name = "gpubw_mon",
	.flags = DEVFREQ_GOV_FLAG_IRQ_DRIVEN,
	.get_target_freq = gpubw_target,
	.event_handler = gpubw_event,
};

/* The bus devfreq owns its allocations across GPU governor switches. */
void adreno_gpubw_reset(struct devfreq *df)
{
	struct msm_busmon_extended_profile *profile;

	if (!df)
		return;
	mutex_lock(&df->lock);
	if (df->governor == &gpubw_gov && df->data) {
		profile = container_of(df->profile,
			struct msm_busmon_extended_profile, profile);
		gpubw_reset(df->data);
		profile->flag = 0;
	}
	mutex_unlock(&df->lock);
}

int adreno_gpubw_register(void)
{
	return devfreq_add_governor(&gpubw_gov);
}

void adreno_gpubw_unregister(void)
{
	WARN_ON(devfreq_remove_governor(&gpubw_gov));
}
