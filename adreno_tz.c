/*
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Adapted from governor_msm_adreno_tz.c:
 * Copyright (c) 2010-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/dma-mapping.h>
#include <linux/math64.h>
#include <linux/msm_adreno_devfreq.h>
#include <linux/of.h>
#include <platform/linux/qcom_scm.h>
#include <linux/qtee_shmbridge.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <soc/qcom/qseecom_scm.h>
#include "governor.h"
#include "adreno_tz.h"

#define ADRENO_TZ_UPDATE_V2 0x0a
#define ADRENO_TZ_UPDATE_CA_V2 0x0d

static struct devfreq *adreno_tz_active;
static DEFINE_SPINLOCK(adreno_tz_stats_lock);
static u64 adreno_tz_total, adreno_tz_relative_busy;
static u64 adreno_tz_suspend_start, adreno_tz_suspend_time;

static ssize_t gpu_load_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	u64 load = 0;

	spin_lock(&adreno_tz_stats_lock);
	if (adreno_tz_total)
		load = div64_u64(adreno_tz_relative_busy * 100, adreno_tz_total);
	adreno_tz_total = 0;
	adreno_tz_relative_busy = 0;
	spin_unlock(&adreno_tz_stats_lock);
	return sysfs_emit(buf, "%llu\n", load);
}

static ssize_t suspend_time_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	u64 now = ktime_to_ms(ktime_get()), elapsed;

	spin_lock(&adreno_tz_stats_lock);
	elapsed = adreno_tz_suspend_time;
	adreno_tz_suspend_time = 0;
	if (adreno_tz_suspend_start) {
		elapsed += now - adreno_tz_suspend_start;
		adreno_tz_suspend_start = now;
	}
	spin_unlock(&adreno_tz_stats_lock);
	return sysfs_emit(buf, "%llu\n", elapsed);
}

static DEVICE_ATTR_RO(gpu_load);
static DEVICE_ATTR_RO(suspend_time);

static struct attribute *adreno_tz_attrs[] = {
	&dev_attr_gpu_load.attr,
	&dev_attr_suspend_time.attr,
	NULL,
};

static const struct attribute_group adreno_tz_attr_group = {
	.attrs = adreno_tz_attrs,
};

static int adreno_tz_update(unsigned int level, s64 total, s64 busy,
		bool context_aware, int context_count, int *delta)
{
	struct qseecom_scm_desc desc = {
		.arginfo = context_aware ? SCM_ARGS(4) : SCM_ARGS(3),
		.args = { level, total, busy, context_count },
	};
	u32 cmd = context_aware ? ADRENO_TZ_UPDATE_CA_V2 : ADRENO_TZ_UPDATE_V2;
	int ret;

	/* This exported transport keeps SCM status separate from its payload. */
	ret = qcom_scm_qseecom_call(SCM_SIP_FNID(SCM_SVC_DCVS, cmd), &desc, true);
	if (ret)
		return ret;
	*delta = (s32)desc.ret[0];
	return 0;
}

static int adreno_tz_init_table(const u32 *table,
		size_t size, int *version)
{
	struct qtee_shm shm;
	struct device *dev;
	dma_addr_t dma;
	void *buf;
	int ret;

	if (!size || size > PAGE_SIZE)
		return -EINVAL;
	if (qtee_shmbridge_is_enabled()) {
		ret = qtee_shmbridge_allocate_shm(PAGE_ALIGN(size), &shm);
		if (ret)
			return ret;
		memset(shm.vaddr, 0, PAGE_ALIGN(size));
		memcpy(shm.vaddr, table, size);
		qtee_shmbridge_flush_shm_buf(&shm);
		ret = version ? qcom_scm_dcvs_init_v2(shm.paddr, size, version) :
			qcom_scm_dcvs_init_ca_v2(shm.paddr, size);
		qtee_shmbridge_inv_shm_buf(&shm);
		qtee_shmbridge_free_shm(&shm);
		return ret;
	}

	/* DCVS consumes a physical address, not a GPU DMA address. */
	dev = qcom_get_scm_device();
	if (!dev)
		return -EPROBE_DEFER;

	/* SCM declares this buffer RW; give it an entire private cache page. */
	buf = kzalloc(PAGE_ALIGN(size), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy(buf, table, size);
	dma = dma_map_single(dev, buf, PAGE_ALIGN(size), DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dev, dma)) {
		ret = -EIO;
	} else {
		if (dma != virt_to_phys(buf)) {
			dev_err(dev, "DCVS requires an identity DMA mapping\n");
			ret = -ERANGE;
		} else {
			ret = version ? qcom_scm_dcvs_init_v2(dma, size, version) :
				qcom_scm_dcvs_init_ca_v2(dma, size);
		}
		dma_unmap_single(dev, dma, PAGE_ALIGN(size), DMA_BIDIRECTIONAL);
	}
	kfree_sensitive(buf);
	return ret;
}

static int adreno_tz_target(struct devfreq *df, unsigned long *freq)
{
	struct devfreq_msm_adreno_tz_data *tz = df->data;
	struct devfreq_dev_status *stats = &df->last_status;
	unsigned int level;
	int delta, ret;

	ret = devfreq_update_stats(df);
	if (ret)
		return ret;
	*freq = stats->current_frequency;
	spin_lock(&adreno_tz_stats_lock);
	adreno_tz_total += stats->total_time;
	adreno_tz_relative_busy += div64_u64((u64)stats->busy_time *
		stats->current_frequency, df->profile->freq_table[0]);
	spin_unlock(&adreno_tz_stats_lock);
	tz->bin.total_time += stats->total_time;
	tz->bin.busy_time += stats->busy_time;
	if (!stats->total_time || tz->bin.total_time < 5000 || tz->bin.busy_time < 1000)
		return 0;

	for (level = 0; level < df->profile->max_state; level++)
		if (df->profile->freq_table[level] == *freq)
			break;
	if (level == df->profile->max_state)
		return -EINVAL;

	if (!tz->disable_busy_time_burst && tz->bin.busy_time > 50000)
		delta = -(int)level;
	else {
		ret = adreno_tz_update(level, tz->bin.total_time, tz->bin.busy_time,
			tz->ctxt_aware_enable,
			stats->private_data ? *(int *)stats->private_data : 0, &delta);
	}
	tz->bin.total_time = 0;
	tz->bin.busy_time = 0;
	if (ret)
		return ret;

	/* A successful SCM payload is a signed power-level delta. */
	if (delta < -(int)(df->profile->max_state - 1) ||
			delta >= (int)df->profile->max_state)
		return -ERANGE;
	level = clamp_t(int, (int)level + delta, 0, df->profile->max_state - 1);
	*freq = df->profile->freq_table[level];
	return 0;
}

static int adreno_tz_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct devfreq *df = data;
	struct msm_adreno_extended_profile *profile = container_of(df->profile,
			struct msm_adreno_extended_profile, profile);
	int ret, bus_ret = 0;

	if (event != ADRENO_DEVFREQ_NOTIFY_RETIRE && event != ADRENO_DEVFREQ_NOTIFY_IDLE)
		return NOTIFY_DONE;
	mutex_lock(&df->lock);
	ret = update_devfreq(df);
	mutex_unlock(&df->lock);
	if (profile->bus_devfreq) {
		mutex_lock(&profile->bus_devfreq->lock);
		bus_ret = update_devfreq(profile->bus_devfreq);
		mutex_unlock(&profile->bus_devfreq->lock);
	}
	return notifier_from_errno(ret ? ret : bus_ret);
}

static int adreno_tz_event(struct devfreq *df, unsigned int event, void *data)
{
	struct devfreq_msm_adreno_tz_data *tz = df->data;
	struct device *dev = df->dev.parent;
	u32 table[MSM_ADRENO_MAX_PWRLEVELS + 1] = {};
	unsigned int i;
	int ret, version;

	if (!of_device_is_compatible(dev->of_node, "qcom,kgsl-3d0"))
		return -EINVAL;

	switch (event) {
	case DEVFREQ_GOV_START:
		if (adreno_tz_active)
			return -EBUSY;
		tz = container_of(df->profile, struct msm_adreno_extended_profile,
				profile)->private_data;
		if (!tz)
			return -EINVAL;
		df->data = tz;
		if (!qcom_scm_dcvs_core_available())
			return -EOPNOTSUPP;
		table[0] = df->profile->max_state;
		if (!table[0] || table[0] > MSM_ADRENO_MAX_PWRLEVELS)
			return -EINVAL;
		for (i = 0; i < table[0]; i++)
			table[i + 1] = df->profile->freq_table[i];
		ret = adreno_tz_init_table(table, sizeof(table), &version);
		if (ret || version)
			return ret ? ret : -EPROTO;
		if (tz->ctxt_aware_enable) {
			u32 ca[] = { tz->bin.ctxt_aware_target_pwrlevel,
				tz->bin.ctxt_aware_busy_penalty };

			if (!qcom_scm_dcvs_ca_available())
				return -EOPNOTSUPP;
			ret = adreno_tz_init_table(ca, sizeof(ca), NULL);
			if (ret)
				return ret;
		}
		spin_lock(&adreno_tz_stats_lock);
		adreno_tz_total = adreno_tz_relative_busy = 0;
		adreno_tz_suspend_start = adreno_tz_suspend_time = 0;
		spin_unlock(&adreno_tz_stats_lock);
		tz->bin.total_time = tz->bin.busy_time = 0;
		adreno_gpubw_reset(container_of(df->profile,
			struct msm_adreno_extended_profile, profile)->bus_devfreq);
		ret = sysfs_create_group(&df->dev.kobj, &adreno_tz_attr_group);
		if (ret)
			return ret;
		tz->nb.notifier_call = adreno_tz_notify;
		ret = kgsl_devfreq_add_notifier(dev, &tz->nb);
		if (ret) {
			sysfs_remove_group(&df->dev.kobj, &adreno_tz_attr_group);
			return ret;
		}
		adreno_tz_active = df;
		return 0;
	case DEVFREQ_GOV_STOP:
		/* devfreq also issues STOP after a failed START. */
		if (adreno_tz_active != df)
			return 0;
		ret = kgsl_devfreq_del_notifier(dev, &tz->nb);
		if (ret)
			return ret;
		sysfs_remove_group(&df->dev.kobj, &adreno_tz_attr_group);
		adreno_gpubw_reset(container_of(df->profile,
			struct msm_adreno_extended_profile, profile)->bus_devfreq);
		adreno_tz_active = NULL;
		df->data = NULL;
		return 0;
	case DEVFREQ_GOV_SUSPEND:
		tz->bin.total_time = 0;
		tz->bin.busy_time = 0;
		ret = qcom_scm_dcvs_reset();
		if (ret)
			return ret;
		spin_lock(&adreno_tz_stats_lock);
		adreno_tz_suspend_start = ktime_to_ms(ktime_get());
		spin_unlock(&adreno_tz_stats_lock);
		return 0;
	case DEVFREQ_GOV_RESUME:
		spin_lock(&adreno_tz_stats_lock);
		if (adreno_tz_suspend_start)
			adreno_tz_suspend_time += ktime_to_ms(ktime_get()) -
				adreno_tz_suspend_start;
		adreno_tz_suspend_start = 0;
		spin_unlock(&adreno_tz_stats_lock);
		return 0;
	default:
		return 0;
	}
}

static struct devfreq_governor adreno_tz_gov = {
	.name = "msm-adreno-tz",
	.get_target_freq = adreno_tz_target,
	.event_handler = adreno_tz_event,
	.flags = DEVFREQ_GOV_FLAG_IRQ_DRIVEN,
};

int adreno_tz_register(void)
{
	int ret = adreno_gpubw_register();

	if (ret)
		return ret;
	ret = devfreq_add_governor(&adreno_tz_gov);
	if (ret)
		adreno_gpubw_unregister();
	return ret;
}

void adreno_tz_unregister(void)
{
	WARN_ON(devfreq_remove_governor(&adreno_tz_gov));
	adreno_gpubw_unregister();
}
