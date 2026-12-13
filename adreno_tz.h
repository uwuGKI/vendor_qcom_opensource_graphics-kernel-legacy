/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef KGSL_LEGACY_ADRENO_TZ_H
#define KGSL_LEGACY_ADRENO_TZ_H

struct devfreq;

int adreno_tz_register(void);
void adreno_tz_unregister(void);
int adreno_gpubw_register(void);
void adreno_gpubw_unregister(void);
void adreno_gpubw_reset(struct devfreq *df);

#endif
