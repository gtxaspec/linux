/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_INGENIC_A1_VPU_H
#define __LINUX_SOC_INGENIC_A1_VPU_H

/*
 * Held for as long as the A1's decoder clock is on, and for as long as its
 * JPEG encoder works. lock() sleeps, unlock() can be called from any context.
 */
void ingenic_a1_vpu_lock(void);
void ingenic_a1_vpu_unlock(void);

#endif
