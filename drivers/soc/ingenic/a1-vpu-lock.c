// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic A1: the video decoder and the JPEG encoder take turns
 *
 * A JPEG job that runs while the decoder's clock is on leaves the decoder's
 * bus side broken: the next access to a decoder register stops the SoC.
 */

#include <linux/export.h>
#include <linux/semaphore.h>
#include <linux/soc/ingenic/a1-vpu.h>

/* A semaphore, as it is released from another context than it is taken in */
static DEFINE_SEMAPHORE(a1_vpu_sem, 1);

void ingenic_a1_vpu_lock(void)
{
	down(&a1_vpu_sem);
}
EXPORT_SYMBOL_GPL(ingenic_a1_vpu_lock);

void ingenic_a1_vpu_unlock(void)
{
	up(&a1_vpu_sem);
}
EXPORT_SYMBOL_GPL(ingenic_a1_vpu_unlock);
