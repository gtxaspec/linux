/* SPDX-License-Identifier: GPL-2.0 */
#ifndef INGENIC_CRYPTO_H
#define INGENIC_CRYPTO_H

#include <linux/mutex.h>

/*
 * Taken around every access to an engine: with two engines running at the
 * same time (a DMA run of the hash and of the AES engine, for instance) the
 * SoC stops, so the engines of the same SoC are used one at a time.
 */
extern struct mutex ingenic_crypto_lock;

#endif
