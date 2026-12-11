// SPDX-License-Identifier: GPL-2.0
/* The lock the Ingenic T-series crypto engines share */

#include <linux/module.h>

#include "ingenic-crypto.h"

/* serialises the engines of one SoC, see ingenic-crypto.h */
DEFINE_MUTEX(ingenic_crypto_lock);
EXPORT_SYMBOL_GPL(ingenic_crypto_lock);

MODULE_DESCRIPTION("Ingenic T-series crypto engines: shared lock");
MODULE_LICENSE("GPL");
