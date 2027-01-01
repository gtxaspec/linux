# SPDX-License-Identifier: GPL-2.0
obj-$(CONFIG_CRYPTO_DEV_INGENIC_HASH) += ingenic-hash.o
obj-$(CONFIG_CRYPTO_DEV_INGENIC_AES) += ingenic-aes.o
obj-$(CONFIG_CRYPTO_DEV_INGENIC_DES) += ingenic-des.o
obj-$(CONFIG_CRYPTO_DEV_INGENIC_RSA) += ingenic-rsa.o
obj-$(CONFIG_CRYPTO_DEV_INGENIC_JZLZMA) += ingenic-jzlzma.o
# the check of the stream is what a run mostly takes
CFLAGS_ingenic-jzlzma.o += -O2
obj-$(CONFIG_CRYPTO_DEV_INGENIC_COMMON) += ingenic-crypto.o
