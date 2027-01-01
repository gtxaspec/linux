/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_INGENIC_JZLZMA_H
#define __LINUX_SOC_INGENIC_JZLZMA_H

#include <linux/types.h>

/*
 * Unpack a JZLZMA blob (dictionary size, unpacked size, bit-packed stream)
 * with the SoC's engine. Both buffers are physical addresses of RAM that has
 * struct pages and lies in the linear map, reserved memory included.
 *
 * @src and @dst must be aligned to INGENIC_JZLZMA_ALIGN, and @dst_size must hold the
 * unpacked size rounded up to it: the engine writes whole words past the end.
 * @src_len must be the exact length of the blob, or the engine stalls.
 * The unpacked size has to be at least 8 bytes. @dst is written on failure too.
 * -EBADMSG is a stream that the engine must not be given. The stream is read
 * by the CPU first and then by the engine: nothing may change it in between.
 *
 * Sleeps. Returns -ENODEV while no engine is bound, -EBUSY while the engine's
 * clock, which other hardware shares, is not at a rate it works at.
 */
#define INGENIC_JZLZMA_ALIGN	128

int ingenic_jzlzma_decompress(phys_addr_t dst, size_t dst_size,
			      phys_addr_t src, size_t src_len,
			      size_t *out_len);

#endif
