/*
 * shimmer_config_load.h
 *
 * Whether InfoMem holds a configuration that can be used: the decision
 * ShimConfig_readRam() makes before it falls back to the defaults. Apart from
 * shimmer_config.c, which needs the sensor drivers, so the host tests can run
 * it.
 */

#ifndef SHIMMER_CONFIG_LOAD_H
#define SHIMMER_CONFIG_LOAD_H

#include <stdbool.h>
#include <stdint.h>

/* Reads the stored configuration, size bytes from InfoMem address 0, into raw.
 * Returns false if there is none to use: InfoMem never written or erased (the
 * sensors byte at sensors1Offset blank, or the sampling-rate word at
 * rateOffset zero), or a word that failed to read (on Shimmer3R, a settings
 * save cut by a power cut: InfoMem_read() then reports INFOMEM_READ_ERROR and
 * the bytes read as 0xFF, DEV-699; Shimmer3's InfoMem_read() returns 1 for a
 * good read, and its result is not used). The caller then sets the
 * defaults. */
bool ShimConfigLoad_fromInfoMem(uint8_t *raw, uint16_t size, uint16_t sensors1Offset, uint16_t rateOffset);

#endif /* SHIMMER_CONFIG_LOAD_H */
