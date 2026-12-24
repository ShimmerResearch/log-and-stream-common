/*
 * Host-test stub for Bosch's BMP5 sensor API (Shimmer3R).
 *
 * Real header: shimmer3r-firmware
 * LogAndStream_Shimmer3R/Shimmer_Driver/BMP5/BMP5_SensorAPI/bmp5_defs.h.
 * Only the oversampling setting Configuration/shimmer_config.c uses.
 */
#ifndef HOST_TEST_STUB_BMP5_DEFS_H
#define HOST_TEST_STUB_BMP5_DEFS_H

#include <stdint.h>

#define BMP5_OVERSAMPLING_128X UINT8_C(0x07)

#endif /* HOST_TEST_STUB_BMP5_DEFS_H */
