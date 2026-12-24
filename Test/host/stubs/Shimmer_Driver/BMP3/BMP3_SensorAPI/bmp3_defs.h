/*
 * Host-test stub for Bosch's BMP3 sensor API (Shimmer3R).
 *
 * Real header: shimmer3r-firmware
 * LogAndStream_Shimmer3R/Shimmer_Driver/BMP3/BMP3_SensorAPI/bmp3_defs.h.
 * Only the two oversampling settings Configuration/shimmer_config.c uses.
 */
#ifndef HOST_TEST_STUB_BMP3_DEFS_H
#define HOST_TEST_STUB_BMP3_DEFS_H

#include <stdint.h>

#define BMP3_NO_OVERSAMPLING  UINT8_C(0x00)
#define BMP3_OVERSAMPLING_32X UINT8_C(0x05)

#endif /* HOST_TEST_STUB_BMP3_DEFS_H */
