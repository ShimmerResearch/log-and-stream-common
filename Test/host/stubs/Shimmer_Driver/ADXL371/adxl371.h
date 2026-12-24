/*
 * Host-test stub for the ADXL371 driver (Shimmer3R).
 *
 * Real header: shimmer3r-firmware
 * LogAndStream_Shimmer3R/Shimmer_Driver/ADXL371/adxl371.h.
 * Configuration/shimmer_config.c includes it for the output data rates, which
 * are what the configuration's altAccelRate holds, so they are mirrored
 * exactly.
 */
#ifndef HOST_TEST_STUB_ADXL371_H
#define HOST_TEST_STUB_ADXL371_H

enum adxl371_odr
{
  ADXL371_ODR_320HZ,
  ADXL371_ODR_640HZ,
  ADXL371_ODR_1280HZ,
  ADXL371_ODR_2560HZ,
  ADXL371_ODR_5120HZ
};

#endif /* HOST_TEST_STUB_ADXL371_H */
