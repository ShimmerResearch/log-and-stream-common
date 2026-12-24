/*
 * Host-test stub for the ST LIS2MDL platform-independent driver (Shimmer3R).
 *
 * The real header is a git submodule of shimmer3r-firmware
 * (Shimmer_Driver/LIS2MDL/lis2mdl-pid/), and the firmware's shimmer_include.h
 * includes it. Configuration/shimmer_config.c stores these output data rates in
 * the configuration, so they are mirrored exactly, from the submodule at its
 * v2.0.0 tag - the commit shimmer3r-firmware pins.
 */
#ifndef HOST_TEST_STUB_LIS2MDL_REG_H
#define HOST_TEST_STUB_LIS2MDL_REG_H

typedef enum
{
  LIS2MDL_ODR_10Hz = 0,
  LIS2MDL_ODR_20Hz = 1,
  LIS2MDL_ODR_50Hz = 2,
  LIS2MDL_ODR_100Hz = 3,
} lis2mdl_odr_t;

#endif /* HOST_TEST_STUB_LIS2MDL_REG_H */
