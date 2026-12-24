/*
 * Host-test stub for the ST LIS2DW12 platform-independent driver.
 *
 * The real header is a git submodule of shimmer3r-firmware
 * (Shimmer_Driver/LIS2DW12/lis2dw12-pid/), so a host build cannot see it.
 * Three types are needed from it:
 *   - lis2dw12_mode_t, for ShimConfig_wrAccelModeSet()/Get() in
 *     Configuration/shimmer_config.h;
 *   - lis2dw12_odr_t, the rates Configuration/shimmer_config.c chooses from;
 *   - lis2dw12_fs_t, whose full-scale values Calibration/shimmer_calibration.c
 *     uses as the range of each default LIS2DW12 calibration.
 *
 * All values are copied from the submodule at its v2.0.0 tag, the commit
 * shimmer3r-firmware pins. Only one MODE enumerator is mirrored, the one a
 * default configuration selects. Code that reaches for another fails to compile
 * here - loudly - rather than silently running against invented values: copy
 * the value across with the change that needs it.
 */
#ifndef HOST_TEST_STUB_LIS2DW12_REG_H
#define HOST_TEST_STUB_LIS2DW12_REG_H

#include <stdint.h>

typedef enum
{
  LIS2DW12_HIGH_PERFORMANCE = 0x04
} lis2dw12_mode_t;

typedef enum
{
  LIS2DW12_XL_ODR_OFF = 0x00,
  LIS2DW12_XL_ODR_1Hz6_LP_ONLY = 0x01,
  LIS2DW12_XL_ODR_12Hz5 = 0x02,
  LIS2DW12_XL_ODR_25Hz = 0x03,
  LIS2DW12_XL_ODR_50Hz = 0x04,
  LIS2DW12_XL_ODR_100Hz = 0x05,
  LIS2DW12_XL_ODR_200Hz = 0x06,
  LIS2DW12_XL_ODR_400Hz = 0x07,
  LIS2DW12_XL_ODR_800Hz = 0x08,
  LIS2DW12_XL_ODR_1k6Hz = 0x09,
} lis2dw12_odr_t;

typedef enum
{
  LIS2DW12_2g = 0,
  LIS2DW12_4g = 1,
  LIS2DW12_8g = 2,
  LIS2DW12_16g = 3,
} lis2dw12_fs_t;

#endif /* HOST_TEST_STUB_LIS2DW12_REG_H */
