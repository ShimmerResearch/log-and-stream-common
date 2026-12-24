/*
 * Host-test stub for the ST LSM6DSV platform-independent driver (Shimmer3R).
 *
 * The real header is a git submodule of shimmer3r-firmware
 * (Shimmer_Driver/LSM6DSV/lsm6dsv-pid/), and the firmware's shimmer_include.h
 * includes it. Calibration/shimmer_calibration.c keys each default LSM6DSV
 * calibration on these full-scale values, so they are mirrored exactly, from
 * the submodule at its v2.0.0 tag - the commit shimmer3r-firmware pins. Note
 * the gyro's 4000 dps is 0xc, not 5. So are the rates, which
 * Configuration/shimmer_config.c stores, without the high-accuracy ones it does
 * not use.
 */
#ifndef HOST_TEST_STUB_LSM6DSV_REG_H
#define HOST_TEST_STUB_LSM6DSV_REG_H

typedef enum
{
  LSM6DSV_125dps = 0x0,
  LSM6DSV_250dps = 0x1,
  LSM6DSV_500dps = 0x2,
  LSM6DSV_1000dps = 0x3,
  LSM6DSV_2000dps = 0x4,
  LSM6DSV_4000dps = 0xc,
} lsm6dsv_gy_full_scale_t;

typedef enum
{
  LSM6DSV_2g = 0x0,
  LSM6DSV_4g = 0x1,
  LSM6DSV_8g = 0x2,
  LSM6DSV_16g = 0x3,
} lsm6dsv_xl_full_scale_t;

typedef enum
{
  LSM6DSV_ODR_OFF = 0x0,
  LSM6DSV_ODR_AT_1Hz875 = 0x1,
  LSM6DSV_ODR_AT_7Hz5 = 0x2,
  LSM6DSV_ODR_AT_15Hz = 0x3,
  LSM6DSV_ODR_AT_30Hz = 0x4,
  LSM6DSV_ODR_AT_60Hz = 0x5,
  LSM6DSV_ODR_AT_120Hz = 0x6,
  LSM6DSV_ODR_AT_240Hz = 0x7,
  LSM6DSV_ODR_AT_480Hz = 0x8,
  LSM6DSV_ODR_AT_960Hz = 0x9,
  LSM6DSV_ODR_AT_1920Hz = 0xA,
  LSM6DSV_ODR_AT_3840Hz = 0xB,
  LSM6DSV_ODR_AT_7680Hz = 0xC,
} lsm6dsv_data_rate_t;

#endif /* HOST_TEST_STUB_LSM6DSV_REG_H */
