/*
 * Host-test stub for the Shimmer3R firmware's own aggregate header.
 *
 * The real one lives in shimmer3r-firmware
 * (LogAndStream_Shimmer3R/Shimmer_Driver/shimmer_include.h) and pulls in CMSIS
 * and the STM32 HAL. Configuration/shimmer_config.h, Sensing/shimmer_sensing.h
 * and Calibration/shimmer_calibration.h include it under SHIMMER3R.
 *
 * Almost nothing is mirrored here deliberately - see
 * stubs/shimmer_definitions.h for why. The exceptions are below.
 */
#ifndef HOST_TEST_STUB_SHIMMER_INCLUDE_H
#define HOST_TEST_STUB_SHIMMER_INCLUDE_H

/* The headers of the real aggregate that Calibration/ and
 * Configuration/shimmer_config.c take something from: the calibration RAM size
 * (INFOMEM_CALIB_SIZE), the sensor full-scale values each default calibration
 * is keyed on, and the sensor rates and settings a configuration holds. Each is
 * a stub under Shimmer_Driver/, and each says where its values come from. */
#include "BMP3/BMP3_SensorAPI/bmp3_defs.h"
#include "BMP5/BMP5_SensorAPI/bmp5_defs.h"
#include "LIS2DW12/lis2dw12-pid/lis2dw12_reg.h"
#include "LIS2MDL/lis2mdl-pid/lis2mdl_reg.h"
#include "LIS3MDL/lis3mdl-pid/lis3mdl_reg.h"
#include "LSM6DSV/lsm6dsv-pid/lsm6dsv_reg.h"
#include "hal_Infomem.h"

/* The real aggregate includes the board HAL too, and LEDs/shimmer_leds.c takes
 * its LED driver from it on Shimmer3R. stubs/hal_Board.h has the prototypes. */
#include "hal_Board.h"

/* From the real aggregate's "usart.h": how Comms/shimmer_dock_usart.c sends its
 * replies. The suite that links the module defines it. */
void DockUart_writeBlocking(uint8_t *buf, uint8_t len);

/* __NOP() is a CMSIS intrinsic on Shimmer3R and a macro over __no_operation()
 * on Shimmer3 (see log_and_stream_definitions.h). Button/shimmer_button.c uses
 * it in its debounce path. A host has neither, and an empty statement is the
 * right stand-in: the tests here assert state transitions, not timing. */
#ifndef __NOP
#define __NOP() \
  do            \
  {             \
  } while (0)
#endif

#endif /* HOST_TEST_STUB_SHIMMER_INCLUDE_H */
