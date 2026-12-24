/*
 * Host-test stub for the Shimmer3R InfoMem (on-chip flash) HAL.
 *
 * Real header: shimmer3r-firmware
 * LogAndStream_Shimmer3R/Shimmer_Driver/hal_Infomem.h. The firmware's
 * shimmer_include.h includes it, and so does Calibration/shimmer_calibration.c
 * directly. Calibration/shimmer_calibration.h sizes the calibration RAM by
 * INFOMEM_CALIB_SIZE on Shimmer3R, so that value is load-bearing: every bound
 * the calibration suite checks is measured against it.
 *
 * InfoMem_write() and InfoMem_read() are declared in log_and_stream_externs.h
 * with the same signatures as the real header's, and host_stubs.c defines them.
 * InfoMem_update() and InfoMem_readCalib() are declared here. On Shimmer3R the
 * flash holds the calibration store after the configuration bytes, and every
 * write to it programs both. host_stubs.c defines InfoMem_readCalib() as blank
 * flash; a suite that needs the flash to hold something models it
 * (test_calib_persist.c).
 *
 * On a case-insensitive file system "hal_Infomem.h" finds the Shimmer3 stub
 * ../hal_InfoMem.h first; that file forwards here. See its comment.
 */
#ifndef HOST_TEST_STUB_HAL_INFOMEM_S3R_H
#define HOST_TEST_STUB_HAL_INFOMEM_S3R_H

#include <stdint.h>

#define INFOMEM_CALIB_SIZE  0x400 /* 1024 B */
#define QUAD_WORD_BYTE_SIZE 16

void InfoMem_update(uint8_t *configBytePtr, uint8_t *calibDumpPtr);
uint8_t InfoMem_readCalib(uint8_t *buf, uint16_t addr, uint16_t size);

#endif /* HOST_TEST_STUB_HAL_INFOMEM_S3R_H */
