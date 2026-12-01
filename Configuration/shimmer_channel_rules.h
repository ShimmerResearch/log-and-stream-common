/*
 * shimmer_channel_rules.h
 *
 * The sensor-enable rules of the configuration correction pass: which channels
 * may not be enabled together because they read the same input, and which
 * channel another one forces on (docs/SHIMMER3_CONFIGURATION_INFOMEM.md 10.1
 * and 10.2). ShimConfig_checkAndCorrectConfig() calls this; it is kept apart
 * from the rest of that function so that it can be host-tested on both
 * platforms (Test/host/test_channel_rules.c), because nothing else here can
 * be.
 *
 * Not in log_and_stream_includes.h, on purpose: shimmer_config.h reaches that
 * aggregate through the platform's shimmer_include.h before gConfigBytes is
 * defined, so a declaration that names gConfigBytes cannot be in it. Include
 * this header directly, after shimmer_config.h.
 */

#ifndef LOG_AND_STREAM_COMMON_CONFIGURATION_SHIMMER_CHANNEL_RULES_H_
#define LOG_AND_STREAM_COMMON_CONFIGURATION_SHIMMER_CHANNEL_RULES_H_

#include <stdint.h>

#include "shimmer_config.h"

/* Applies the rules to cfg's sensor-enable bits. Returns 1 if it changed any
 * of them, so the caller writes the corrected image back. */
uint8_t ShimChannelRules_correct(gConfigBytes *cfg);

#endif /* LOG_AND_STREAM_COMMON_CONFIGURATION_SHIMMER_CHANNEL_RULES_H_ */
