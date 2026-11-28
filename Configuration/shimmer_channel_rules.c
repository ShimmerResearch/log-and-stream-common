/*
 * shimmer_channel_rules.c
 *
 * See shimmer_channel_rules.h.
 */

#include <stdint.h>

#include "log_and_stream_includes.h"

uint8_t ShimChannelRules_correct(gConfigBytes *cfg)
{
  uint8_t settingCorrected = 0;

  if (cfg->chEnGsr
#if defined(SHIMMER3)
      && cfg->chEnIntADC1)
#elif defined(SHIMMER3R)
      && cfg->chEnIntADC3)
#endif
  {
#if defined(SHIMMER3)
    //they are sharing Shimmer3 adc1, so ban intch1 when gsr is on
    cfg->chEnIntADC1 = 0;
#elif defined(SHIMMER3R)
    cfg->chEnIntADC3 = 0;
#endif
    settingCorrected = 1;
  }
  if (cfg->chEnBridgeAmp
#if defined(SHIMMER3)
      && (cfg->chEnIntADC13 || cfg->chEnIntADC14))
#elif defined(SHIMMER3R)
      && (cfg->chEnIntADC1 || cfg->chEnIntADC2))
#endif
  {
#if defined(SHIMMER3)
    //they are sharing adc13 and adc14
    cfg->chEnIntADC13 = 0;
    cfg->chEnIntADC14 = 0;
#elif defined(SHIMMER3R)
    cfg->chEnIntADC1 = 0;
    cfg->chEnIntADC2 = 0;
#endif
    settingCorrected = 1;
  }
  if (cfg->chEnExg1_24Bit && cfg->chEnExg1_16Bit)
  {
    cfg->chEnExg1_16Bit = 0;
    settingCorrected = 1;
  }
  if (cfg->chEnExg2_24Bit && cfg->chEnExg2_16Bit)
  {
    cfg->chEnExg2_16Bit = 0;
    settingCorrected = 1;
  }
  if ((cfg->chEnExg1_24Bit || cfg->chEnExg2_24Bit || cfg->chEnExg1_16Bit || cfg->chEnExg2_16Bit)
#if defined(SHIMMER3)
      && (cfg->chEnIntADC1 || cfg->chEnIntADC14))
#elif defined(SHIMMER3R)
      && (cfg->chEnIntADC3 || cfg->chEnIntADC2))
#endif
  {
#if defined(SHIMMER3)
    cfg->chEnIntADC1 = 0;
    cfg->chEnIntADC14 = 0;
#elif defined(SHIMMER3R)
    cfg->chEnIntADC3 = 0;
    cfg->chEnIntADC2 = 0;
#endif
    settingCorrected = 1;
  }

  if (cfg->chEnSkinTemp || cfg->chEnResAmp)
  {
#if defined(SHIMMER3)
    cfg->chEnIntADC1 = 1;
#elif defined(SHIMMER3R)
    cfg->chEnIntADC3 = 1;
#endif
  }

  return settingCorrected;
}
