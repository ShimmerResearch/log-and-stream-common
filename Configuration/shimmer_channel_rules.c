/*
 * shimmer_channel_rules.c
 *
 * See shimmer_channel_rules.h.
 */

#include <stdint.h>

#include "log_and_stream_includes.h"
#include "shimmer_channel_rules.h"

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

  /* Skin temperature and the resistance amplifier are derived on the host from
   * the internal ADC channel that GSR and ExG read as well, so they force it on
   * - but only while neither of those holds the input, as the rules above have
   * just given it to them. Checked after them and only where they leave the
   * input free, so that one pass settles: forcing it on first, or regardless,
   * has the GSR rule clear it again on the next pass and report a correction
   * every time (DEV-997). Reported like any other change, so that the image a
   * host reads back is the one the device holds. */
  if ((cfg->chEnSkinTemp || cfg->chEnResAmp) && !cfg->chEnGsr && !cfg->chEnExg1_24Bit
      && !cfg->chEnExg2_24Bit && !cfg->chEnExg1_16Bit && !cfg->chEnExg2_16Bit
#if defined(SHIMMER3)
      && !cfg->chEnIntADC1)
#elif defined(SHIMMER3R)
      && !cfg->chEnIntADC3)
#endif
  {
#if defined(SHIMMER3)
    cfg->chEnIntADC1 = 1;
#elif defined(SHIMMER3R)
    cfg->chEnIntADC3 = 1;
#endif
    settingCorrected = 1;
  }

  return settingCorrected;
}
