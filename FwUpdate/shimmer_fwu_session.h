/*
 * shimmer_fwu_session.h
 *
 * DEV-1178: the firmware-update session, for the layout chosen at build time.
 *
 * Both DEV-699 boot-stage layouts are carried on this branch until one is
 * chosen, and the other is then removed:
 *   FWU_LAYOUT=1  option 1, A/B slots        (FwUpdate/option1_ab/)
 *   FWU_LAYOUT=2  option 2, copy-install     (FwUpdate/option2_copy/)
 * Without FWU_LAYOUT nothing of the update is built, and the firmware behaves
 * as main does. The link handlers (USB, Bluetooth) use only the session
 * functions both layouts declare alike, and ShimFwu_linkStatus() below for the
 * one they do not.
 */
#ifndef SHIMMER_FWU_SESSION_SELECT_H
#define SHIMMER_FWU_SESSION_SELECT_H

#if defined(FWU_LAYOUT)
#if FWU_LAYOUT == 1
#include "option1_ab/shimmer_fwu_session.h"
#elif FWU_LAYOUT == 2
#include "option2_copy/shimmer_fwu_session.h"
#else
#error "FWU_LAYOUT must be 1 (A/B slots) or 2 (copy-install)"
#endif

/* The status reply for a command from this link. Option 2's session keeps
 * itself open only for its own link, so it asks which one; option 1's does
 * not. Goes when a layout is chosen. */
static inline uint16_t ShimFwu_linkStatus(fwu_link_t link, uint8_t *dst)
{
#if FWU_LAYOUT == 1
  (void) link;
  return ShimFwu_sessionStatus(dst);
#else
  return ShimFwu_sessionStatus(link, dst);
#endif
}
#endif

#endif /* SHIMMER_FWU_SESSION_SELECT_H */
