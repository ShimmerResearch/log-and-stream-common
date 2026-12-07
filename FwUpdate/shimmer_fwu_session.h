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
 * functions both layouts declare alike.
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
#endif

#endif /* SHIMMER_FWU_SESSION_SELECT_H */
