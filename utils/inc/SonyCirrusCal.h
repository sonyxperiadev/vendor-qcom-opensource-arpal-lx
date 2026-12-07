/* SPDX-License-Identifier: BSD-3-Clause-Clear
 * Copyright (C) 2026 Pavel Dubrova <pashadubrova@gmail.com>
 */

#ifndef SONY_CIRRUS_CAL_H
#define SONY_CIRRUS_CAL_H

#ifdef PAL_CIRRUS_CAL

/*
 * Read the calibration from TA and download the firmware in the background,
 * once the boot has completed.
 */
void sonyCirrusCalInit(void);

/* Stop waiting for the boot, or wait for a running firmware download to finish. */
void sonyCirrusCalDeinit(void);
#else
static inline void sonyCirrusCalInit(void) {}
static inline void sonyCirrusCalDeinit(void) {}
#endif

#endif /* SONY_CIRRUS_CAL_H */
