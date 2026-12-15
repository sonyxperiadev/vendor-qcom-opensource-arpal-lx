/* SPDX-License-Identifier: BSD-3-Clause-Clear
 * Copyright (C) 2026 Pavel Dubrova <pashadubrova@gmail.com>
 */

#ifndef SONY_AWINIC_CAL_H
#define SONY_AWINIC_CAL_H

#ifdef PAL_AWINIC_CAL

/* Measure Re in the background after boot when none is stored. */
void sonyAwinicCalInit(void);

/* Stop a running measurement. */
void sonyAwinicCalDeinit(void);

/*
 * Whether the sound card has Awinic PAs. With them the speaker graphs hold
 * the Awinic algorithm module instead of the Qualcomm VI and SP modules: no
 * Qualcomm calibration and no SP or VI parameters, only the VI feedback path
 * that feeds the Awinic module.
 */
bool sonyAwinicCalPresent(void);

/*
 * Prepare the Awinic module in the speaker graph of a session that starts
 * on, or connects to, the speaker: send Re and the PA voltage offsets, and
 * relay the algorithm authentication between the DSP and the PAs when the
 * module asks for it.
 */
void sonyAwinicCalPrepareSession(struct mixer *mixer, int device, const char *intf_name);

/*
 * Speaker protection has started the VI feedback path: the module now gets
 * I/V from the PAs, prepare it again in the background.
 */
void sonyAwinicCalViStarted(void);
#else
static inline void sonyAwinicCalInit(void) {}
static inline void sonyAwinicCalDeinit(void) {}
static inline bool sonyAwinicCalPresent(void) { return false; }
static inline void sonyAwinicCalPrepareSession(struct mixer *, int, const char *) {}
static inline void sonyAwinicCalViStarted(void) {}
#endif

#endif /* SONY_AWINIC_CAL_H */
