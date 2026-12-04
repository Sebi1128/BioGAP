/*
 * ----------------------------------------------------------------------
 *
 * File: lowpower.h
 *
 * Last edited: 04.12.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
 *
 * ----------------------------------------------------------------------
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file lowpower.h
 * @brief Advertising timeout and tap-to-wake System OFF (CONFIG_BIOGAP_LOWPOWER)
 *
 * - Advertising starts a CONFIG_BIOGAP_LOWPOWER_ADV_TIMEOUT_S window; a
 *   connection cancels it, a disconnect restarts advertising and the window
 * - Window over and nothing running: BLE off, all PMIC rails off, shield and
 *   GAP9 pins released, IMU armed for a double tap on INT1 (P0.23), System OFF
 * - Wake (double tap, S1, USB plug-in) is a reset: normal boot, new window
 * - Busy (stream, SD recording, WiFi medium): the window restarts instead
 * - IMU not armable: stays awake (otherwise nothing could wake it)
 *
 * Without CONFIG_BIOGAP_LOWPOWER every function is an empty stub.
 */

#ifndef LOWPOWER_H
#define LOWPOWER_H

#include <stdbool.h>

#if defined(CONFIG_BIOGAP_LOWPOWER)

/** @brief Advertising (re)started: restart the window. Any thread. */
void lowpower_adv_started(void);

/** @brief Connected: no sleep until the next advertising window. Any thread. */
void lowpower_connected(void);

/** @brief GO_TO_SLEEP: disconnect and sleep now, unless busy. Any thread. */
void lowpower_request_sleep(void);

/** @brief True once sleep entry has started (advertising must not restart). */
bool lowpower_entering_sleep(void);

#else

static inline void lowpower_adv_started(void) {}
static inline void lowpower_connected(void) {}
static inline void lowpower_request_sleep(void) {}
static inline bool lowpower_entering_sleep(void) { return false; }

#endif

#endif /* LOWPOWER_H */
