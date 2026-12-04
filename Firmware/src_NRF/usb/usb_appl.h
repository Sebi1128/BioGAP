/*
 * ----------------------------------------------------------------------
 *
 * File: usb_appl.h
 *
 * Last edited: 04.12.2026
 *
 * Copyright (C) 2026, ETH Zurich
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
#ifndef USB_APPL_H
#define USB_APPL_H

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/usb/usb_device.h>

/* USB stream (CONFIG_BIOGAP_USB_STREAM): the nRF5340's CDC-ACM port as a
 * second data/command channel next to BLE.
 * - board -> host: the BLE packets byte for byte, concatenated (what the BLE
 *   dongle outputs)
 * - host -> board: one SLIP frame (RFC 1055) per command, payload as one NUS
 *   write; handled by the BLE command thread (nus_rx_msgq), replies go back
 *   to USB
 * - stream data only with communication_medium == USB (SET_BOARD_CONFIG 52) */

/** @brief USB device status callback, passed to usb_enable(). */
void usb_appl_status_cb(enum usb_dc_status_code status, const uint8_t *param);

/** @brief Set up the CDC-ACM port (IRQ callback, RX). Call after usb_enable(). */
int usb_appl_init(void);

/** @brief A host has the port open: configured, not suspended, DTR set. */
bool usb_host_ready(void);

/**
 * @brief Queue bytes for the host, all or nothing. ISR-safe, non-blocking.
 * Dropped (and counted) when the host is not ready or the buffer is full.
 * @return true if queued
 */
bool usb_stream_put(const uint8_t *data, uint16_t len);

#endif // USB_APPL_H
