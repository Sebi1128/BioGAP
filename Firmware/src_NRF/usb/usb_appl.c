/*
 * ----------------------------------------------------------------------
 *
 * File: usb_appl.c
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

#include "usb/usb_appl.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

#include "ble/ble_appl.h"
#include "core/connectivity_commands.h"
#include "core/medium.h"

LOG_MODULE_REGISTER(usb_appl, LOG_LEVEL_INF);

#define SLIP_END 0xC0
#define SLIP_ESC 0xDB
#define SLIP_ESC_END 0xDC
#define SLIP_ESC_ESC 0xDD

#define WATCH_PERIOD K_SECONDS(1)

static const struct device *const cdc_dev = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

static volatile bool usb_configured;
static volatile bool usb_suspended;

/* Producers: sensor ISRs and threads (usb_stream_put(), under tx_lock).
 * Consumer: the CDC IRQ callback on the USB workqueue. ring_buf keeps the
 * put and get indices apart, so the single consumer needs no lock. */
RING_BUF_DECLARE(usb_tx_rb, CONFIG_BIOGAP_USB_TX_BUF_SIZE);
static struct k_spinlock tx_lock;

static struct {
  uint32_t sent;
  uint32_t sent_bytes;
  uint32_t dropped_closed;
  uint32_t dropped_full;
  uint32_t rx_frames;
  uint32_t rx_bad;
} cnt;

static void watch_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(watch_work, watch_fn);

bool usb_host_ready(void) {
  uint32_t dtr = 0;

  if (!usb_configured || usb_suspended) {
    return false;
  }
  return uart_line_ctrl_get(cdc_dev, UART_LINE_CTRL_DTR, &dtr) == 0 && dtr != 0;
}

bool usb_stream_put(const uint8_t *data, uint16_t len) {
  bool queued = false;
  k_spinlock_key_t key = k_spin_lock(&tx_lock);

  if (!usb_host_ready()) {
    cnt.dropped_closed++;
  } else if (ring_buf_space_get(&usb_tx_rb) < len) {
    cnt.dropped_full++;
  } else {
    ring_buf_put(&usb_tx_rb, data, len);
    cnt.sent++;
    cnt.sent_bytes += len;
    queued = true;
  }
  k_spin_unlock(&tx_lock, key);

  if (queued) {
    /* Runs the callback now if no transfer is in flight; otherwise the
     * transfer's completion does. */
    uart_irq_tx_enable(cdc_dev);
  }
  return queued;
}

/* SLIP decoder (RFC 1055). Every END ends a frame; bytes before the first
 * END after boot or after a bad frame are line noise and are discarded, so a
 * half-written command costs that command only. */
static struct {
  ble_nus_data_t msg;
  uint16_t len;
  bool synced;
  bool esc;
  bool bad;
} slip;

static void slip_frame_end(void) {
  if (!slip.synced || slip.bad) {
    if (slip.len > 0 || slip.bad) {
      cnt.rx_bad++;
    }
  } else if (slip.len > 0) {
    slip.msg.size = slip.len;
    slip.msg.available = true;
    slip.msg.src = CMD_SRC_USB;
    if (k_msgq_put(&nus_rx_msgq, &slip.msg, K_NO_WAIT) == 0) {
      cnt.rx_frames++;
    } else {
      LOG_ERR("NUS RX queue full - USB command dropped (first byte %u)", slip.msg.data[0]);
      cnt.rx_bad++;
    }
  }
  slip.synced = true;
  slip.len = 0;
  slip.esc = false;
  slip.bad = false;
}

static void slip_feed(const uint8_t *buf, int n) {
  for (int i = 0; i < n; i++) {
    uint8_t c = buf[i];

    if (c == SLIP_END) {
      slip_frame_end();
      continue;
    }
    if (slip.esc) {
      slip.esc = false;
      if (c == SLIP_ESC_END) {
        c = SLIP_END;
      } else if (c == SLIP_ESC_ESC) {
        c = SLIP_ESC;
      } else {
        slip.bad = true;
      }
    } else if (c == SLIP_ESC) {
      slip.esc = true;
      continue;
    }
    if (slip.len < sizeof(slip.msg.data)) {
      slip.msg.data[slip.len++] = c;
    } else {
      slip.bad = true; /* longer than BLE_PCKT_RECEIVE_SIZE */
    }
  }
}

static void cdc_irq_cb(const struct device *dev, void *user_data) {
  ARG_UNUSED(user_data);

  if (!uart_irq_update(dev)) {
    return;
  }

  if (uart_irq_rx_ready(dev)) {
    uint8_t buf[64];
    int n;

    while ((n = uart_fifo_read(dev, buf, sizeof(buf))) > 0) {
      slip_feed(buf, n);
    }
  }

  /* Ready = the previous transfer has completed. Fill the CDC buffer as far
   * as it goes (the claim stops at the ring's wrap, so up to two rounds); the
   * rest waits for the next completion. tx stays enabled: a completion with
   * nothing queued is a no-op, and disabling here could race with a
   * producer's enable. */
  if (uart_irq_tx_ready(dev)) {
    uint8_t *p;
    uint32_t n;

    while ((n = ring_buf_get_claim(&usb_tx_rb, &p, CONFIG_USB_CDC_ACM_RINGBUF_SIZE)) > 0) {
      int wrote = uart_fifo_fill(dev, p, (int)n);

      ring_buf_get_finish(&usb_tx_rb, wrote > 0 ? (uint32_t)wrote : 0U);
      if (wrote < (int)n) {
        break;
      }
    }
  }
}

/* While a host is attached or the medium is USB, once per second:
 * - medium back to BLE when the host is gone and nothing streams
 * - counters, if they changed (RTT log) */
static void watch_fn(struct k_work *work) {
  static uint32_t last_sum;

  ARG_UNUSED(work);

  if (communication_medium == USB && !usb_host_ready()) {
    medium_usb_host_lost();
  }

  uint32_t sum = cnt.sent + cnt.dropped_closed + cnt.dropped_full + cnt.rx_frames + cnt.rx_bad;
  if (sum != last_sum) {
    last_sum = sum;
    LOG_INF("USB tx %u pkts / %u B, dropped %u closed / %u full; rx %u frames, %u bad", cnt.sent,
            cnt.sent_bytes, cnt.dropped_closed, cnt.dropped_full, cnt.rx_frames, cnt.rx_bad);
  }

  if (usb_configured || communication_medium == USB) {
    k_work_reschedule(&watch_work, WATCH_PERIOD);
  }
}

void usb_appl_status_cb(enum usb_dc_status_code status, const uint8_t *param) {
  ARG_UNUSED(param);

  switch (status) {
  case USB_DC_CONFIGURED:
    usb_configured = true;
    usb_suspended = false;
    k_work_reschedule(&watch_work, WATCH_PERIOD);
    break;
  case USB_DC_SUSPEND:
    usb_suspended = true;
    break;
  case USB_DC_RESUME:
    usb_suspended = false;
    break;
  case USB_DC_RESET:
  case USB_DC_DISCONNECTED:
    usb_configured = false;
    usb_suspended = false;
    break;
  default:
    break;
  }
}

int usb_appl_init(void) {
  if (!device_is_ready(cdc_dev)) {
    return -ENODEV;
  }
  uart_irq_callback_set(cdc_dev, cdc_irq_cb);
  uart_irq_rx_enable(cdc_dev);
  uart_irq_tx_enable(cdc_dev);
  return 0;
}
