/*
 * ----------------------------------------------------------------------
 *
 * File: lowpower.c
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

#include "bsp/lowpower/lowpower.h"

#include <hal/nrf_gpio.h>
#include <hal/nrf_spim.h>
#include <hal/nrf_twim.h>
#include <soc.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/poweroff.h>

#include "ble/bluetooth.h"
#include "bsp/power/power.h"
#include "bsp/pwr_bsp.h"
#include "core/connectivity_commands.h"
#include "core/medium.h"
#include "pwr/pwr_common.h"
#include "sensors/imu/lsm6dsv16bx_sensor.h"

LOG_MODULE_REGISTER(lowpower, LOG_LEVEL_INF);

#define ADV_TIMEOUT K_SECONDS(CONFIG_BIOGAP_LOWPOWER_ADV_TIMEOUT_S)

#if defined(CONFIG_BIOGAP_LOWPOWER_TAP_LP1_240HZ)
#define TAP_CTRL1 0x47 /* CTRL1: low-power mode 1, 240 Hz */
#else
#define TAP_CTRL1 0x08 /* CTRL1: high-performance, 480 Hz */
#endif

static const lsm6dsv16bx_tap_wake_cfg_t tap_cfg = {
    .ctrl1 = TAP_CTRL1,
    .tap_ths = CONFIG_BIOGAP_LOWPOWER_TAP_THS,
    .tap_dur = CONFIG_BIOGAP_LOWPOWER_TAP_DUR,
    .wclk_pu_dis = IS_ENABLED(CONFIG_BIOGAP_LOWPOWER_IMU_WCLK_PU_DIS),
};

/* Pins that reach the shield connectors or the unpowered GAP9 (hw 1.1,
 * sheet 07_NRF_GPIO). A pin driven into a shield whose rails are off
 * back-powers it, so all of them become disconnected inputs. Kept: P0.00/01
 * (32 kHz crystal), P0.06 (I2C_GAP_SEL), P0.19-P0.22 (QSPI_CS_SEL,
 * SPI_GAP_SEL, PMIC_IRQ, LED_EN), P0.23/P0.26 (wake), P0.25 (nRF_btn), P0.28
 * (SHARED_GPIOs_SEL), P0.31 (ADS power, low), P1.14/P1.15 (PSRAM and GAP9
 * power switches, low). GPIO PIN_CNF is retained in System OFF. */
static const struct {
  uint8_t port;
  uint8_t first;
  uint8_t last;
} park_ranges[] = {
    {0, 2, 5}, {0, 7, 18}, {0, 24, 24}, {0, 27, 27}, {0, 29, 30}, {1, 0, 13},
};

static const struct device *const gpio_ports[] = {
    DEVICE_DT_GET(DT_NODELABEL(gpio0)),
    DEVICE_DT_GET(DT_NODELABEL(gpio1)),
};

static const struct gpio_dt_spec imu_int1 = GPIO_DT_SPEC_GET(DT_NODELABEL(gpio_imu_int1), gpios);
static const struct gpio_dt_spec soft_rst = GPIO_DT_SPEC_GET(DT_NODELABEL(gpio_soft_rst), gpios);

static K_THREAD_STACK_DEFINE(lowpower_stack, 2048);
static struct k_work_q lowpower_q;
static struct k_work_delayable sleep_work;
static atomic_t forced;
static atomic_t entering;

/* Release a latched tap: INT1 must be low at System OFF entry, otherwise
 * SENSE sees the high level and the chip wakes at once. */
static void imu_tap_clear(void) {
  uint8_t tap_src;

  for (int i = 0; i < 3; i++) {
    (void)lsm6dsv16bx_tap_src_read(&tap_src);
    if (gpio_pin_get_dt(&imu_int1) == 0) {
      return;
    }
    k_msleep(10);
  }
  LOG_WRN("IMU INT1 stays high: the board will wake at once");
}

/* The drivers keep SPIM/TWIM enabled between transfers, which holds their
 * pins. Nothing may use these buses after this (pwr_mutex is held). */
static void serial_peripherals_disable(void) {
  nrf_spim_disable((NRF_SPIM_Type *)DT_REG_ADDR(DT_NODELABEL(spi2)));
  nrf_spim_disable((NRF_SPIM_Type *)DT_REG_ADDR(DT_NODELABEL(spi3)));
  nrf_spim_disable((NRF_SPIM_Type *)DT_REG_ADDR(DT_NODELABEL(spi4)));
  nrf_twim_disable((NRF_TWIM_Type *)DT_REG_ADDR(DT_NODELABEL(i2c0)));
  nrf_twim_disable((NRF_TWIM_Type *)DT_REG_ADDR(DT_NODELABEL(i2c1)));
}

static void pins_park(void) {
  for (size_t r = 0; r < ARRAY_SIZE(park_ranges); r++) {
    for (uint8_t pin = park_ranges[r].first; pin <= park_ranges[r].last; pin++) {
      /* Frees a GPIOTE channel/trigger on the pin, if it has one */
      (void)gpio_pin_configure(gpio_ports[park_ranges[r].port], pin, GPIO_DISCONNECTED);
      nrf_gpio_cfg_default(NRF_GPIO_PIN_MAP(park_ranges[r].port, pin));
    }
  }
}

static void wake_pins_arm(void) {
  /* INT1 is push-pull, active high: no pull */
  (void)gpio_pin_configure_dt(&imu_int1, GPIO_DISCONNECTED);
  nrf_gpio_cfg_sense_input(NRF_DT_GPIOS_TO_PSEL(DT_NODELABEL(gpio_imu_int1), gpios),
                           NRF_GPIO_PIN_NOPULL, NRF_GPIO_PIN_SENSE_HIGH);

  if (IS_ENABLED(CONFIG_BIOGAP_LOWPOWER_WAKE_BUTTON)) {
    /* S1 pulls soft_RST low through IC3 */
    (void)gpio_pin_configure_dt(&soft_rst, GPIO_DISCONNECTED);
    nrf_gpio_cfg_sense_input(NRF_DT_GPIOS_TO_PSEL(DT_NODELABEL(gpio_soft_rst), gpios),
                             NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
  }
}

static void sleep_work_handler(struct k_work *work) {
  ARG_UNUSED(work);
  bool force = atomic_cas(&forced, 1, 0);

  if (ble_is_connected() && !force) {
    return;
  }

  if (!medium_streams_idle() || communication_medium == WIFI) {
    LOG_INF("Busy: no sleep%s", ble_is_connected() ? "" : ", advertising window restarted");
    if (!ble_is_connected()) {
      k_work_reschedule_for_queue(&lowpower_q, &sleep_work, ADV_TIMEOUT);
    }
    return;
  }

  /* Without the tap wake nothing but S1 or USB could wake the board */
  int err = lsm6dsv16bx_tap_wake_arm(&tap_cfg);
  if (err != 0) {
    LOG_ERR("IMU double-tap wake not armed (%d): staying awake", err);
    return;
  }

  LOG_INF("Entering sleep%s", force ? " (GO_TO_SLEEP)" : "");
  atomic_set(&entering, 1);

  err = ble_shutdown();
  if (err != 0) {
    LOG_WRN("BLE shutdown: %d", err);
  }

  (void)power_ads_off();
  if (pwr_rails_all_off() != 0) {
    LOG_ERR("PMIC rails off failed");
  }

  /* Keeps the SDK power thread off I2C_A from here on */
  if (k_mutex_lock(&pwr_mutex, K_SECONDS(1)) != 0) {
    LOG_WRN("pwr_mutex timeout");
  }

  imu_tap_clear();
  serial_peripherals_disable();
  pins_park();
  wake_pins_arm();

  if (IS_ENABLED(CONFIG_BIOGAP_LOWPOWER_STAY_ON_SYSTEM_ON)) {
    LOG_INF("Sleep state reached, staying in System ON (debug)");
    log_panic();
    k_sleep(K_FOREVER);
  }

  LOG_INF("System OFF");
  log_panic();
  sys_poweroff();
}

void lowpower_adv_started(void) {
  if (!atomic_get(&entering)) {
    k_work_reschedule_for_queue(&lowpower_q, &sleep_work, ADV_TIMEOUT);
  }
}

void lowpower_connected(void) {
  k_work_cancel_delayable(&sleep_work);
}

void lowpower_request_sleep(void) {
  atomic_set(&forced, 1);
  k_work_reschedule_for_queue(&lowpower_q, &sleep_work, K_NO_WAIT);
}

bool lowpower_entering_sleep(void) {
  return atomic_get(&entering) != 0;
}

static int lowpower_init(void) {
  uint32_t cause;

  if (hwinfo_get_reset_cause(&cause) == 0) {
    LOG_INF("Reset cause 0x%08x%s", cause,
            (cause & RESET_LOW_POWER_WAKE) ? " (wake from System OFF)" : "");
    (void)hwinfo_clear_reset_cause();
  }

  const struct k_work_queue_config q_cfg = {.name = "lowpower"};

  k_work_queue_start(&lowpower_q, lowpower_stack, K_THREAD_STACK_SIZEOF(lowpower_stack),
                     K_LOWEST_APPLICATION_THREAD_PRIO, &q_cfg);
  k_work_init_delayable(&sleep_work, sleep_work_handler);
  return 0;
}

SYS_INIT(lowpower_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
