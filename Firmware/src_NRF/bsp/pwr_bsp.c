/*
 * ----------------------------------------------------------------------
 *
 * File: pwr_bsp.c
 *
 * Last edited: 19.06.2024
 *
 * Copyright (C) 2024, ETH Zurich and University of Bologna.
 *
 * Authors:
 * - Philip Wiese (wiesep@iis.ee.ethz.ch), ETH Zurich
 * - Sebastian Frey (sefrey@iis.ee.ethz.ch), ETH Zurich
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

#include "bsp/pwr_bsp.h"
#include "bsp/power/power.h"
#include "pwr/pwr_common.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "pwr/pwr.h"

#include "max77654.h"
#include "max77654_reg.h"
#include "max77654_utils.h"
#include "afe/ads_appl.h"


#include "core/i2c_helpers.h"
#include "bsp/pmic_bsp.h"

// ======== Defines/Variables ======================================================================

LOG_MODULE_REGISTER(pwr_bsp, LOG_LEVEL_INF);

static const struct device *pwr_i2c = DEVICE_DT_GET(DT_ALIAS(i2ca));

// Store soft reset flag
bool flag_isr_soft_reset = 0;

/* GAP9 I2C bus control GPIO */
#define GPIO_NODE_gap9_i2c_ctrl DT_NODELABEL(gpio_gap9_i2c_ctrl)
static const struct gpio_dt_spec gpio_p0_6_gap9_i2c_ctrl = GPIO_DT_SPEC_GET(GPIO_NODE_gap9_i2c_ctrl, gpios);

/* Soft reset button GPIO */
#define BUTTON_SOFT_RST_INT_NODE DT_NODELABEL(gpio_soft_rst)
static const struct gpio_dt_spec soft_rst_int_gpio = GPIO_DT_SPEC_GET(BUTTON_SOFT_RST_INT_NODE, gpios);
static struct gpio_callback soft_rst_cb_data;

void soft_rst_irq_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
  flag_isr_soft_reset = 1;
}

/* Mutex-guarded, verified single-rail PMIC config with one retry.
 * The SDK serializes its own PMIC access (thread_pwr) with pwr_mutex;
 * app-side rail switching must do the same, otherwise a concurrent
 * battery measurement can interleave with the config transaction and
 * the write fails silently (observed: VA0 enable not applied). */
static int pwr_rail_apply(bool is_sbb, uint8_t idx, const char *name) {
  max77654_err_t err = E_MAX77654_ERR;
  bool locked = (k_mutex_lock(&pwr_mutex, K_MSEC(500)) == 0);

  if (!locked) {
    LOG_WRN("PMIC mutex timeout for %s - proceeding unlocked", name);
  }

  for (int attempt = 0; attempt < 2; attempt++) {
    err = is_sbb ? max77654_config_sbb(&pmic_h, (max77654_sbb_t)idx)
                 : max77654_config_ldo(&pmic_h, (max77654_ldo_t)idx);
    if (err == E_MAX77654_SUCCESS) {
      if (attempt > 0) {
        LOG_WRN("PMIC %s config succeeded on retry", name);
      }
      break;
    }
    LOG_WRN("PMIC %s config failed (err 0x%x)%s", name, err,
            attempt == 0 ? " - retrying" : "");
    k_msleep(10);
  }

  if (locked) {
    k_mutex_unlock(&pwr_mutex);
  }

  if (err != E_MAX77654_SUCCESS) {
    LOG_ERR("PMIC %s config failed after retry", name);
    return -EIO;
  }
  return 0;
}

int pwr_rail_config_sbb(max77654_sbb_t sbb, const char *name) {
  return pwr_rail_apply(true, (uint8_t)sbb, name);
}

int pwr_rail_config_ldo(max77654_ldo_t ldo, const char *name) {
  return pwr_rail_apply(false, (uint8_t)ldo, name);
}

int pwr_bsp_init() {
  /* Slow down the SIMO switching edges (default is FASTEST). The SBB
   * converters share one inductor; with fast edges + high peak current the
   * 5 V boost (VD0) running from battery desenses the BLE radio RX.
   * Applied by max77654_init() right after this function returns. */
  pmic_h.conf.sbb_drive_speed = MAX77654_SBB_DRIVE_FASTEST;

  // Configure soft reset button
  if (!device_is_ready(soft_rst_int_gpio.port)) {
      LOG_ERR("Soft reset GPIO port not ready");
      return -1;
  }
  if (gpio_pin_configure_dt(&soft_rst_int_gpio, GPIO_INPUT) < 0) {
    LOG_ERR("Soft reset GPIO init error");
    return -1;
  }
  if (gpio_pin_interrupt_configure_dt(&soft_rst_int_gpio, GPIO_INT_EDGE_TO_ACTIVE) < 0) {
      LOG_ERR("Failed to configure interrupt on GPIO pin %d (error)", soft_rst_int_gpio.pin);
      return -1;
  }
  gpio_init_callback(&soft_rst_cb_data, soft_rst_irq_callback, BIT(soft_rst_int_gpio.pin));
  gpio_add_callback(soft_rst_int_gpio.port, &soft_rst_cb_data);

  // Configure GAP9 I2C bus control pin
  if (gpio_pin_configure_dt(&gpio_p0_6_gap9_i2c_ctrl, GPIO_OUTPUT_INACTIVE) < 0) {
    LOG_ERR("GAP9 I2C GPIO init error");
    return -1;
  }

  if (!device_is_ready(pwr_i2c)) {
    LOG_ERR("PWR I2C not ready!");
    return -1;
  }

  // Initialize power subsystem
  if (power_init() < 0) {
    LOG_ERR("Power subsystem init error");
    return -1;
  }

  return 0;
}

/* The PMIC resets its input current limit to 95 mA (whole board) whenever USB
 * is unplugged, and the SDK re-applies ours only every 25 min. That is too
 * little for the board plus 90 mA into the battery: charging keeps cutting out
 * (measured: ~36 mA on average). So restore it soon after plugging in. The
 * check also repairs a charge current change that failed half-way. */
#define CHARGER_CONFIG_CHECK_PERIOD K_SECONDS(5)

static void charger_config_check(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(charger_config_work, charger_config_check);

static void charger_config_check(struct k_work *work) {
  struct pwr_status pwr;
  pwr_get_status(&pwr);

  /* Same gate as the power thread: no PMIC reads while they disturb a stream */
  if (pwr.chgin_present && pwr_measurements_allowed() && k_mutex_lock(&pwr_mutex, K_NO_WAIT) == 0) {
    uint8_t regs[4]; /* CNFG_CHG_B to CNFG_CHG_E */
    if (pmic_h.read_regs(MAX77654_REG(CNFG_CHG_B), sizeof(regs), regs) == E_MAX77654_SUCCESS &&
        (MAX77654_REG_FIELD_GET(CNFG_CHG_B, ICHGIN_LIM, regs[0]) != pmic_h.conf.chgin_i_lim ||
         MAX77654_REG_FIELD_GET(CNFG_CHG_D, VSYS_REG, regs[2]) != pmic_h.conf.vsys_regulation ||
         MAX77654_REG_FIELD_GET(CNFG_CHG_E, CHG_CC, regs[3]) != pmic_h.conf.fast_chg_cc)) {
      LOG_INF("Restoring the charger configuration");
      if (max77654_config_charger(&pmic_h) != E_MAX77654_SUCCESS) {
        LOG_WRN("Charger config failed - retrying"); /* on the next check */
      }
    }
    k_mutex_unlock(&pwr_mutex);
  }

  k_work_schedule(&charger_config_work, CHARGER_CONFIG_CHECK_PERIOD);
}

int pwr_charge_enable()
{
    struct max77654_conf *pmic_conf = &pmic_h.conf;
    
    pmic_conf->charger_enabled = true;           // Enable charger
    pmic_conf->preq_i = MAX77654_I_PQ_20PERCENT; // Pre-qual current ~5mA (20% of 22.5mA)
    pmic_conf->chgin_i_lim = MAX77654_ICHGIN_LIM_0A475; // Input current limit 285mA
    pmic_conf->fast_chg_cc = MAX77654_CHG_CC_90MA; // Fast charge current 90mA (default of CHARGE_CURRENT)
    pmic_conf->fast_chg_cv = MAX77654_CHG_CV_4V2; // Charge voltage 4.2V
    pmic_conf->termnation_i = MAX77654_I_TERM_10PERCENT; // Term current ~2.25mA
    pmic_conf->topoff_t = MAX77654_T_TOPOFF_30MIN; // Top-off timer 30min
    pmic_conf->t_fast_chg = MAX77654_T_FAST_CHG_5H; // Fast charge timer 5hrs
    pmic_conf->thm_en = false;                  // Disable thermal monitoring
    
    pmic_conf->vsys_regulation = MAX77654_VSYS_4V7; // System voltage regulation 4.1V
    pmic_conf->USB_suspend = false;             // Don't suspend USB charging

    k_work_schedule(&charger_config_work, CHARGER_CONFIG_CHECK_PERIOD);
    return max77654_config(&pmic_h);
}

/* Above the default current, USB sags to ~4.6 V at the board. With VSYS
 * regulated to 4.7 V the PMIC then cuts the charge current (measured: 210 mA
 * of 300 mA, and no steady charging at 180 mA). 4.4 V is the datasheet's
 * minimum for 4.2 V cells (200 mV above the charge voltage). */
static void charge_current_conf(max77654_chg_cc_t cc) {
  pmic_h.conf.fast_chg_cc = cc;
  pmic_h.conf.vsys_regulation = (cc > MAX77654_CHG_CC_90MA) ? MAX77654_VSYS_4V4 : MAX77654_VSYS_4V7;
}

uint8_t pwr_charge_current_get(void) {
  return pmic_h.conf.fast_chg_cc + 1;
}

int pwr_charge_current_set(uint8_t steps) {
  if (steps < 1 || steps > PWR_CHARGE_STEPS_MAX) {
    return -EINVAL;
  }

  /* The power thread holds the mutex up to ~400 ms (battery rest sample) */
  if (k_mutex_lock(&pwr_mutex, K_SECONDS(1)) != 0) {
    return -EBUSY;
  }

  /* In conf, so the power thread's periodic re-apply keeps the new value */
  max77654_chg_cc_t previous = pmic_h.conf.fast_chg_cc;
  charge_current_conf((max77654_chg_cc_t)(steps - 1));

  uint8_t reg;
  int err = 0;
  if (max77654_config_charger(&pmic_h) != E_MAX77654_SUCCESS ||
      pmic_h.read_regs(MAX77654_REG(CNFG_CHG_E), 1, &reg) != E_MAX77654_SUCCESS ||
      MAX77654_REG_FIELD_GET(CNFG_CHG_E, CHG_CC, reg) != steps - 1) {
    LOG_ERR("Charge current not confirmed by the PMIC, restoring the previous one");
    charge_current_conf(previous);
    if (max77654_config_charger(&pmic_h) != E_MAX77654_SUCCESS) {
      LOG_ERR("Restoring the charge current failed"); /* charger_config_check retries */
    }
    err = -EIO;
  } else {
    LOG_INF("Charge current register 0x%02x", reg);
  }
  k_mutex_unlock(&pwr_mutex);
  return err;
}


int wulpus_power_on(void) {
    LOG_INF("WULPUS shield power on");
    struct max77654_conf *pmic_conf = &pmic_h.conf;
    int err = 0;

    // VD2 set to 3.3V (digital supply, light load - low peak current)
    pmic_conf->sbb_conf[2].mode = MAX77654_SBB_MODE_BUCKBOOST;
    pmic_conf->sbb_conf[2].peak_current = MAX77654_SBB_PEAK_CURRENT_0A33;
    pmic_conf->sbb_conf[2].active_discharge = false;
    pmic_conf->sbb_conf[2].en = MAX77654_REG_ON;
    pmic_conf->sbb_conf[2].output_voltage_mV = 3300;

    LOG_INF("WULPUS: configuring VD2 rail...");
    err |= pwr_rail_config_sbb(MAX77654_SBB2, "VD2 3.3V");
    LOG_INF("WULPUS: VD2 rail configured (err=%d)", err);
    k_msleep(10);

    // VD0 set to 5V - must come up BEFORE VA0: the LDO0 input (VA0) is
    // supplied from the VD0 net, so the LDO output can only rise once the
    // 5V boost is up (observed on scope: VA0 followed VD0, not its own
    // enable). Peak current reduced from 1A: smaller inductor current
    // bursts mean less battery/VSYS ripple and less radio desense on
    // battery power. If VD0 sags during ultrasound TX bursts, step up to 0A75.
    pmic_conf->sbb_conf[0].mode = MAX77654_SBB_MODE_BUCKBOOST;
    pmic_conf->sbb_conf[0].peak_current = MAX77654_SBB_PEAK_CURRENT_0A33;
    pmic_conf->sbb_conf[0].active_discharge = false;
    pmic_conf->sbb_conf[0].en = MAX77654_REG_ON;
    pmic_conf->sbb_conf[0].output_voltage_mV = 5000;

    LOG_INF("WULPUS: configuring VD0 rail...");
    err |= pwr_rail_config_sbb(MAX77654_SBB0, "VD0 5V");
    LOG_INF("WULPUS: VD0 rail configured (err=%d)", err);
    k_msleep(10);

    // VA0 set to 3.3V (LDO0, post-regulated from VD0)
    pmic_conf->ldo_conf[0].mode = MAX77654_LDO_MODE_LDO;
    pmic_conf->ldo_conf[0].active_discharge = false;
    pmic_conf->ldo_conf[0].en = MAX77654_REG_ON;
    pmic_conf->ldo_conf[0].output_voltage_mV = 3300;

    LOG_INF("WULPUS: configuring VA0 rail...");
    err |= pwr_rail_config_ldo(MAX77654_LDO0, "VA0 3.3V");
    LOG_INF("WULPUS: VA0 rail configured (err=%d)", err);
    k_msleep(10);

    return err ? -EIO : 0;
}

int mmwave_shield_power_on(void) {
    LOG_INF("mmWave shield power on");
    struct max77654_conf *pmic_conf = &pmic_h.conf;
    int err = 0;

    /* VD2 3.3V: the shield's digital supply, which the radar's own enable pin
     * (P0.07) then gates locally. Nothing else brings this rail up for the
     * mmWave shield -- pwr_bsp_start() is not called on this firmware, and the
     * PMIC's default leaves VD2 too low for the BGT60TR13C, which shows up as
     * an unrecognised chip ID (XENSIV_BGT60TRXX_STATUS_DEV_ERROR) on the first
     * register read.
     *
     * Light load, so the low peak-current setting is used to keep VSYS ripple
     * -- and the resulting BLE receiver desense -- down, exactly as the WULPUS
     * shield does for the same rail. The rail is deliberately left up by
     * mmWave_power_off(), since VD2 is shared with the other shields. */
    /* 1 A peak, matching pwr_bsp_start() and the standalone reference firmware.
     * The radar's inrush while its local regulators charge can exceed the
     * light-load 0.33 A limit, which would make the rail sag exactly when the
     * radar is running its power-on reset. */
    pmic_conf->sbb_conf[2].mode = MAX77654_SBB_MODE_BUCKBOOST;
    pmic_conf->sbb_conf[2].peak_current = MAX77654_SBB_PEAK_CURRENT_1A;
    pmic_conf->sbb_conf[2].active_discharge = false;
    pmic_conf->sbb_conf[2].en = MAX77654_REG_ON;
    pmic_conf->sbb_conf[2].output_voltage_mV = 3300;

    err |= pwr_rail_config_sbb(MAX77654_SBB2, "VD2 3.3V");
    k_msleep(10);

    return err ? -EIO : 0;
}

int pwr_bsp_start() {
  // Configure PMIC
  struct max77654_conf *pmic_conf = &pmic_h.conf;

  pmic_conf->sbb_conf[0].mode = MAX77654_SBB_MODE_BUCKBOOST;
  pmic_conf->sbb_conf[0].peak_current = MAX77654_SBB_PEAK_CURRENT_1A;
  pmic_conf->sbb_conf[0].active_discharge = false;
  pmic_conf->sbb_conf[0].en = MAX77654_REG_ON;
  pmic_conf->sbb_conf[0].output_voltage_mV = 3300;

  pmic_conf->sbb_conf[1].mode = MAX77654_SBB_MODE_BUCKBOOST;
  pmic_conf->sbb_conf[1].peak_current = MAX77654_SBB_PEAK_CURRENT_1A;
  pmic_conf->sbb_conf[1].active_discharge = false;
  pmic_conf->sbb_conf[1].en = MAX77654_REG_ON;
  pmic_conf->sbb_conf[1].output_voltage_mV = 2800;

  pmic_conf->sbb_conf[2].mode = MAX77654_SBB_MODE_BUCKBOOST;
  pmic_conf->sbb_conf[2].peak_current = MAX77654_SBB_PEAK_CURRENT_1A;
  pmic_conf->sbb_conf[2].active_discharge = false;
  pmic_conf->sbb_conf[2].en = MAX77654_REG_ON;
#if defined(CONFIG_SENSOR_MMWAVE)
  /* VD2 is the shield digital supply, and the mmWave shield needs 3.3 V there.
   * This mirrors the standalone BGT60TR13C firmware, whose only power-related
   * change was raising this rail from 1.2 V. */
  pmic_conf->sbb_conf[2].output_voltage_mV = 3300;
#else
  pmic_conf->sbb_conf[2].output_voltage_mV = 1200;
#endif

  pmic_conf->ldo_conf[0].mode = MAX77654_LDO_MODE_LDO;
  pmic_conf->ldo_conf[0].active_discharge = false;
  pmic_conf->ldo_conf[0].en = MAX77654_REG_ON;
  pmic_conf->ldo_conf[0].output_voltage_mV = 3300;

  max77654_config(&pmic_h);

  // Power up GAP9 and connect to I2C bus
  gap9_pwr(true);
  LOG_INF("GAP9 powered up");

  if (gpio_pin_set_dt(&gpio_p0_6_gap9_i2c_ctrl, 1) < 0) {
    LOG_ERR("GAP9 I2C GPIO configuration error");
    return -1;
  }
  LOG_INF("GAP9 connected to I2C bus");

  return 0;
}