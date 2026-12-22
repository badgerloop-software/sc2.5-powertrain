#ifndef __IO_MANAGEMENT_H__
#define __IO_MANAGEMENT_H__

#include "adc.h"
#include <zephyr/drivers/gpio.h>

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec PA8 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 0);
static const struct gpio_dt_spec PA9 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 1);
static const struct gpio_dt_spec PA10 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 2);
static const struct gpio_dt_spec PB0 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 3);
static const struct gpio_dt_spec PB1 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 4);
static const struct gpio_dt_spec PB3 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 5);
static const struct gpio_dt_spec PB4 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 6);
static const struct gpio_dt_spec PB5 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 7);

// Inputs
#define BATT_NEG_CONT_MCU           &PB3
#define ESTOP_MCU                   &PA9
#define BATT_POS_CONT_MCU           &PA10
#define PPC1_SUPP_INVALID           &PB1
#define PPC1_DCDC_INVALID           &PB0
#define MPPT_CONT_MCU               &PB5
#define MC_CONT_MCU                 &PB4
#define I_12V_ADC                   ADC_CHANNEL_12 // PA7
#define V_12V_ADC                   ADC_CHANNEL_11 // PA6
#define SUPP_I_ADC                  ADC_CHANNEL_9  // PA4
#define BATT_I_ADC                  ADC_CHANNEL_6  // PA1
#define SUPP_V_ADC                  ADC_CHANNEL_5  // PA0

// Outputs
#define MCU_BATT_EN                 &PA8

#define IO_UPDATE_PERIOD            100             //ms

void initIO();

// analog signals
float get_i_12v();
float get_v_12v();
float get_supp_i();
float get_batt_i();
float get_supp_v();

// digital signals
bool get_estop_mcu();
void set_mcu_batt_en(bool batt_en);

#endif
