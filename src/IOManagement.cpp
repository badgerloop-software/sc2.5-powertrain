#include "IOManagement.h"
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(IOManagement, LOG_LEVEL_INF);

static void interruptHandler(struct k_work *work);
static void timer_expiry(struct k_timer *timer_id);
static void timer_stop(struct k_timer *timer_id);

K_WORK_DEFINE(timer_work, interruptHandler);
K_TIMER_DEFINE(io_timer, timer_expiry, timer_stop);

bool io_initialized = false;

static void requireInitialized() {
    if (!io_initialized) {
        LOG_ERR("initIO() must be called before using GPIO methods");
        for (;;) {}
    }
}

static void interruptHandler(struct k_work *work)
{
	/* TODO: do all the digital IOs here */
}

static void timer_expiry(struct k_timer *timer_id)
{
	/* Runs in interrupt context: keep it tiny and non-blocking */
	k_work_submit(&timer_work);
}

static void timer_stop(struct k_timer *timer_id)
{
	/* Do nothing */
}

void initIO() {
    //Check hardware
    if (!device_is_ready(DEVICE_DT_GET(DT_NODELABEL(gpioa))) ||
        !device_is_ready(DEVICE_DT_GET(DT_NODELABEL(gpiob)))) {
        return;
    }

    // Initalize digital pins
    gpio_pin_configure_dt(BATT_NEG_CONT_MCU, GPIO_INPUT);
    gpio_pin_configure_dt(ESTOP_MCU, GPIO_INPUT);
    gpio_pin_configure_dt(BATT_POS_CONT_MCU, GPIO_INPUT);
    gpio_pin_configure_dt(PPC1_SUPP_INVALID, GPIO_INPUT);
    gpio_pin_configure_dt(PPC1_DCDC_INVALID, GPIO_INPUT);
    gpio_pin_configure_dt(MPPT_CONT_MCU, GPIO_INPUT);
    gpio_pin_configure_dt(MC_CONT_MCU, GPIO_INPUT);

    // Initialize MCU_BATT_EN as push-pull output with value 1
    gpio_pin_configure_dt(MCU_BATT_EN, GPIO_OUTPUT_ACTIVE);

    // Initialize analog pins AFTER digital outputs are set
    // This prevents ADC initialization from affecting GPIO state
    initADC(ADC1);
    
    k_timer_start(&io_timer, K_MSEC(IO_UPDATE_PERIOD), K_MSEC(IO_UPDATE_PERIOD));
    io_initialized = true;
}

float get_i_12v() {
    requireInitialized();
    return readADC(I_12V_ADC);        // PA7
}

float get_v_12v() {
    requireInitialized();
    return readADC(V_12V_ADC);        // PA6
}

float get_supp_i() {
    requireInitialized();
    return readADC(SUPP_I_ADC);        // PA4
}

float get_batt_i() {
    requireInitialized();
    return readADC(BATT_I_ADC);        // PA1
}

float get_supp_v() {
    requireInitialized();
    return readADC(SUPP_V_ADC);        // PA0
}

bool get_estop_mcu() {
    requireInitialized();
    return gpio_pin_get_dt(ESTOP_MCU);
}

void set_mcu_batt_en(bool batt_en) {
    requireInitialized();
    gpio_pin_set_dt(MCU_BATT_EN, batt_en);
}