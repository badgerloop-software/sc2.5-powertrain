#include "latcher.h"
#include "EEPROM.h"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(Latcher, LOG_LEVEL_INF);

// The CAN receive thread clears the latch while main sets it
K_MUTEX_DEFINE(latch_lock);

bool latcher_initialized = false;

static void requireInitialized() {
    if (!latcher_initialized) {
        LOG_ERR("init() must be called before using Latcher methods");
        for (;;) {}
    }
}

void initLatcher() {
    if (EEPROM.getEEPROMStatus() != EEPROM_OK) {
        LOG_ERR("EEPROM init failed");
        return;
    }

    const bool storage_initialized = (EEPROM.read(FAULT_EEPROM_MAGIC_ADDRESS) == FAULT_EEPROM_MAGIC);

    if (!storage_initialized) {
        EEPROM.update(FAULT_EEPROM_STATE_ADDRESS, FAULT_STATE_CLEAR);
        EEPROM.update(FAULT_EEPROM_MAGIC_ADDRESS, FAULT_EEPROM_MAGIC);
    } else {
        const uint8_t stored_state = EEPROM.read(FAULT_EEPROM_STATE_ADDRESS);
        if (stored_state == FAULT_STATE_CLEAR_ON_RESTART) {
            EEPROM.update(FAULT_EEPROM_STATE_ADDRESS, FAULT_STATE_CLEAR);
        } else {
            const bool bps_fault_latched = (stored_state == FAULT_STATE_LATCHED);
            if (!bps_fault_latched && stored_state != FAULT_STATE_CLEAR) {
                EEPROM.update(FAULT_EEPROM_STATE_ADDRESS, FAULT_STATE_CLEAR);
            }
        }
    }

    latcher_initialized = true;
}

void handleFaultClearCommand() {
    requireInitialized();

    k_mutex_lock(&latch_lock, K_FOREVER);
    EEPROM.update(
        FAULT_EEPROM_STATE_ADDRESS,
        FAULT_STATE_CLEAR_ON_RESTART
    );
    k_mutex_unlock(&latch_lock);
}

bool isBpsFaultLatched() {
    requireInitialized();

    k_mutex_lock(&latch_lock, K_FOREVER);
    const bool latched = EEPROM.read(FAULT_EEPROM_STATE_ADDRESS) == FAULT_STATE_LATCHED;
    k_mutex_unlock(&latch_lock);
    return latched;
}

void latchBpsFault() {
    requireInitialized();

    k_mutex_lock(&latch_lock, K_FOREVER);
    EEPROM.update(FAULT_EEPROM_STATE_ADDRESS, FAULT_STATE_LATCHED);
    k_mutex_unlock(&latch_lock);
}