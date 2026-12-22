#include "latcher.h"
#include "EEPROM.h"
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(Latcher, LOG_LEVEL_INF);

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
    
    EEPROM.update(
        FAULT_EEPROM_STATE_ADDRESS,
        FAULT_STATE_CLEAR_ON_RESTART
    );
}

bool isBpsFaultLatched() {
    requireInitialized();
    return EEPROM.read(FAULT_EEPROM_STATE_ADDRESS) == FAULT_STATE_LATCHED;
}

void latchBpsFault() {
    requireInitialized();
    EEPROM.update(FAULT_EEPROM_STATE_ADDRESS, FAULT_STATE_LATCHED);
}