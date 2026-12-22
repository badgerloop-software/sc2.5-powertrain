#ifndef __LATCHER_H__
#define __LATCHER_H__

#include <stdint.h>
#include "const.h"


static constexpr uint8_t FAULT_CAUSE_UNDERVOLTAGE = 0x01;
static constexpr uint8_t FAULT_CAUSE_OVERVOLTAGE = 0x02;
static constexpr uint8_t FAULT_CAUSE_OVERCURRENT = 0x04;
static constexpr uint8_t FAULT_CAUSE_OVERTEMPERATURE = 0x08;
static constexpr uint8_t FAULT_CLEAR_PAYLOAD[FAULT_CLEAR_CAN_DLC] = {
    0x03, 0x7F, 0x20, 0x22, 0x00, 0x00, 0x00, 0x00
};

static constexpr int FAULT_EEPROM_MAGIC_ADDRESS = 0;
static constexpr int FAULT_EEPROM_STATE_ADDRESS = 1;
static constexpr int FAULT_EEPROM_CAUSES_ADDRESS = 2;
static constexpr int FAULT_EEPROM_UNDERVOLTAGE_VALUE_ADDRESS = 3;
static constexpr int FAULT_EEPROM_OVERVOLTAGE_VALUE_ADDRESS = 5;
static constexpr int FAULT_EEPROM_OVERCURRENT_VALUE_ADDRESS = 7;
static constexpr int FAULT_EEPROM_OVERTEMPERATURE_VALUE_ADDRESS = 9;
static constexpr uint8_t FAULT_EEPROM_MAGIC = 0xB5;
static constexpr uint8_t FAULT_STATE_CLEAR = 0x00;
static constexpr uint8_t FAULT_STATE_LATCHED = 0xA5;
static constexpr uint8_t FAULT_STATE_CLEAR_ON_RESTART = 0x5A;

void initLatcher();

void handleFaultClearCommand();
bool isBpsFaultLatched();
void latchBpsFault();

#endif
