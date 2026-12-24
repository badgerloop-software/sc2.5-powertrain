#include "canPowertrain.h"
#include "const.h"
#include "latcher.h"
#include "IOManagement.h"
#include <cstring>
#include <limits>
#include <zephyr/kernel.h>

static_assert(sizeof(float) == sizeof(uint32_t) &&
              std::numeric_limits<float>::is_iec559,
              "Fault CAN readings require IEEE 754 float32");

CANPowertrain::CANPowertrain(const struct device * canDevice, const uint32_t targetIDList[], size_t targetIDListSize, uint32_t frequency) : 
    ZephyrCAN(canDevice, targetIDList, targetIDListSize, frequency),
    bps_startup_grace_started(false),
    first_bps_message_time(0),
    fault_detected(false)
    {}

bool CANPowertrain::handleTempMsg(const struct can_frame& msg) {
    uint16_t lowest_temperature = decodeUint16(msg.data[0], msg.data[1]);
    uint16_t highest_temperature = decodeUint16(msg.data[2], msg.data[3]);

    if (shouldMonitorBpsFaults()) {
        if (highest_temperature > BPS_TEMPERATURE_MAX_C) {
            return true;
        } 
    }
    return false;
}

bool CANPowertrain::handleElectricalMsg(const struct can_frame& msg) {
    uint16_t highest_cell_voltage_raw = decodeUint16(msg.data[0], msg.data[1]);
    uint16_t lowest_cell_voltage_raw = decodeUint16(msg.data[2], msg.data[3]);
    uint16_t pack_current_raw = decodeUint16(msg.data[4], msg.data[5]);

    float highest_cell_voltage = decodeCellVoltage(msg.data[0], msg.data[1]);
    float lowest_cell_voltage = decodeCellVoltage(msg.data[2], msg.data[3]);
    float pack_current = decodePackCurrent(msg.data[4], msg.data[5]);

    if (shouldMonitorBpsFaults()) {
        return highest_cell_voltage > BPS_CELL_VOLTAGE_MAX_V ||
               lowest_cell_voltage > BPS_CELL_VOLTAGE_MAX_V ||
               lowest_cell_voltage < BPS_CELL_VOLTAGE_MIN_V ||
               highest_cell_voltage < BPS_CELL_VOLTAGE_MIN_V ||
               pack_current > BPS_PACK_CURRENT_MAX_A;
    }
    return false;
}

void CANPowertrain::readHandler(struct can_frame * msg) {
    struct can_frame derefMsg = *msg;
    if (isFaultClearCommand(derefMsg)) {
        handleFaultClearCommand();
        return;
    }

    if (derefMsg.id == BPS_TEMPERATURE_CAN_ID &&
        derefMsg.dlc == BPS_TEMPERATURE_CAN_DLC) {
        if (handleTempMsg(derefMsg)) {
            fault_detected = true;
        }
    } else if (derefMsg.id == BPS_ELECTRICAL_CAN_ID &&
               derefMsg.dlc == BPS_ELECTRICAL_CAN_DLC) {
        if (handleElectricalMsg(derefMsg)) {
            fault_detected = true;
        }
    }
}

uint16_t CANPowertrain::decodeUint16(uint8_t byte_1, uint8_t byte_2) const {
    return (static_cast<uint16_t>(byte_1) << 8) |
           static_cast<uint16_t>(byte_2);
}

float CANPowertrain::decodeCellVoltage(uint8_t byte_1, uint8_t byte_2) const {
    return static_cast<float>(decodeUint16(byte_1, byte_2)) *
           BPS_CELL_VOLTAGE_SCALE_V;
}

float CANPowertrain::decodePackCurrent(uint8_t byte_1, uint8_t byte_2) const {
    uint16_t pack_current_raw = decodeUint16(byte_1, byte_2);
    const uint16_t current_magnitude =
        pack_current_raw >= BPS_PACK_CURRENT_ZERO_RAW
            ? pack_current_raw - BPS_PACK_CURRENT_ZERO_RAW
            : BPS_PACK_CURRENT_ZERO_RAW - pack_current_raw;
    return static_cast<float>(current_magnitude) * BPS_PACK_CURRENT_SCALE_A;
}

bool CANPowertrain::isFaultClearCommand(const struct can_frame& msg) const {
    if (msg.id != FAULT_CLEAR_CAN_ID ||
        msg.dlc != FAULT_CLEAR_CAN_DLC) {
        return false;
    }

    for (uint8_t i = 0; i < FAULT_CLEAR_CAN_DLC; ++i) {
        if (msg.data[i] != FAULT_CLEAR_PAYLOAD[i]) {
            return false;
        }
    }
    return true;
}

bool CANPowertrain::shouldMonitorBpsFaults() {
    const unsigned long current_time = k_uptime_get();
    if (!bps_startup_grace_started) {
        first_bps_message_time = current_time;
        bps_startup_grace_started = true;
        return false;
    }

    return current_time - first_bps_message_time >= BPS_FAULT_STARTUP_GRACE_MS;
}

void CANPowertrain::updateBatteryEnable() {
    const bool estop_pressed = !get_estop_mcu();
    const bool active_fault = estop_pressed || fault_detected;
    // Cut the battery first: latching the fault writes to flash, which is slow
    set_mcu_batt_en(!active_fault);

    if (fault_detected && !isBpsFaultLatched()) {
        latchBpsFault();
    }
}

void CANPowertrain::sendPowertrainData() {
    static const uint8_t powertrain_on = 1;

    uint8_t fault_payload[POWERTRAIN_FAULT_CAN_DLC] = {0};
    fault_payload[0] = fault_detected ? POWERTRAIN_FAULT_MASK : 0;

    this->sendMessage(POWERTRAIN_FAULT_CAN_ID, fault_payload, sizeof(fault_payload));

    float i_12v = get_i_12v();
    float v_12v = get_v_12v();
    float supp_i = get_supp_i();
    float batt_i = get_batt_i();
    float supp_v = get_supp_v();

    // TODO: send messages with their respective CAN IDs
    this->sendMessage(I_12V_CAN_ID, (void*)&i_12v, sizeof(float));
    this->sendMessage(V_12V_CAN_ID, (void*)&v_12v, sizeof(float));
    this->sendMessage(SUPP_I_CAN_ID, (void*)&supp_i, sizeof(float));
    this->sendMessage(BATT_I_CAN_ID, (void*)&batt_i, sizeof(float));
    this->sendMessage(SUPP_V_CAN_ID, (void*)&supp_v, sizeof(float));

    this->sendMessage(POWERTRAIN_ON_CAN_ID, (void*)&powertrain_on, sizeof(uint8_t));
}