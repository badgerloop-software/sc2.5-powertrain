#ifndef __CONST_H__
#define __CONST_H__

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>

// CAN message definitions
#define BPS_TEMPERATURE_CAN_ID         0x108
#define BPS_TEMPERATURE_CAN_DLC        4
#define BPS_ELECTRICAL_CAN_ID          0x109
#define BPS_ELECTRICAL_CAN_DLC         6
#define POWERTRAIN_FAULT_CAN_ID        0x505
#define POWERTRAIN_FAULT_CAN_DLC       8
#define POWERTRAIN_FAULT_MASK          0x01

// 0x505 byte 1 identifies the first BPS limit violated.
// Bytes 2-3 hold its original unsigned BPS sample (big-endian).
// Bytes 4-7 hold the reading in V, A magnitude, or degrees C as a
// little-endian IEEE 754 float. Parameter NONE means no sample is available.
#define POWERTRAIN_FAULT_PARAMETER_NONE           0x00
#define POWERTRAIN_FAULT_PARAMETER_CELL_OVERVOLT  0x01
#define POWERTRAIN_FAULT_PARAMETER_CELL_UNDERVOLT 0x02
#define POWERTRAIN_FAULT_PARAMETER_OVERCURRENT    0x03
#define POWERTRAIN_FAULT_PARAMETER_OVERTEMP       0x04

// Telemetry sent by sendPowertrainData()
#define I_12V_CAN_ID                   0x500
#define V_12V_CAN_ID                   0x501
#define SUPP_I_CAN_ID                  0x502
#define BATT_I_CAN_ID                  0x503
#define SUPP_V_CAN_ID                  0x504
#define POWERTRAIN_ON_CAN_ID           0x599

#define FAULT_CLEAR_CAN_ID             0x7EB
#define FAULT_CLEAR_CAN_DLC            8

// Each B1/B2 pair is a big-endian unsigned 16-bit value: B1 is the
// most-significant byte and B2 is the least-significant byte.
// Cell voltages use 0.1 mV/bit (34409 represents 3.4409 V).
#ifndef BPS_CELL_VOLTAGE_SCALE_V
#define BPS_CELL_VOLTAGE_SCALE_V       0.0001f
#endif

#define BPS_PACK_CURRENT_ZERO_RAW      0x8000U
#define BPS_PACK_CURRENT_SCALE_A       0.1f

// Inclusive operating limits
#define BPS_CELL_VOLTAGE_MIN_V         2.52f
#define BPS_CELL_VOLTAGE_MAX_V         4.18f
#define BPS_PACK_CURRENT_MIN_A          0U
#define BPS_PACK_CURRENT_MAX_A         35U
#define BPS_TEMPERATURE_MIN_C           4U
#define BPS_TEMPERATURE_MAX_C          56U

// Ignore BPS telemetry faults while its transmitters finish starting up.
#define BPS_FAULT_STARTUP_GRACE_MS     2000UL

static const struct device * const canDev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
static const uint32_t CAN_IDS[] = {BPS_TEMPERATURE_CAN_ID, BPS_ELECTRICAL_CAN_ID, POWERTRAIN_FAULT_CAN_ID 
                                    , FAULT_CLEAR_CAN_ID};

#endif
