#ifndef __CAN_POWERTRAIN_H__
#define __CAN_POWERTRAIN_H__

#include <atomic>
#include "zephyrcan.h"
#include "const.h"

struct FaultEvent {
    uint8_t status;
    uint16_t raw;
    float value;
};

class CANPowertrain : public ZephyrCAN {
    private:
        bool bps_startup_grace_started;
        unsigned long first_bps_message_time;
        // Set by the CAN receive thread, read by main and the CAN send thread
        std::atomic<bool> fault_detected;

        uint16_t decodeUint16(uint8_t byte_1, uint8_t byte_2) const;
        float decodeCellVoltage(uint8_t byte_1, uint8_t byte_2) const;
        float decodePackCurrent(uint8_t byte_1, uint8_t byte_2) const;
        bool isFaultClearCommand(const struct can_frame& msg) const;
        bool shouldMonitorBpsFaults();

        /**
         * @param msg The CAN message to check for temp faults.
         * @return Returns true if the message contains a fault; otherwise returns false.
         */
        bool handleTempMsg(const struct can_frame& msg);

        /**
         * @param msg The CAN message to check for electrical faults.
         * @return Returns true if the message contains a fault; otherwise returns false.
         */
        bool handleElectricalMsg(const struct can_frame& msg);

    public:
        CANPowertrain(const struct device *canDevice, const uint32_t targetIDList[], size_t targetIDListSize, uint32_t frequency = CAN_FREQUENCY);

        /**
         * @param msg The CAN message to process. This function will check for fault clear commands and handle temperature and electrical messages.
         * If a fault is detected, it will be added to the fault_events_queue.
         */
        void readHandler(struct can_frame * msg);

        /**
         * @brief Turns the battery off on an estop or BPS fault, and latches the fault. Never waits on the CAN bus.
         * It should be called periodically from a thread that does not send CAN messages.
         */
        void updateBatteryEnable();

        /**
         * @brief Sends powertrain data over CAN. This function is responsible for packaging and sending the relevant powertrain data to the CAN bus.
         * It should be called periodically to ensure that the powertrain data is transmitted at the desired frequency.
         * It can block while no other board is on the bus, so run it in its own thread.
         */
        void sendPowertrainData();
};

#endif
