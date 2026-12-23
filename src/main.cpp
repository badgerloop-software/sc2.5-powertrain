#include "canPowertrain.h"
#include "IOManagement.h"
#include "latcher.h"
#include "zephyrcan.h"
#include <zephyr/logging/log.h>
#include "const.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define CAN_SEND_DELAY     50 //ms
#define BATT_CHECK_DELAY   50 //ms

#define CAN_TX_STACK_SIZE  2048
#define CAN_TX_PRIORITY    8 

K_THREAD_STACK_DEFINE(can_tx_stack, CAN_TX_STACK_SIZE);
static struct k_thread can_tx_thread;

static void canTxTask(void *p1, void *p2, void *p3) {
    CANPowertrain *canBus = static_cast<CANPowertrain *>(p1);

    while (1) {
        canBus->sendPowertrainData();
        k_msleep(CAN_SEND_DELAY);
    }
}

int main() {
    initIO();
    initLatcher();

    static CANPowertrain canBus(canDev, CAN_IDS, sizeof(CAN_IDS)/sizeof(CAN_IDS[0]));
    canBus.begin();
    if (canBus.canStatus() != CAN_OK) {
        LOG_ERR("CAN init failed: %d", canBus.canStatus());
        return -1;
    }

    k_thread_create(&can_tx_thread, can_tx_stack, K_THREAD_STACK_SIZEOF(can_tx_stack),
                    canTxTask, &canBus, NULL, NULL,
                    CAN_TX_PRIORITY, 0, K_NO_WAIT);
    LOG_INF("Setup done");

    while (1) {
        canBus.updateBatteryEnable();
        if (canBus.canStatus() != CAN_OK)
        {
            LOG_ERR("CAN init failed: %d", canBus.canStatus());
            set_mcu_batt_en(false);
            return -1;
        }

        k_msleep(BATT_CHECK_DELAY);
    }

    return 0;
}
