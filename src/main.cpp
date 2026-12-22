#include "canPowertrain.h"
#include "IOManagement.h"
#include "latcher.h"
#include "zephyrcan.h"
#include <zephyr/logging/log.h>
#include "const.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main() {
    initIO();
    initLatcher();

    static CANPowertrain canBus(canDev, CAN_IDS, sizeof(CAN_IDS)/sizeof(CAN_IDS[0]));
    canBus.begin();
    if (canBus.canStatus() != CAN_OK) {
        LOG_ERR("CAN init failed: %d", canBus.canStatus());
        return -1;
    }
    LOG_INF("Setup done");

    while (1) {
        if (canBus.canStatus() != CAN_OK)
        {
            break;
        }

        k_msleep(1000);
    }

    return 0;
}
