#include "new_thread1.h"
#include "bt_control.h"

void new_thread1_entry(void *pvParameters)
{
    FSP_PARAMETER_NOT_USED(pvParameters);

    bt_control_init();

    while (1)
    {
        bt_control_task();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
