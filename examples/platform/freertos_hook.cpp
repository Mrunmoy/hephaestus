// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "FreeRTOS.h"
#include "hephaestus/hal/gpio.hpp"
#include "task.h"

static void blink_task(void*)
{
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

int main()
{
    if (xTaskCreate(blink_task, "blink", 256U, nullptr, 1U, nullptr) != pdPASS)
    {
        return 1;
    }
    vTaskStartScheduler();
    return 1;
}
