#pragma once

#include <esp_task_wdt.h>

#define taskYIELD() do { ++freeink_usb_msc_test::taskYields; } while (0)