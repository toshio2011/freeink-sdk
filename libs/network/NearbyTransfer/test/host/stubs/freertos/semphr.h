#pragma once

#include "FreeRTOS.h"

struct FakeSemaphore {};
using SemaphoreHandle_t = FakeSemaphore*;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new FakeSemaphore{}; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
inline void vSemaphoreDelete(SemaphoreHandle_t semaphore) { delete semaphore; }
