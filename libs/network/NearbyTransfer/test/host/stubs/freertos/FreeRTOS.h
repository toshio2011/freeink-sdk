#pragma once

using BaseType_t = int;
using TickType_t = unsigned int;
constexpr BaseType_t pdTRUE = 1;
constexpr TickType_t portMAX_DELAY = 0xFFFFFFFFu;
#define taskYIELD() do { } while (0)
