#ifndef ESP_TASK_WDT_MOCK_H
#define ESP_TASK_WDT_MOCK_H

// STUB (H8): the watchdog never resets anything

#include <cstdint>
#include "esp_system.h"

typedef struct {
  uint32_t timeout_ms;
  uint32_t idle_core_mask;
  bool trigger_panic;
} esp_task_wdt_config_t;

// core 2.x signature, matches esp_arduino_version.h
inline esp_err_t esp_task_wdt_init(uint32_t, bool) { return ESP_OK; }
inline esp_err_t esp_task_wdt_add(void *) { return ESP_OK; }
inline esp_err_t esp_task_wdt_reset() { return ESP_OK; }

#endif
