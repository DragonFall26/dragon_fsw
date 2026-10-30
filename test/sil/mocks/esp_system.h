#ifndef ESP_SYSTEM_MOCK_H
#define ESP_SYSTEM_MOCK_H

// STUB (H9): every boot is a power-on, RTC memory is plain ram

typedef int esp_err_t;
#define ESP_OK   0
#define ESP_FAIL -1

typedef enum {
  ESP_RST_UNKNOWN, ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW, ESP_RST_PANIC,
  ESP_RST_INT_WDT, ESP_RST_TASK_WDT, ESP_RST_WDT, ESP_RST_DEEPSLEEP,
  ESP_RST_BROWNOUT, ESP_RST_SDIO
} esp_reset_reason_t;

inline esp_reset_reason_t esp_reset_reason() { return ESP_RST_POWERON; }

#define RTC_NOINIT_ATTR

#endif
