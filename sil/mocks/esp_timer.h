#ifndef ESP_TIMER_MOCK_H
#define ESP_TIMER_MOCK_H

// STUB (H7): timers are created but never fire. no backup chute, cutters never turn off

#include <cstdint>
#include "esp_system.h"

typedef void (*esp_timer_cb_t)(void *arg);
typedef struct esp_timer *esp_timer_handle_t;

typedef struct {
  esp_timer_cb_t callback;
  void *arg;
  int dispatch_method;
  const char *name;
  bool skip_unhandled_events;
} esp_timer_create_args_t;

inline esp_err_t esp_timer_create(const esp_timer_create_args_t *, esp_timer_handle_t *h) {
  *h = nullptr;
  return ESP_OK;
}
inline esp_err_t esp_timer_start_once(esp_timer_handle_t, uint64_t) { return ESP_OK; }
inline esp_err_t esp_timer_stop(esp_timer_handle_t) { return ESP_OK; }

#endif
