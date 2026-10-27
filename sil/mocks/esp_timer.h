#ifndef ESP_TIMER_MOCK_H
#define ESP_TIMER_MOCK_H

// one-shot timers (H7). the harness calls sil::timers_run() every 1 ms step, so a timer
// fires up to 1 ms late, and only between loop() calls: no races with loop() (see blind spots)

#include <cstdint>
#include "esp_system.h"

typedef void (*esp_timer_cb_t)(void *arg);

struct esp_timer {
  esp_timer_cb_t cb;
  void *arg;
  uint64_t deadline_us;
  bool active;
};
typedef struct esp_timer *esp_timer_handle_t;

typedef struct {
  esp_timer_cb_t callback;
  void *arg;
  int dispatch_method;
  const char *name;
  bool skip_unhandled_events;
} esp_timer_create_args_t;

esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *h);
esp_err_t esp_timer_start_once(esp_timer_handle_t h, uint64_t us);
esp_err_t esp_timer_stop(esp_timer_handle_t h);

namespace sil { void timers_run(); }

#endif
