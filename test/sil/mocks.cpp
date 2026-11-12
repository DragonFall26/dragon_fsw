#include <cstdarg>
#include "Arduino.h"
#include "Wire.h"
#include "LittleFS.h"
#include "esp_timer.h"
#include <memory>
#include <vector>
#include <string>

namespace sil {
uint64_t t_us = 0;
int pins[NPINS] = {0};
int servo_us[NPINS] = {0};
bool imu_present = true;
size_t mag_cal_bytes = 0;
FILE *serial_out = stdout;
}

static std::string usb_in;
static size_t usb_pos = 0;
void sil::usb_type(const char *line) { usb_in += line; usb_in += '\n'; }
int sil::usb_rx_available() { return (int)(usb_in.size() - usb_pos); }
int sil::usb_rx_read() { return usb_pos < usb_in.size() ? (unsigned char)usb_in[usb_pos++] : -1; }

HardwareSerial Serial(0);
TwoWire Wire;
LittleFSFS LittleFS;

static std::vector<std::unique_ptr<esp_timer>> timers;

esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *h) {
  timers.push_back(std::unique_ptr<esp_timer>(new esp_timer{a->callback, a->arg, 0, false}));
  *h = timers.back().get();
  return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t h, uint64_t us) {
  if (h->active) return ESP_FAIL;   // like the real one: already running
  h->deadline_us = sil::t_us + us;
  h->active = true;
  return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t h) {
  if (!h->active) return ESP_FAIL;
  h->active = false;
  return ESP_OK;
}
void sil::timers_run() {
  for (auto &t : timers)
    if (t->active && t->deadline_us <= sil::t_us) { t->active = false; t->cb(t->arg); }
}

unsigned long millis() { return (unsigned long)(sil::t_us / 1000); }
unsigned long micros() { return (unsigned long)sil::t_us; }
void delay(unsigned long ms) { sil::advance_us(ms * 1000ULL); }

void pinMode(uint8_t, uint8_t) {}

void digitalWrite(uint8_t pin, uint8_t val) {
  if (pin < sil::NPINS) sil::pins[pin] = val;
}

size_t HardwareSerial::printf(const char *fmt, ...) {
  if (num != 0 || !sil::serial_out) return 0;
  va_list ap;
  va_start(ap, fmt);
  int n = vfprintf(sil::serial_out, fmt, ap);
  va_end(ap);
  return n < 0 ? 0 : (size_t)n;
}

size_t HardwareSerial::print(const char *s) {
  if (num != 0 || !sil::serial_out) return 0;
  return (size_t)fprintf(sil::serial_out, "%s", s);
}

size_t HardwareSerial::println(const char *s) {
  if (num != 0 || !sil::serial_out) return 0;
  return (size_t)fprintf(sil::serial_out, "%s\n", s);
}
