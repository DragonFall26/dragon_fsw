#ifndef ESP_HEAP_CAPS_MOCK_H
#define ESP_HEAP_CAPS_MOCK_H

#include <cstddef>
#include <cstdint>

#define MALLOC_CAP_8BIT (1 << 2)

// guess for an esp32 after boot. sets the log ring size, so check against the board's boot print
inline size_t heap_caps_get_largest_free_block(uint32_t) { return 110 * 1024; }
inline size_t heap_caps_get_free_size(uint32_t) { return 150 * 1024; }

#endif
