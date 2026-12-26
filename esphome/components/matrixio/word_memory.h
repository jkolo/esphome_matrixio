#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#ifdef ESP_PLATFORM
#include <esp_heap_caps.h>
#else
#include <cstdlib>
#endif

namespace esphome {
namespace matrixio {

/**
 * Memory for audio that is copied in and out as a whole.
 *
 * The ESP32 has tens of kB of free instruction RAM, which normal allocations never get because it only allows
 * aligned 32 bit accesses (and no floating point ones). Boards without PSRAM need the ordinary RAM elsewhere, so
 * buffers that are only copied live there. Falls back to ordinary RAM where there is none.
 *
 * Offsets must be a multiple of 4. The memory is never freed.
 */
class WordMemory {
 public:
  bool allocate(size_t bytes) {
    const size_t size = (bytes + 3) / 4 * 4;
#ifdef ESP_PLATFORM
    this->words_ = static_cast<volatile uint32_t *>(heap_caps_malloc(size, MALLOC_CAP_32BIT));
#else
    this->words_ = static_cast<volatile uint32_t *>(std::malloc(size));
#endif
    return this->ready();
  }
  bool ready() const { return this->words_ != nullptr; }

  // volatile keeps the compiler from turning the loops into memcpy(), which may access single bytes
  void write(size_t offset, const void *data, size_t length) {
    const uint8_t *from = static_cast<const uint8_t *>(data);
    volatile uint32_t *to = this->words_ + offset / 4;
    for (; length > 0; from += 4) {
      const size_t part = length < 4 ? length : 4;
      uint32_t word = 0;
      std::memcpy(&word, from, part);
      *to++ = word;
      length -= part;
    }
  }
  void read(size_t offset, void *data, size_t length) const {
    uint8_t *to = static_cast<uint8_t *>(data);
    const volatile uint32_t *from = this->words_ + offset / 4;
    for (; length > 0; to += 4) {
      const size_t part = length < 4 ? length : 4;
      const uint32_t word = *from++;
      std::memcpy(to, &word, part);
      length -= part;
    }
  }

 private:
  volatile uint32_t *words_{nullptr};
};

}  // namespace matrixio
}  // namespace esphome
