#include "everloop.h"

#include <cstring>

namespace esphome {
namespace matrixio {

static const char *const TAG = "matrixio_everloop";
  Everloop::Everloop() : matrixio::WishboneDevice(EVERLOOP_BASE_ADDRESS), num_leds_(NUMBER_OF_LEDS){
}

void Everloop::setup() {
  RAMAllocator<uint8_t> allocator;
  this->buffer_size_ = this->size() * 4;
  if (!this->internal_accessor_.allocate(allocator, this->size())) {
      esph_log_e(TAG, "Failed to allocate the LED buffer");
      this->mark_failed();
      return;
  }
  this->overlay_ = allocator.allocate(this->buffer_size_);
  this->out_ = allocator.allocate(this->buffer_size_);
  if (this->overlay_ == nullptr || this->out_ == nullptr) {
      esph_log_e(TAG, "Failed to allocate overlay buffers");
      this->mark_failed();
      return;
  }
  memset(this->overlay_, 0, this->buffer_size_);
  this->accessor_ = &this->internal_accessor_;
}

// Write the light state with the overlay added on top (saturating). Without an overlay the state is
// written unchanged.
void Everloop::write_composed_() {
  if (this->is_failed())
    return;
  bool overlay_used = false;
  for (size_t i = 0; i < this->buffer_size_; i++) {
    if (this->overlay_[i] != 0) {
      overlay_used = true;
      break;
    }
  }
  if (!overlay_used) {
    this->wb_write(this->internal_accessor_.color_data, this->buffer_size_);
    return;
  }
  for (size_t i = 0; i < this->buffer_size_; i++) {
    const uint16_t sum = this->internal_accessor_.color_data[i] + this->overlay_[i];
    this->out_[i] = sum > 255 ? 255 : sum;
  }
  this->wb_write(this->out_, this->buffer_size_);
}

float Everloop::get_setup_priority() const { return setup_priority::HARDWARE; }

void Everloop::dump_config() {
  esph_log_config(TAG, "Matrixio Everloop:");
  esph_log_config(TAG, "  LEDs: %d", (int) this->num_leds_);
}

}
}
