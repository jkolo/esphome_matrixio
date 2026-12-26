#pragma once
// Counts who needs the microphone. No dependency on ESPHome, see tests/host.
#include <atomic>

namespace esphome {
namespace matrixio {

// micro_wake_word and voice_assistant share the microphone and stop it independently, the former from its own task.
class Listeners {
 public:
  void add() { count_.fetch_add(1); }
  void remove() {
    int count = count_.load();
    while (count > 0 && !count_.compare_exchange_weak(count, count - 1)) {
    }
  }
  bool any() const { return count_.load() > 0; }

 private:
  std::atomic<int> count_{0};
};

}  // namespace matrixio
}  // namespace esphome
