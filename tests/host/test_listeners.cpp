// The microphone is shared: micro_wake_word stops it at the moment voice_assistant needs it
#include "listeners.h"

#include <atomic>
#include <thread>

#include "check.h"

using namespace esphome::matrixio;

int main() {
  Listeners listeners;
  CHECK(!listeners.any(), "nobody listens at first");
  listeners.add();     // micro_wake_word
  listeners.add();     // voice_assistant
  listeners.remove();  // micro_wake_word stops after the detection
  CHECK(listeners.any(), "stopped although voice_assistant still listens");
  listeners.remove();
  CHECK(!listeners.any(), "nobody is left");
  listeners.remove();  // one stop too many must not swallow the next start
  listeners.add();
  CHECK(listeners.any(), "start after a superfluous stop");
  listeners.remove();

  // micro_wake_word starts and stops from its own task
  auto work = [&] {
    for (int i = 0; i < 200000; i++) listeners.add(), listeners.remove();
  };
  std::thread a(work), b(work);
  a.join(), b.join();
  CHECK(!listeners.any(), "count is off after concurrent use");
  return report("listeners");
}
