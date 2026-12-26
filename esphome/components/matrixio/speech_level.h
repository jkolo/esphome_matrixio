#pragma once
// Loudness of speech as 0..1, for animations that follow its rhythm. No dependency on ESPHome, see tests/host.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace matrixio {

// Level of the microphone, updated once per frame (32 ms). The range adapts: 0 is a little above the background,
// 1 the loudest recent speech, so it works for quiet and loud speakers and with music in the room.
class SpeechLevel {
 public:
  float update(const int16_t *samples, size_t count) {
    if (count == 0) return level_;
    // without the constant offset of the microphone
    int64_t sum = 0, squares = 0;
    for (size_t i = 0; i < count; i++) {
      sum += samples[i];
      squares += static_cast<int32_t>(samples[i]) * samples[i];
    }
    const float mean = static_cast<float>(sum) / count;
    const float power = std::max(0.0f, static_cast<float>(squares) / count - mean * mean);
    // An empty frame is a glitch of the bus, it says nothing about the background
    if (power < 1e-3f) return level_ -= level_ * RELEASE;
    const float db = 10.0f * std::log10(power + 1.0f);

    // The background drops at once (pauses between syllables) and rises slowly, the loudest level the other way round
    if (!ready_) floor_db_ = peak_db_ = db;
    ready_ = true;
    floor_db_ = std::min(db, floor_db_ + FLOOR_RISE_DB);
    peak_db_ = std::max(db, peak_db_ - PEAK_FALL_DB);

    const float low = floor_db_ + MARGIN_DB;
    const float high = std::max(peak_db_, low + MIN_RANGE_DB);
    const float target = std::min(1.0f, std::max(0.0f, (db - low) / (high - low)));
    level_ += (target - level_) * (target > level_ ? ATTACK : RELEASE);
    return level_;
  }
  float get() const { return level_; }

 private:
  static constexpr float FLOOR_RISE_DB = 1.5f * 0.032f;  // 1.5 dB per second
  static constexpr float PEAK_FALL_DB = 3.0f * 0.032f;
  static constexpr float MARGIN_DB = 4.0f;
  static constexpr float MIN_RANGE_DB = 12.0f;
  static constexpr float ATTACK = 0.8f;
  static constexpr float RELEASE = 0.35f;

  float floor_db_{0.0f}, peak_db_{0.0f}, level_{0.0f};
  bool ready_{false};
};

// Loudness of a chunk of an answer from its highest sample: -40 dBFS is 0, -6 dBFS is 1
inline float playback_level(int peak) {
  if (peak <= 0) return 0.0f;
  const float db = 20.0f * std::log10(peak / 32768.0f);
  return std::min(1.0f, std::max(0.0f, (db + 40.0f) / 34.0f));
}

// Levels of the chunks written to the speaker, handed out when they are heard. The FIFO of the FPGA holds up to
// 128 ms, so a level shown at the time of writing would run ahead of the voice. One task pushes, another one polls.
class PlaybackLevel {
 public:
  void push(int64_t heard_at_us, float level) {
    const uint32_t head = head_.load(std::memory_order_relaxed);
    if (head - tail_.load(std::memory_order_acquire) >= SIZE) return;  // nobody polls
    chunks_[head % SIZE] = {heard_at_us, level};
    head_.store(head + 1, std::memory_order_release);
  }

  // Highest level since the last call, 0 if nothing is playing
  float poll(int64_t now_us) {
    uint32_t tail = tail_.load(std::memory_order_relaxed);
    const uint32_t head = head_.load(std::memory_order_acquire);
    float highest = 0.0f;
    bool found = false;
    for (; tail != head && chunks_[tail % SIZE].heard_at_us <= now_us; tail++) {
      const Chunk &chunk = chunks_[tail % SIZE];
      if (now_us - chunk.heard_at_us > STALE_US) continue;
      highest = std::max(highest, chunk.level);
      last_us_ = chunk.heard_at_us;
      found = true;
    }
    tail_.store(tail, std::memory_order_release);
    if (found) {
      level_ = highest;
    } else if (now_us - last_us_ > HOLD_US) {
      level_ = 0.0f;
    }
    return level_;
  }

 private:
  struct Chunk {
    int64_t heard_at_us;
    float level;
  };
  static constexpr uint32_t SIZE = 16;
  static constexpr int64_t STALE_US = 150000;
  static constexpr int64_t HOLD_US = 40000;  // a chunk is 16 ms long at 16 kHz

  Chunk chunks_[SIZE]{};
  std::atomic<uint32_t> head_{0}, tail_{0};
  int64_t last_us_{0};
  float level_{0.0f};
};

}  // namespace matrixio
}  // namespace esphome
