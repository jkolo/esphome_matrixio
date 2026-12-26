#pragma once

#include <cstdint>
#include <vector>

#include "../word_memory.h"

namespace esphome {
namespace matrixio {

struct DirectionResult {
  bool valid{false};       // enough coherent sound for a trustworthy direction
  float angle_deg{0.0f};   // towards the source, counter-clockwise from +x of the microphone coordinates
  float confidence{0.0f};  // 0..1, about 0.1..0.2 for noise, towards 1 for a single coherent source
  float level_db{0.0f};    // band level, for logging
  float over_floor_db{0.0f};  // band level above the tracked background level
  int8_t channel_dbfs[8]{};   // level of every microphone, to find a broken one
  bool background{false};     // frame from a pause, only used to follow the background level
};

/**
 * Broadband direction of arrival estimate for a planar microphone array (SRP-PHAT).
 *
 * Every frame is windowed and transformed, the phase of each microphone is normalised (PHAT) and the
 * steered response power is evaluated for a ring of directions in the band where the array does not
 * alias (about 300 Hz to 2 kHz for the 77 mm MATRIX Voice ring). Only bins that clearly stand out of a
 * slowly tracked noise floor take part, so noise does not produce a direction.
 *
 * Needs about 12 kB of RAM, the constant tables are in flash.
 */
class DirectionEstimator {
 public:
  static const int FRAME = 512;
  static const int CHANNELS = 8;
  static const int ANGLES = 36;  // 10 degree steps, the peak is interpolated
  static const int BIN_LO = 10;  // 312 Hz at 16 kHz
  static const int BIN_HI = 64;  // 2 kHz
  static const int BINS = BIN_HI - BIN_LO + 1;

  // Channels to ignore, one bit each, e.g. a broken microphone (it would lower the confidence or hide the direction)
  void set_disabled_channels(uint8_t mask) { this->disabled_channels_ = mask; }

  // positions: metres (x, y) per channel
  void setup(const float positions[][2], float sample_rate);
  // samples: blocks of FRAME samples per channel, one after another
  // elapsed_frames: frames since the previous call, more than 1 if frames were left out
  DirectionResult process(const WordMemory &samples, uint32_t elapsed_frames = 1);

  float valid_threshold{0.62f};
  float min_band_over_floor{8.0f};  // band energy must exceed the tracked floor by this factor (about 9 dB)

 private:
  void fft_();

  // Opposite directions have opposite delays, so only half of the ring is stored
  static const int STORED_ANGLES = ANGLES / 2;

  uint8_t disabled_channels_{0};
  std::vector<int16_t> channel_;  // samples of one channel
  std::vector<float> re_, im_;    // FFT work buffer

  std::vector<float> spec_re_, spec_im_;  // [channel][bin], phase normalised
  std::vector<float> start_re_, start_im_, step_re_, step_im_;  // steering [stored angle][channel]
  std::vector<float> noise_;                                    // noise floor per bin
  std::vector<float> weight_;                                   // bin weight of this frame
  std::vector<float> srp_;                                      // smoothed power per angle
  float band_floor_{0.0f};
  bool noise_ready_{false};
};

}  // namespace matrixio
}  // namespace esphome
