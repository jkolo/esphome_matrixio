// Direction of arrival with a simulated source: a wideband sound from a known angle reaches every microphone
// with its geometric delay, plus independent noise. Channel 0 may be a broken microphone.
#include "microphone/direction_estimator.cpp"

#include <cstdint>
#include <new>
#include <random>

#include "check.h"

using namespace esphome::matrixio;

// The estimator reads its frame from memory that only allows whole words
static const WordMemory &words(const int16_t *frame) {
  static const size_t BYTES = DirectionEstimator::CHANNELS * DirectionEstimator::FRAME * sizeof(int16_t);
  static WordMemory memory;
  if (!memory.ready()) memory.allocate(BYTES);
  memory.write(0, frame, BYTES);
  return memory;
}

static size_t allocated = 0;
void *operator new(size_t size) {
  allocated += size;
  return std::malloc(size);
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }

static const float POSITIONS[8][2] = {
    {+0.000000f, +0.000000f}, {-0.038133f, +0.003576f}, {-0.020980f, +0.032043f}, {+0.011971f, +0.036381f},
    {+0.035908f, +0.013323f}, {+0.032805f, -0.019767f}, {+0.004999f, -0.037972f}, {-0.026571f, -0.027584f}};
static const int N = DirectionEstimator::FRAME;

enum class Channel0 { WORKING, SILENT, NOISY };

class Scene {
 public:
  Scene(float angle_deg, Channel0 channel0) : channel0_(channel0) {
    const double rad = angle_deg * M_PI / 180.0;
    for (int c = 0; c < 8; c++) tau_[c] = (POSITIONS[c][0] * std::cos(rad) + POSITIONS[c][1] * std::sin(rad)) / 343.0;
    std::uniform_real_distribution<double> phase(0, 2 * M_PI), freq(300, 2000);
    for (int i = 0; i < TONES; i++) {
      freq_[i] = freq(rng_);
      phase_[i] = phase(rng_);
    }
  }
  // Signal to noise ratio 10 dB: tones with a total RMS of 1000, noise with an RMS of 316
  const int16_t *frame(bool sound) {
    std::normal_distribution<double> noise(0, 316);
    const double amplitude = sound ? 1000.0 * std::sqrt(2.0 / TONES) : 0.0;
    for (int c = 0; c < 8; c++) {
      for (int i = 0; i < N; i++) {
        double v = noise(rng_);
        if (sound) {
          const double t = (position_ + i) / 16000.0 + tau_[c];
          for (int k = 0; k < TONES; k++) v += amplitude * std::cos(2 * M_PI * freq_[k] * t + phase_[k]);
        }
        if (c == 0 && channel0_ == Channel0::SILENT) v = 0;
        if (c == 0 && channel0_ == Channel0::NOISY) v = noise(rng_) * 20;
        samples_[c * N + i] = static_cast<int16_t>(std::max(-32768.0, std::min(32767.0, v)));
      }
    }
    position_ += N;
    return samples_;
  }

 private:
  static const int TONES = 40;
  std::mt19937 rng_{42};
  Channel0 channel0_;
  double tau_[8], freq_[TONES], phase_[TONES];
  long position_{0};
  int16_t samples_[8 * N];
};

static float angle_error(float a, float b) {
  const float d = std::fmod(std::fabs(a - b), 360.0f);
  return std::min(d, 360.0f - d);
}

static void test_directions(Channel0 channel0, uint8_t disabled, const char *name) {
  for (int led = 0; led < 18; led++) {
    const float angle = led * 20.0f;
    Scene scene(angle, channel0);
    DirectionEstimator estimator;
    estimator.set_disabled_channels(disabled);
    estimator.setup(POSITIONS, 16000.0f);
    DirectionResult result;
    for (int i = 0; i < 30; i++) result = estimator.process(words(scene.frame(false)));
    CHECK(!result.valid, "%s: noise alone gives a direction", name);
    for (int i = 0; i < 12; i++) result = estimator.process(words(scene.frame(true)));
    CHECK(result.valid && result.confidence > 0.75f, "%s %.0f deg: confidence %.2f", name, angle, result.confidence);
    CHECK(angle_error(result.angle_deg, angle) <= 15.0f, "%s %.0f deg: got %.0f", name, angle, result.angle_deg);
  }
}

// While nobody speaks to the device only one frame per second is analysed. The background must still be known
// when the first frame of speech arrives, and must follow a change at the same speed per second.
static void test_sparse_background() {
  Scene scene(100.0f, Channel0::SILENT);
  DirectionEstimator estimator;
  estimator.set_disabled_channels(1);
  estimator.setup(POSITIONS, 16000.0f);
  for (int i = 0; i < 5; i++) estimator.process(words(scene.frame(false)), 31);
  DirectionResult result;
  for (int i = 0; i < 6; i++) result = estimator.process(words(scene.frame(true)));
  CHECK(result.valid && angle_error(result.angle_deg, 100.0f) <= 15.0f, "after sparse frames: valid %d, %.0f deg",
        result.valid, result.angle_deg);

  Scene loud(0.0f, Channel0::SILENT);
  DirectionEstimator every, sparse;
  for (DirectionEstimator *e : {&every, &sparse}) {
    e->setup(POSITIONS, 16000.0f);
    e->process(words(loud.frame(false)));
  }
  for (int i = 0; i < 310; i++) every.process(words(loud.frame(true)));
  for (int i = 0; i < 10; i++) sparse.process(words(loud.frame(true)), 31);
  const int16_t *last = loud.frame(true);  // compare the backgrounds with the same frame
  const DirectionResult a = every.process(words(last)), b = sparse.process(words(last));
  CHECK(std::fabs(a.over_floor_db - b.over_floor_db) < 1.5f, "background after 10 s: %.1f dB and %.1f dB",
        a.over_floor_db, b.over_floor_db);
}

// A direction from before a pause must not leak into the next conversation
static void test_pause_forgets_direction() {
  Scene first(0.0f, Channel0::SILENT), second(180.0f, Channel0::SILENT);
  DirectionEstimator estimator;
  estimator.set_disabled_channels(1);
  estimator.setup(POSITIONS, 16000.0f);
  for (int i = 0; i < 10; i++) estimator.process(words(first.frame(false)));
  for (int i = 0; i < 30; i++) estimator.process(words(first.frame(true)));
  estimator.process(words(second.frame(false)), 31);
  DirectionResult result = estimator.process(words(second.frame(true)));
  CHECK(angle_error(result.angle_deg, 180.0f) <= 15.0f, "first frame after a pause: %.0f deg", result.angle_deg);
}

// A frame of zeros (glitch of the bus) must not become the background
static void test_empty_frame() {
  Scene scene(0.0f, Channel0::SILENT);
  DirectionEstimator estimator;
  estimator.set_disabled_channels(1);
  estimator.setup(POSITIONS, 16000.0f);
  const std::vector<int16_t> zeros(8 * N, 0);
  estimator.process(words(zeros.data()), 1);
  DirectionResult r;
  for (int i = 0; i < 10; i++) r = estimator.process(words(scene.frame(false)), 1);
  CHECK(r.over_floor_db < 6.0f, "noise is %.0f dB over an empty frame", r.over_floor_db);
}

static void test_channel_levels() {
  Scene scene(0.0f, Channel0::SILENT);
  DirectionEstimator estimator;
  estimator.setup(POSITIONS, 16000.0f);
  const DirectionResult result = estimator.process(words(scene.frame(false)));
  CHECK(result.channel_dbfs[0] <= -90, "silent channel: %d dBFS", result.channel_dbfs[0]);
  // RMS 316 of 32768 is -40 dBFS
  for (int c = 1; c < 8; c++)
    CHECK(std::abs(result.channel_dbfs[c] + 40) <= 1, "channel %d: %d dBFS", c, result.channel_dbfs[c]);
}

static void test_memory() {
  allocated = 0;
  DirectionEstimator estimator;
  estimator.setup(POSITIONS, 16000.0f);
  const size_t heap = allocated + sizeof(estimator);
  std::printf("estimator: %zu bytes of RAM\n", heap);
  CHECK(heap <= 12 * 1024, "estimator needs %zu bytes", heap);
}

int main() {
  test_directions(Channel0::WORKING, 0, "all microphones");
  test_directions(Channel0::SILENT, 1, "channel 0 silent");
  test_directions(Channel0::NOISY, 1, "channel 0 noisy");
  test_sparse_background();
  test_pause_forgets_direction();
  test_empty_frame();
  test_channel_levels();
  test_memory();
  return report("direction_estimator");
}
