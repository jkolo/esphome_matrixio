// Loudness of speech for an animation: must move with the syllables, stay dark in steady noise and be in step with
// what is heard from the speaker.
#include "speech_level.h"

#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "check.h"

using namespace esphome::matrixio;

static const int N = 512;  // 32 ms at 16 kHz
static std::mt19937 rng{7};

static float feed(SpeechLevel &level, double rms, double dc = 0) {
  std::normal_distribution<double> noise(dc, rms);
  int16_t samples[N];
  for (auto &s : samples) s = static_cast<int16_t>(std::max(-32768.0, std::min(32767.0, noise(rng))));
  return level.update(samples, N);
}

struct Range {
  float low{1}, high{0};
};

// Speech with 4 syllables per second (125 ms loud, 125 ms quiet) for the given time, over a background
static Range speak(SpeechLevel &level, double background, double speech, int frames) {
  Range r;
  for (int i = 0; i < frames; i++) {
    const float v = feed(level, (i / 4) % 2 == 0 ? speech : background);
    if (i < 8) continue;
    r.low = std::min(r.low, v);
    r.high = std::max(r.high, v);
  }
  return r;
}

static void test_noise_is_dark() {
  SpeechLevel level;
  float highest = 0;
  for (int i = 0; i < 300; i++) {
    const float v = feed(level, 40);
    if (i > 10) highest = std::max(highest, v);
  }
  CHECK(highest < 0.1f, "steady noise reaches %.2f", highest);
}

static void test_syllables() {
  for (double speech : {250.0, 1000.0, 6000.0}) {
    SpeechLevel level;
    for (int i = 0; i < 60; i++) feed(level, 40);
    const Range r = speak(level, 40, speech, 100);
    CHECK(r.high > 0.7f, "speech %.0f: peak only %.2f", speech, r.high);
    CHECK(r.high - r.low > 0.4f, "speech %.0f: %.2f .. %.2f", speech, r.low, r.high);
  }
}

static void test_reacts_at_once() {
  SpeechLevel level;
  for (int i = 0; i < 60; i++) feed(level, 40);
  feed(level, 1000);
  const float second = feed(level, 1000);
  CHECK(second > 0.6f, "64 ms after the start only %.2f", second);
}

static void test_music_in_the_background() {
  SpeechLevel level;
  for (int i = 0; i < 300; i++) feed(level, 400);
  const Range r = speak(level, 400, 1600, 100);
  CHECK(r.high - r.low > 0.25f, "over music: %.2f .. %.2f", r.low, r.high);
}

// Background becomes louder for good: must not stay lit
static void test_new_background() {
  SpeechLevel level;
  for (int i = 0; i < 60; i++) feed(level, 40);
  float v = 1;
  for (int i = 0; i < 31 * 20; i++) v = feed(level, 400);
  CHECK(v < 0.15f, "20 s after a louder background: %.2f", v);
}

// A frame of zeros (glitch of the bus) says nothing about the background
static void test_empty_frame() {
  SpeechLevel level;
  for (int i = 0; i < 60; i++) feed(level, 40);
  const int16_t zeros[N] = {};
  level.update(zeros, N);
  float highest = 0;
  for (int i = 0; i < 60; i++) highest = std::max(highest, feed(level, 40));
  CHECK(highest < 0.1f, "after an empty frame noise reaches %.2f", highest);
}

static void test_dc_offset() {
  SpeechLevel with, without;
  float a = 0, b = 0;
  for (int i = 0; i < 60; i++) feed(with, 40, 3000), feed(without, 40);
  for (int i = 0; i < 4; i++) a = feed(with, 1000, 3000), b = feed(without, 1000);
  CHECK(std::fabs(a - b) < 0.1f, "with offset %.2f, without %.2f", a, b);
}

static void test_playback() {
  CHECK(playback_level(0) == 0.0f, "silence");
  CHECK(playback_level(32767) > 0.95f, "full scale: %.2f", playback_level(32767));
  CHECK(playback_level(3000) > 0.3f && playback_level(3000) < 0.8f, "-21 dBFS: %.2f", playback_level(3000));

  // chunks of 16 ms, written 100 ms before they are heard
  PlaybackLevel playback;
  playback.push(100000, 0.2f);
  playback.push(116000, 0.9f);
  playback.push(132000, 0.1f);
  CHECK(playback.poll(50000) == 0.0f, "light before the sound");
  CHECK(playback.poll(120000) == 0.9f, "loudest of the chunks since the last poll");
  CHECK(playback.poll(125000) == 0.9f, "chunk still playing");
  CHECK(playback.poll(135000) == 0.1f, "next chunk");
  CHECK(playback.poll(135000 + 200000) == 0.0f, "playback is over");

  // nobody polled for a while: old chunks are dropped
  for (int i = 0; i < 100; i++) playback.push(1000000 + i * 16000, 1.0f);
  CHECK(playback.poll(9000000) == 0.0f, "stale chunks");
  playback.push(9010000, 0.5f);
  CHECK(playback.poll(9011000) == 0.5f, "works again");
}

int main() {
  test_noise_is_dark();
  test_syllables();
  test_reacts_at_once();
  test_music_in_the_background();
  test_new_background();
  test_empty_frame();
  test_dc_offset();
  test_playback();
  return report("speech_level");
}
