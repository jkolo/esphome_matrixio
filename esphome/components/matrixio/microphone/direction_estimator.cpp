#include "direction_estimator.h"

#include <algorithm>
#include <cmath>

namespace esphome {
namespace matrixio {

static const float SPEED_OF_SOUND = 343.0f;
static const float PI_F = 3.14159265358979f;

// After a pause of more than this many frames the smoothed direction is out of date
static const uint32_t MAX_GAP_FRAMES = 8;

// Tables computed at compile time, so that they are in flash
struct FftTables {
  float window[DirectionEstimator::FRAME];
  float cos[DirectionEstimator::FRAME / 2];
  float sin[DirectionEstimator::FRAME / 2];
  uint16_t bitrev[DirectionEstimator::FRAME];
};

// Taylor series, std::sin() is not constexpr. x in [-pi, pi]
static constexpr double const_sin(double x) {
  double term = x, sum = x;
  for (int k = 1; k < 16; k++) {
    term *= -x * x / ((2 * k) * (2 * k + 1));
    sum += term;
  }
  return sum;
}

static constexpr FftTables make_tables() {
  constexpr double pi = 3.14159265358979323846;
  constexpr int n = DirectionEstimator::FRAME;
  FftTables t{};
  for (int k = 0; k < n / 2; k++) {
    const double x = 2.0 * pi * k / n;  // 0 .. pi
    t.sin[k] = static_cast<float>(const_sin(x));
    t.cos[k] = static_cast<float>(const_sin(pi / 2 - x));
    // Hann window
    t.window[k] = static_cast<float>(0.5 - 0.5 * const_sin(pi / 2 - x));
    t.window[k + n / 2] = static_cast<float>(0.5 + 0.5 * const_sin(pi / 2 - x));
  }
  for (int i = 0; i < n; i++) {
    int reversed = 0;
    for (int bit = 1, value = i; bit < n; bit <<= 1, value >>= 1) reversed = (reversed << 1) | (value & 1);
    t.bitrev[i] = static_cast<uint16_t>(reversed);
  }
  return t;
}

static constexpr FftTables TABLES = make_tables();

void DirectionEstimator::setup(const float positions[][2], float sample_rate) {
  const int n = FRAME;
  channel_.resize(n);
  re_.resize(n);
  im_.resize(n);

  spec_re_.assign(CHANNELS * BINS, 0.0f);
  spec_im_.assign(CHANNELS * BINS, 0.0f);
  noise_.assign(BINS, 0.0f);
  weight_.assign(BINS, 0.0f);
  srp_.assign(ANGLES, 0.0f);

  // A source in direction u reaches microphone i earlier by tau_i = r_i . u / c, so its bin f has the phase
  // exp(+j 2 pi f tau_i). Compensate with exp(-j 2 pi f tau_i); the phasor of consecutive bins is a
  // constant rotation, so no sin/cos is needed per bin.
  const float bin_hz = sample_rate / n;
  start_re_.resize(STORED_ANGLES * CHANNELS);
  start_im_.resize(STORED_ANGLES * CHANNELS);
  step_re_.resize(STORED_ANGLES * CHANNELS);
  step_im_.resize(STORED_ANGLES * CHANNELS);
  for (int a = 0; a < STORED_ANGLES; a++) {
    const float theta = 2.0f * PI_F * a / ANGLES;
    const float ux = std::cos(theta), uy = std::sin(theta);
    for (int c = 0; c < CHANNELS; c++) {
      const float tau = (positions[c][0] * ux + positions[c][1] * uy) / SPEED_OF_SOUND;
      const float phase0 = 2.0f * PI_F * BIN_LO * bin_hz * tau;
      const float dphase = 2.0f * PI_F * bin_hz * tau;
      start_re_[a * CHANNELS + c] = std::cos(phase0);
      start_im_[a * CHANNELS + c] = -std::sin(phase0);
      step_re_[a * CHANNELS + c] = std::cos(dphase);
      step_im_[a * CHANNELS + c] = -std::sin(dphase);
    }
  }
}

void DirectionEstimator::fft_() {
  const int n = FRAME;
  for (int i = 0; i < n; i++) {
    const int j = TABLES.bitrev[i];
    if (j > i) {
      std::swap(re_[i], re_[j]);
      std::swap(im_[i], im_[j]);
    }
  }
  for (int len = 2; len <= n; len <<= 1) {
    const int half = len / 2, stride = n / len;
    for (int i = 0; i < n; i += len) {
      for (int k = 0; k < half; k++) {
        const float wr = TABLES.cos[k * stride], wi = -TABLES.sin[k * stride];
        const int p = i + k, q = i + k + half;
        const float tr = wr * re_[q] - wi * im_[q];
        const float ti = wr * im_[q] + wi * re_[q];
        re_[q] = re_[p] - tr;
        im_[q] = im_[p] - ti;
        re_[p] += tr;
        im_[p] += ti;
      }
    }
  }
}

DirectionResult DirectionEstimator::process(const WordMemory &samples, uint32_t elapsed_frames) {
  const int n = FRAME;
  const size_t channel_bytes = n * sizeof(int16_t);
  float energy[BINS] = {};
  DirectionResult result;

  int active[CHANNELS], active_count = 0;
  for (int c = 0; c < CHANNELS; c++) {
    float power = 0.0f;
    samples.read(c * channel_bytes, channel_.data(), channel_bytes);
    for (int i = 0; i < n; i++) power += static_cast<float>(channel_[i]) * channel_[i];
    result.channel_dbfs[c] =
        static_cast<int8_t>(std::lround(10.0f * std::log10(power / n / (32768.0f * 32768.0f) + 1e-10f)));
    if ((disabled_channels_ & (1 << c)) == 0) active[active_count++] = c;
  }
  if (active_count == 0) return result;
  if (elapsed_frames > MAX_GAP_FRAMES) std::fill(srp_.begin(), srp_.end(), 0.0f);

  // Two real channels per complex FFT: z = a + j b, A[k] = (Z[k] + conj Z[n-k]) / 2, B[k] = (Z[k] - conj Z[n-k]) / 2j
  for (int first = 0; first < active_count; first += 2) {
    const bool has_second = first + 1 < active_count;
    const int ca = active[first], cb = has_second ? active[first + 1] : 0;
    samples.read(ca * channel_bytes, channel_.data(), channel_bytes);
    for (int i = 0; i < n; i++) re_[i] = channel_[i] * TABLES.window[i];
    if (has_second) {
      samples.read(cb * channel_bytes, channel_.data(), channel_bytes);
      for (int i = 0; i < n; i++) im_[i] = channel_[i] * TABLES.window[i];
    } else {
      std::fill(im_.begin(), im_.end(), 0.0f);
    }
    this->fft_();
    for (int k = BIN_LO; k <= BIN_HI; k++) {
      const float zr = re_[k], zi = im_[k], nr = re_[n - k], ni = im_[n - k];
      const int bin = k - BIN_LO;
      const float ar = 0.5f * (zr + nr), ai = 0.5f * (zi - ni);
      const float ma = std::sqrt(ar * ar + ai * ai) + 1e-9f;
      energy[bin] += ma * ma;
      spec_re_[ca * BINS + bin] = ar / ma;  // PHAT: keep the phase only
      spec_im_[ca * BINS + bin] = ai / ma;
      if (!has_second) continue;
      const float br = 0.5f * (zi + ni), bi = -0.5f * (zr - nr);
      const float mb = std::sqrt(br * br + bi * bi) + 1e-9f;
      energy[bin] += mb * mb;
      spec_re_[cb * BINS + bin] = br / mb;
      spec_im_[cb * BINS + bin] = bi / mb;
    }
  }

  // Noise floor per bin: follows minima immediately and creeps up slowly (about 6 % per second)
  const float rise = std::pow(1.002f, static_cast<float>(elapsed_frames));
  float weight_sum = 0.0f, band_energy = 0.0f;
  for (int b = 0; b < BINS; b++) band_energy += energy[b];
  // An empty frame is a glitch of the bus and must not become the background
  if (band_energy < 1.0f) return result;
  for (int b = 0; b < BINS; b++) {
    if (!noise_ready_ || energy[b] < noise_[b])
      noise_[b] = energy[b];
    else
      noise_[b] *= rise;
    const float snr = energy[b] / (noise_[b] + 1e-6f);
    weight_[b] = std::min(1.0f, std::max(0.0f, (snr - 3.0f) / 5.0f));
    weight_sum += weight_[b];
  }
  if (!noise_ready_ || band_energy < band_floor_)
    band_floor_ = band_energy;
  else
    band_floor_ *= rise;
  noise_ready_ = true;
  const bool loud_enough = band_energy > min_band_over_floor * band_floor_;

  result.level_db = 10.0f * std::log10(band_energy / BINS / active_count + 1.0f);
  result.over_floor_db = 10.0f * std::log10(band_energy / (band_floor_ + 1e-6f));

  if (loud_enough && weight_sum >= 10.0f) {
    for (int a = 0; a < ANGLES; a++) {
      // the opposite direction is the complex conjugate
      const int stored = (a % STORED_ANGLES) * CHANNELS;
      const float sign = a < STORED_ANGLES ? 1.0f : -1.0f;
      float cur_re[CHANNELS], cur_im[CHANNELS], step_im[CHANNELS];
      const float *step_re = &step_re_[stored];
      for (int c = 0; c < CHANNELS; c++) {
        cur_re[c] = start_re_[stored + c];
        cur_im[c] = sign * start_im_[stored + c];
        step_im[c] = sign * step_im_[stored + c];
      }
      float power = 0.0f;
      for (int b = 0; b < BINS; b++) {
        float sum_re = 0.0f, sum_im = 0.0f;
        for (int i = 0; i < active_count; i++) {
          const int c = active[i];
          const float yr = spec_re_[c * BINS + b], yi = spec_im_[c * BINS + b];
          sum_re += yr * cur_re[c] - yi * cur_im[c];
          sum_im += yr * cur_im[c] + yi * cur_re[c];
          const float sr = step_re[c], si = step_im[c];
          const float nr = cur_re[c] * sr - cur_im[c] * si;
          cur_im[c] = cur_re[c] * si + cur_im[c] * sr;
          cur_re[c] = nr;
        }
        power += weight_[b] * (sum_re * sum_re + sum_im * sum_im);
      }
      // 1 = perfectly coherent; the +4 shrinks the value when only a few bins take part (chance coherence)
      const float p = power / (active_count * active_count * (weight_sum + 4.0f));
      srp_[a] = 0.6f * srp_[a] + 0.4f * p;
    }
  } else {
    for (float &p : srp_) p *= 0.9f;
  }

  int best = 0;
  for (int a = 1; a < ANGLES; a++)
    if (srp_[a] > srp_[best]) best = a;
  // parabolic interpolation around the peak
  const float l = srp_[(best + ANGLES - 1) % ANGLES], m = srp_[best], r = srp_[(best + 1) % ANGLES];
  const float denom = l - 2.0f * m + r;
  const float shift = std::fabs(denom) > 1e-9f ? 0.5f * (l - r) / denom : 0.0f;
  result.angle_deg = std::fmod((best + std::max(-0.5f, std::min(0.5f, shift))) * 360.0f / ANGLES + 360.0f, 360.0f);
  result.confidence = m;
  result.valid = m >= valid_threshold;
  return result;
}

}  // namespace matrixio
}  // namespace esphome
