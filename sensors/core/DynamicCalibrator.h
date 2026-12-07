/*
 * Parts of this file are created by GenAI by using GitHub Copilot.
 *
 * Copyright (C) 2026 Robert Bosch GmbH
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef ANDROID_HARDWARE_BOSCH_DYNAMIC_CALIBRATOR_H
#define ANDROID_HARDWARE_BOSCH_DYNAMIC_CALIBRATOR_H

#include <array>
#include <cmath>
#include <memory>
#include <mutex>

#include "StillnessMonitor.h"

namespace bosch {
namespace sensors {

/**
 * Reference the sensor is expected to read while the vehicle is at rest.
 *
 *  - ZeroRate:      a stationary gyroscope reads zero angular rate (plus its bias). The bias is the
 *                   full window mean. Used by the gyroscope.
 *  - GravityRadial: a stationary accelerometer reads the gravity vector (plus its bias). Gravity is
 *                   not observable as "zero", so the reference is the constant-magnitude vector
 *                   g * unit(mean - bias): only the component of the reading that changes |a| away
 *                   from g (the radial residual) is attributed to bias. Used by the accelerometer.
 *
 * This is a Tier-1 estimator: at a single mounting orientation the constant gravity-in-body vector
 * is perfectly aliased with a constant accelerometer bias, so only the radial (gravity-aligned)
 * component of the accelerometer bias is observable. Tangential accelerometer bias needs multiple
 * orientations (Tier 2) and is out of scope here.
 */
enum class BiasReference { ZeroRate, GravityRadial };

/**
 * Standalone Kalman-filter dynamic-calibration estimator shared by the gyroscope and accelerometer.
 *
 * Detects stationary periods by monitoring the per-axis variance over a sliding window (plus a
 * cross-sensor stillness gate), then updates a 3-axis bias estimate using a scalar Kalman filter
 * per axis. It operates independently of the composite sensor fusion.
 */
class DynamicCalibrator {
public:
  explicit DynamicCalibrator(BiasReference reference);
  ~DynamicCalibrator() = default;

  /**
   * Process a new sample (gyro in rad/s, accel in m/s^2). Internally detects stationarity and
   * updates the bias estimate. Returns the bias-corrected values.
   */
  std::array<float, 3> process(float x, float y, float z, int64_t timestampNs);

  /**
   * Get the current estimated bias (rad/s for gyro, m/s^2 for accel).
   */
  std::array<float, 3> getBias() const;

  /**
   * Attach the shared accelerometer stillness monitor used as an additional motion gate. May be
   * null, in which case the estimator falls back to variance-only gating.
   */
  void setStillnessMonitor(const std::shared_ptr<StillnessMonitor>& monitor);

  /**
   * Reset the estimator state.
   */
  void reset();

  /**
   * Seed the estimated bias from a previously persisted value (rad/s for gyro, m/s^2 for accel).
   * Marks the estimator as initialised so the seeded value is applied from the first sample, while
   * keeping the initial variance so the filter can still refine it. Values are clamped to the
   * per-reference bias limit.
   */
  void seedBias(const std::array<float, 3>& bias);

private:
  // Tumbling window duration for stationarity detection, expressed in time (not sample count) so
  // the estimator behaves identically across output data rates. At 100 Hz this spans ~64 samples,
  // matching the historical fixed-size window.
  static constexpr int64_t WINDOW_NS = 640000000;  // 640 ms
  // Minimum samples in a window before it is eligible for evaluation. Guards a very-low-ODR window
  // (few samples) from producing a noisy variance estimate that trips the gates.
  static constexpr size_t MIN_SAMPLES = 8;
  static constexpr float GRAVITY = 9.80665f;  // m/s^2

  // Maximum mean rate (relative to the current bias estimate) still considered "at rest" in
  // ZeroRate mode. A steady turn (U-turn, constant-radius curve) has LOW variance but a LARGE mean
  // rate, so the variance test alone falsely accepts it and corrupts the bias. Set above the
  // worst-case cold-start zero-rate offset (measured up to ~5.7 deg/s on SMI230) so the filter can
  // still converge from a cold boot: at cold start the bias estimate is 0, so this gate compares
  // against the full raw offset and MUST exceed it, otherwise the very offset we need to correct is
  // rejected. Kept equal to the bias clamp so any physically-plausible offset can be learned;
  // meaningful turning motion is rejected by Gate 1 (variance) and Gate 3 (accelerometer). Not used
  // in GravityRadial mode (the accelerometer always reads ~g at rest, so a "near-zero mean" test is
  // meaningless there).
  static constexpr float ZERO_RATE_MEAN_THRESHOLD = 0.15f;  // rad/s (~8.6 deg/s)

  // Bias random-walk (process) noise per SECOND. The per-window Q is this scaled by the window's
  // actual duration (Q = PROCESS_NOISE_PER_SEC * windowSec), which keeps the Kalman gain identical
  // across ODRs; a per-sample constant would instead make the gain drift with the sample rate. At
  // the historical 64-sample / 0.64 s window this reproduces the previous per-window Q of ~6.4e-9.
  static constexpr float PROCESS_NOISE_PER_SEC = 1e-8f;
  static constexpr float INITIAL_VARIANCE = 1e-2f;  // bounded initial uncertainty
  // Contiguous stationary time required before the bias is updated, expressed in time (not window
  // count) so it is ODR-invariant. Guards against a cold-start snap onto a transient AND against
  // real-driving false positives: a sub-threshold steady turn (roundabout, gentle curve, short
  // banked ramp) that momentarily slips past the variance/rate/accel gates is rejected unless the
  // "rest" persists longer than any such maneuver. The accumulator resets on any non-stationary
  // window or timestamp gap, so a curve interrupted by a straight never accumulates.
  static constexpr int64_t MIN_STATIONARY_NS = 5000000000;  // 5 s
  // A gap larger than this between consecutive samples (sensor disable/re-enable, scheduling stall)
  // invalidates the running window statistics, which are then dropped (the bias is kept).
  static constexpr int64_t GAP_RESET_NS = 100000000;  // 100 ms

  struct AxisState {
    float bias{0.0f};
    float variance{INITIAL_VARIANCE};
  };

  bool isStationary(int64_t timestampNs) const;
  void addSample(float x, float y, float z);
  void updateBias(int64_t windowDurationNs);
  void resetWindow();
  // Reference reading (per axis) expected at rest, given the current window means.
  std::array<double, 3> referenceAtRest(double meanX, double meanY, double meanZ) const;

  const BiasReference mReference;
  // Per-axis variance ((rad/s)^2 or (m/s^2)^2) still accepted as stationary. Mode dependent.
  const float mVarThreshold;
  // Measurement noise for the scalar Kalman update. Mode dependent.
  const float mMeasurementNoise;
  // Hard physical clamp on |bias|. A genuine offset is small; anything larger means the estimate
  // has been corrupted, so it is clamped back to a sane range. Mode dependent.
  const float mBiasLimit;
  // Apply the near-zero-rate gate (ZeroRate/gyro only).
  const bool mUseZeroRateGate;

  mutable std::mutex mMutex;

  // Running statistics for the current tumbling window (double to stay numerically robust). A
  // tumbling (non-overlapping, reset-per-window) window needs only running sums plus a start
  // timestamp - no ring buffer - because samples are never individually evicted.
  double mSumX{0}, mSumY{0}, mSumZ{0};
  double mSumSqX{0}, mSumSqY{0}, mSumSqZ{0};
  size_t mWindowSamples{0};   // samples accumulated in the current window
  int64_t mWindowStartNs{0};  // timestamp of the first sample in the current window

  // Per-axis Kalman filter state.
  AxisState mStateX{};
  AxisState mStateY{};
  AxisState mStateZ{};

  // Timestamp gap detection and contiguous-stillness accounting.
  int64_t mLastTimestampNs{0};
  int64_t mStationaryAccumNs{0};  // contiguous stationary time accumulated across windows

  // Shared accelerometer stillness gate. When a fresh verdict exists it gates the bias update. When
  // it is absent or stale (e.g. a gyro-only run with the accelerometer disabled) the estimator
  // falls back to the gyro-only variance/zero-rate gates (fail-open) so it can still converge; with
  // the accelerometer active (the normal in-vehicle case) this gate stays effective and vetoes a
  // steady turn. For a fail-closed automotive policy, require a fresh verdict here instead.
  std::shared_ptr<StillnessMonitor> mStillnessMonitor{};

  bool mInitialized{false};
};

}  // namespace sensors
}  // namespace bosch

#endif  // ANDROID_HARDWARE_BOSCH_DYNAMIC_CALIBRATOR_H
