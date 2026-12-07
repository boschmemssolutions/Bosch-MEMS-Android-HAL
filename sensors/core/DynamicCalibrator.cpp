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

#include "DynamicCalibrator.h"

#include <log/log.h>

#include <algorithm>

namespace bosch::sensors {

namespace {
// Per-axis variance still accepted as stationary.
constexpr float kGyroVarThreshold = 3e-4f;   // (rad/s)^2
constexpr float kAccelVarThreshold = 0.02f;  // (m/s^2)^2
// Scalar Kalman measurement noise.
constexpr float kGyroMeasurementNoise = 1e-4f;   // (rad/s)^2
constexpr float kAccelMeasurementNoise = 1e-3f;  // (m/s^2)^2
// Hard physical clamp on |bias|. Gyro zero-rate offset worst case ~8 deg/s; accel radial offset a
// few hundred mg.
constexpr float kGyroBiasLimit = 0.15f;  // rad/s (~8.6 deg/s)
constexpr float kAccelBiasLimit = 2.0f;  // m/s^2 (~0.2 g)
}  // namespace

DynamicCalibrator::DynamicCalibrator(BiasReference reference)
  : mReference(reference),
    mVarThreshold(reference == BiasReference::ZeroRate ? kGyroVarThreshold : kAccelVarThreshold),
    mMeasurementNoise(reference == BiasReference::ZeroRate ? kGyroMeasurementNoise : kAccelMeasurementNoise),
    mBiasLimit(reference == BiasReference::ZeroRate ? kGyroBiasLimit : kAccelBiasLimit),
    mUseZeroRateGate(reference == BiasReference::ZeroRate) {}

std::array<float, 3> DynamicCalibrator::process(float x, float y, float z, int64_t timestampNs) {
  std::lock_guard<std::mutex> lock(mMutex);

  // Detect timestamp discontinuities (sensor disable/re-enable, scheduling stalls, clock jumps).
  // The accumulated window is no longer contiguous in time, so drop it and keep the bias estimate.
  if (mLastTimestampNs != 0) {
    const int64_t dt = timestampNs - mLastTimestampNs;
    if (dt <= 0 || dt > GAP_RESET_NS) {
      resetWindow();
      mStationaryAccumNs = 0;  // a discontinuity breaks the contiguity of stillness
    }
  }
  mLastTimestampNs = timestampNs;

  if (mWindowSamples == 0) {
    mWindowStartNs = timestampNs;
  }
  addSample(x, y, z);

  // Tumbling time window: evaluate once the accumulated window spans WINDOW_NS, then reset. Using
  // elapsed time from the sample timestamps (rather than a fixed sample count) makes the window
  // duration - and therefore the Kalman update cadence - independent of the output data rate.
  const int64_t windowDurationNs = timestampNs - mWindowStartNs;
  if (windowDurationNs >= WINDOW_NS) {
    if (mWindowSamples >= MIN_SAMPLES && isStationary(timestampNs)) {
      // Accumulate contiguous stationary time; require it to exceed MIN_STATIONARY_NS before
      // trusting the estimate (cold-start / transient guard, ODR-invariant).
      mStationaryAccumNs += windowDurationNs;
      if (mStationaryAccumNs >= MIN_STATIONARY_NS) {
        updateBias(windowDurationNs);
      }
    } else {
      mStationaryAccumNs = 0;
    }
    resetWindow();
  }

  return {x - mStateX.bias, y - mStateY.bias, z - mStateZ.bias};
}

std::array<float, 3> DynamicCalibrator::getBias() const {
  std::lock_guard<std::mutex> lock(mMutex);
  return {mStateX.bias, mStateY.bias, mStateZ.bias};
}

void DynamicCalibrator::setStillnessMonitor(const std::shared_ptr<StillnessMonitor>& monitor) {
  std::lock_guard<std::mutex> lock(mMutex);
  mStillnessMonitor = monitor;
}

void DynamicCalibrator::resetWindow() {
  // Per-window accumulators only. mStationaryAccumNs is intentionally NOT cleared here: it tracks
  // contiguous stillness ACROSS tumbling windows and is reset by the caller on a non-stationary
  // window or a timestamp gap.
  mWindowSamples = 0;
  mWindowStartNs = 0;
  mSumX = mSumY = mSumZ = 0;
  mSumSqX = mSumSqY = mSumSqZ = 0;
}

void DynamicCalibrator::reset() {
  std::lock_guard<std::mutex> lock(mMutex);
  resetWindow();
  mStationaryAccumNs = 0;
  mLastTimestampNs = 0;
  mStateX = {};
  mStateY = {};
  mStateZ = {};
  mInitialized = false;
}

void DynamicCalibrator::seedBias(const std::array<float, 3>& bias) {
  std::lock_guard<std::mutex> lock(mMutex);
  mStateX.bias = std::max(-mBiasLimit, std::min(mBiasLimit, bias[0]));
  mStateY.bias = std::max(-mBiasLimit, std::min(mBiasLimit, bias[1]));
  mStateZ.bias = std::max(-mBiasLimit, std::min(mBiasLimit, bias[2]));
  // Keep the initial uncertainty so the filter can still refine the seeded value; mark initialised
  // so the seeded estimate is treated as already converged and applied from the first sample.
  mStateX.variance = INITIAL_VARIANCE;
  mStateY.variance = INITIAL_VARIANCE;
  mStateZ.variance = INITIAL_VARIANCE;
  mInitialized = true;
}

void DynamicCalibrator::addSample(float x, float y, float z) {
  // Tumbling window: just accumulate into the running sums. Samples are dropped en masse when the
  // window is reset, so there is no per-sample eviction and no ring buffer.
  mSumX += x;
  mSumY += y;
  mSumZ += z;
  mSumSqX += static_cast<double>(x) * x;
  mSumSqY += static_cast<double>(y) * y;
  mSumSqZ += static_cast<double>(z) * z;
  mWindowSamples++;
}

std::array<double, 3> DynamicCalibrator::referenceAtRest(double meanX, double meanY, double meanZ) const {
  if (mReference == BiasReference::ZeroRate) {
    // A stationary gyro reads zero rate (plus bias), so the expected reading is zero.
    return {0.0, 0.0, 0.0};
  }

  // GravityRadial: the expected reading is the gravity vector, whose direction is the current
  // gravity-in-body estimate mean - bias, re-scaled to magnitude g. This makes only the radial
  // (magnitude) residual observable as bias, which is the single component identifiable at a fixed
  // mounting orientation.
  const double dx = meanX - mStateX.bias;
  const double dy = meanY - mStateY.bias;
  const double dz = meanZ - mStateZ.bias;
  const double norm = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (norm < 1e-3) {
    // Degenerate (should not happen at rest, where |mean - bias| ~ g); no observation this window.
    return {meanX, meanY, meanZ};
  }
  const double scale = static_cast<double>(GRAVITY) / norm;
  return {dx * scale, dy * scale, dz * scale};
}

bool DynamicCalibrator::isStationary(int64_t timestampNs) const {
  const double n = static_cast<double>(mWindowSamples);
  const double meanX = mSumX / n;
  const double meanY = mSumY / n;
  const double meanZ = mSumZ / n;
  // Population variance from running sums; clamp to >= 0 to absorb float cancellation so a tiny
  // negative result can never trivially "pass" the variance gate.
  const double varX = std::max(0.0, mSumSqX / n - meanX * meanX);
  const double varY = std::max(0.0, mSumSqY / n - meanY * meanY);
  const double varZ = std::max(0.0, mSumSqZ / n - meanZ * meanZ);

  // Gate 1: low motion. Rejects dynamic driving where the reading is changing.
  const bool lowMotion = (varX < mVarThreshold) && (varY < mVarThreshold) && (varZ < mVarThreshold);
  if (!lowMotion) {
    return false;
  }

  // Gate 2 (ZeroRate/gyro only): near-zero rate. A steady turn has low variance but a large mean
  // rate, which Gate 1 alone cannot distinguish from rest. The mean is compared against the current
  // bias estimate, because a truly stationary gyro reads its own bias (nonzero). The accelerometer
  // (GravityRadial) always reads ~g at rest, so this test does not apply there.
  if (mUseZeroRateGate) {
    const double corrX = meanX - mStateX.bias;
    const double corrY = meanY - mStateY.bias;
    const double corrZ = meanZ - mStateZ.bias;
    const bool nearZeroRate = (std::fabs(corrX) < ZERO_RATE_MEAN_THRESHOLD) &&
                              (std::fabs(corrY) < ZERO_RATE_MEAN_THRESHOLD) &&
                              (std::fabs(corrZ) < ZERO_RATE_MEAN_THRESHOLD);
    if (!nearZeroRate) {
      return false;
    }
  }

  // Gate 3: accelerometer stillness. The variance/rate gates above accept a slow steady turn
  // because its sub-threshold motion looks like rest; the accelerometer sees the accompanying
  // centripetal acceleration and vetoes it. The two sensors are not sample-synchronized, so the
  // verdict is matched by timestamp freshness rather than by sample index.
  if (mStillnessMonitor) {
    bool fresh = false;
    const bool accStationary = mStillnessMonitor->isStationary(timestampNs, fresh);
    if (fresh) {
      return accStationary;
    }
    // Accel verdict unavailable or stale (e.g. the accelerometer is not enabled, as in a gyro-only
    // CTS direct-report run): fall back to the gyro-only gates above (fail-open) so the estimator
    // can still converge. On a moving vehicle the framework normally has the accelerometer active,
    // so Gate 3 remains effective there; when it is off there is no cross-check available anyway.
  }

  return true;
}

void DynamicCalibrator::updateBias(int64_t windowDurationNs) {
  // Scalar Kalman filter update per axis using the window mean as the measurement.
  // State: bias (constant process model). Measurement model: z = reference + bias + noise, so the
  // bias observation is (mean - reference) and the innovation is (mean - reference) - bias.
  const double n = static_cast<double>(mWindowSamples);
  const double meanX = mSumX / n;
  const double meanY = mSumY / n;
  const double meanZ = mSumZ / n;
  const std::array<double, 3> ref = referenceAtRest(meanX, meanY, meanZ);
  const float measX = static_cast<float>(meanX - ref[0]);
  const float measY = static_cast<float>(meanY - ref[1]);
  const float measZ = static_cast<float>(meanZ - ref[2]);

  // Process noise is scaled by the window's ACTUAL duration so the Kalman gain is identical across
  // output data rates (the bias random walk accumulates in wall time, not per sample). The
  // measurement noise R is deliberately NOT scaled by the sample count: although a higher-ODR
  // window averages more samples and yields a more precise mean, holding R fixed keeps the filter
  // behaviour reproducible across ODRs (the stated goal). Scaling R by 1/n would instead exploit
  // the extra precision at the cost of ODR-dependent convergence - do not "optimise" it away.
  const float windowSec = static_cast<float>(windowDurationNs) * 1e-9f;
  const float Q = PROCESS_NOISE_PER_SEC * windowSec;
  const float R = mMeasurementNoise;
  const float limit = mBiasLimit;

  auto updateAxis = [Q, R, limit](AxisState& state, float measurement) {
    // Predict
    state.variance += Q;
    // Update
    const float K = state.variance / (state.variance + R);
    state.bias += K * (measurement - state.bias);
    state.variance *= (1.0f - K);
    // Clamp to a physical limit so a corrupted measurement can never drag the bias without bound.
    state.bias = std::max(-limit, std::min(limit, state.bias));
  };

  updateAxis(mStateX, measX);
  updateAxis(mStateY, measY);
  updateAxis(mStateZ, measZ);

  if (!mInitialized) {
    ALOGD("DynamicCalibrator(%s): First convergence, bias=[%.6f, %.6f, %.6f]",
          mReference == BiasReference::ZeroRate ? "gyro" : "accel", mStateX.bias, mStateY.bias, mStateZ.bias);
    mInitialized = true;
  }
}

}  // namespace bosch::sensors
