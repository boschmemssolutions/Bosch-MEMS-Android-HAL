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

#include "StillnessMonitor.h"

#include <log/log.h>

#include <algorithm>
#include <cmath>

namespace bosch::sensors {

StillnessMonitor::StillnessMonitor()
  : mLinThreshold(kLinThreshold),
    mVarThreshold(kVarThreshold),
    mGravTau(kGravTauMs / 1000.0f),
    mGravFreeze(kGravFreeze),
    mMagSanity(kMagSanity),
    mStalenessNs(static_cast<int64_t>(kStalenessMs) * 1000000LL),
    // 1 s: a longer gap means the sensor restarted; drop the stale window.
    mGapNs(1000000000LL),
    mReseedNs(static_cast<int64_t>(kReseedMs) * 1000000LL) {}

void StillnessMonitor::updateAccel(float ax, float ay, float az, int64_t timestampNs) {
  const int64_t dtNs = timestampNs - mLastTsNs;
  const bool gap = (mLastTsNs != 0) && (dtNs <= 0 || dtNs > mGapNs);

  // Track gravity with a slow EMA of the acceleration vector. Seed it only once (first sample
  // ever) and keep it across gaps: the IMU is rigidly mounted, so gravity in the body frame is
  // constant, and re-seeding from a possibly-moving sample (e.g. mid-turn after a restart) would
  // corrupt the reference. A contaminated seed instead produces a persistent residual that keeps
  // the gate non-stationary until a genuine rest re-converges it.
  if (!mGravInit) {
    mGravX = ax;
    mGravY = ay;
    mGravZ = az;
    mGravInit = true;
  } else if (!gap) {
    const double rx = static_cast<double>(ax) - mGravX;
    const double ry = static_cast<double>(ay) - mGravY;
    const double rz = static_cast<double>(az) - mGravZ;
    const double rmag = std::sqrt(rx * rx + ry * ry + rz * rz);
    // Adapt only when the linear acceleration is small (near rest). Above the freeze level the
    // estimate is held, so a sustained turn/braking cannot bleed its acceleration into gravity.
    if (rmag < mGravFreeze) {
      double alpha = (mGravTau > 0.0f) ? (static_cast<double>(dtNs) * 1e-9 / mGravTau) : 1.0;
      if (alpha > 1.0) alpha = 1.0;
      mGravX += alpha * rx;
      mGravY += alpha * ry;
      mGravZ += alpha * rz;
    }
  }
  mLastTsNs = timestampNs;

  if (gap) {
    // Time discontinuity: drop the stale rolling window (keep the gravity estimate) and report
    // non-stationary until the window refills.
    mHead = 0;
    mCount = 0;
    mSumX = mSumY = mSumZ = 0;
    mSumSqX = mSumSqY = mSumSqZ = 0;
    mStationary.store(false, std::memory_order_relaxed);
    mTimestampNs.store(timestampNs, std::memory_order_relaxed);
    return;
  }

  // Maintain a sliding time window (single writer: the accelerometer thread). Evict samples that
  // have fallen outside kWindowNs, subtracting them from the running sums.
  const int64_t cutoff = timestampNs - kWindowNs;
  while (mCount > 0) {
    const size_t oldest = (mHead + kMaxSamples - mCount) % kMaxSamples;
    if (mBufTs[oldest] >= cutoff) {
      break;
    }
    mSumX -= mBufX[oldest];
    mSumY -= mBufY[oldest];
    mSumZ -= mBufZ[oldest];
    mSumSqX -= static_cast<double>(mBufX[oldest]) * mBufX[oldest];
    mSumSqY -= static_cast<double>(mBufY[oldest]) * mBufY[oldest];
    mSumSqZ -= static_cast<double>(mBufZ[oldest]) * mBufZ[oldest];
    mCount--;
  }
  // Overflow guard: at an ODR high enough to fill the ring within the window, drop the oldest
  // sample to make room (when full, mHead points at the oldest slot).
  if (mCount == kMaxSamples) {
    const size_t oldest = mHead;
    mSumX -= mBufX[oldest];
    mSumY -= mBufY[oldest];
    mSumZ -= mBufZ[oldest];
    mSumSqX -= static_cast<double>(mBufX[oldest]) * mBufX[oldest];
    mSumSqY -= static_cast<double>(mBufY[oldest]) * mBufY[oldest];
    mSumSqZ -= static_cast<double>(mBufZ[oldest]) * mBufZ[oldest];
    mCount--;
  }

  mBufX[mHead] = ax;
  mBufY[mHead] = ay;
  mBufZ[mHead] = az;
  mBufTs[mHead] = timestampNs;
  mSumX += ax;
  mSumY += ay;
  mSumZ += az;
  mSumSqX += static_cast<double>(ax) * ax;
  mSumSqY += static_cast<double>(ay) * ay;
  mSumSqZ += static_cast<double>(az) * az;
  mHead = (mHead + 1) % kMaxSamples;
  mCount++;

  // Refresh the timestamp so the consumer can judge freshness even before the window has enough
  // samples for a reliable verdict.
  if (mCount < kMinSamples) {
    mStationary.store(false, std::memory_order_relaxed);
    mTimestampNs.store(timestampNs, std::memory_order_relaxed);
    return;
  }

  const double n = static_cast<double>(mCount);
  const double meanX = mSumX / n;
  const double meanY = mSumY / n;
  const double meanZ = mSumZ / n;
  const double varX = std::max(0.0, mSumSqX / n - meanX * meanX);
  const double varY = std::max(0.0, mSumSqY / n - meanY * meanY);
  const double varZ = std::max(0.0, mSumSqZ / n - meanZ * meanZ);

  // Linear (gravity-compensated) acceleration: |mean(a) - g_hat|. Unlike ||a| - g|, this observes
  // horizontal/centripetal acceleration at full magnitude, so steady turns are rejected.
  const double lrx = meanX - mGravX;
  const double lry = meanY - mGravY;
  const double lrz = meanZ - mGravZ;
  const double linAccel = std::sqrt(lrx * lrx + lry * lry + lrz * lrz);
  const bool lowLinear = linAccel < mLinThreshold;
  // Low per-axis variance: rejects vibration and rotation-induced acceleration changes.
  const bool lowVariance = (varX < mVarThreshold) && (varY < mVarThreshold) && (varZ < mVarThreshold);
  // Loose absolute-magnitude guard: catches free-fall, strong acceleration/braking and a strongly
  // contaminated gravity seed (cases where |a| departs from g regardless of the EMA reference).
  const double mag = std::sqrt(meanX * meanX + meanY * meanY + meanZ * meanZ);
  const bool magOk = std::fabs(mag - GRAVITY) < mMagSanity;

  const bool stationary = lowLinear && lowVariance && magOk;

  // Escape hatch for a contaminated gravity seed. If the raw magnitude looks like rest (magOk) with
  // low variance, yet the linear residual stays above the freeze level, the EMA reference itself is
  // wrong (e.g. seeded mid-motion after a restart): the freeze condition then self-locks and the
  // gate can never re-converge, starving the bias estimator for the whole session. A banked curve
  // does NOT produce this pattern (its linear residual is small, not large), so a sustained
  // occurrence uniquely indicates a bad reference. Once it persists past mReseedNs, snap the EMA to
  // the current mean so normal operation resumes.
  if (magOk && lowVariance && !lowLinear) {
    mContradictAccumNs += dtNs;
    if (mContradictAccumNs >= mReseedNs) {
      mGravX = meanX;
      mGravY = meanY;
      mGravZ = meanZ;
      mContradictAccumNs = 0;
      ALOGD("StillnessMonitor: re-seeded gravity reference (contaminated seed recovered)");
    }
  } else {
    mContradictAccumNs = 0;
  }

  // Log the first verdict and every rest<->motion transition only (transitions are rare, so this
  // is self-throttling). Its presence in logcat is the direct proof that StillnessMonitor is live
  // and feeding the bias estimator.
  if (!mEverLogged || stationary != mStationary.load(std::memory_order_relaxed)) {
    mEverLogged = true;
    ALOGD("StillnessMonitor: %s (linAccel=%.3f m/s^2, varMax=%.4f (m/s^2)^2, |a|=%.3f m/s^2)",
          stationary ? "STATIONARY" : "moving", linAccel, std::max({varX, varY, varZ}), mag);
  }

  mStationary.store(stationary, std::memory_order_relaxed);
  mTimestampNs.store(timestampNs, std::memory_order_relaxed);
}

bool StillnessMonitor::isStationary(int64_t timestampNs, bool& fresh) const {
  const int64_t accTs = mTimestampNs.load(std::memory_order_relaxed);
  if (accTs == 0) {
    // No accelerometer data has been observed yet (sensor disabled / not started).
    fresh = false;
    return false;
  }

  const int64_t age = timestampNs - accTs;
  // Reject stale verdicts. The symmetric bound also tolerates minor cross-stream reordering, since
  // the two devices are not sample-synchronized.
  if (age > mStalenessNs || age < -mStalenessNs) {
    fresh = false;
    return false;
  }

  fresh = true;
  return mStationary.load(std::memory_order_relaxed);
}

}  // namespace bosch::sensors
