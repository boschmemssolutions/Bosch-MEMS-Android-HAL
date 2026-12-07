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

#ifndef ANDROID_HARDWARE_BOSCH_STILLNESS_MONITOR_H
#define ANDROID_HARDWARE_BOSCH_STILLNESS_MONITOR_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace bosch {
namespace sensors {

/**
 * Shared, lock-free stillness verdict published by the accelerometer and consumed by the
 * gyroscope (and accelerometer) bias estimator.
 *
 * On SMI230 the accelerometer and gyroscope are independent IIO devices (separate threads,
 * unsynchronized sampling); on SMI240/SMI330 they share one device. In all cases both streams use
 * the same kernel timestamp clock domain. "At rest" is a slowly-varying boolean, so sample-level
 * synchronization is unnecessary: the accelerometer publishes a fresh verdict together with its
 * sample timestamp, and the consumer checks the verdict's freshness against its own timestamp.
 *
 * Why this catches the dangerous gyro case: a steady turn at yaw rate omega while moving at speed
 * v produces a horizontal (centripetal) acceleration a_c = v * omega - exactly the slow,
 * low-variance rotation that a gyro-only variance/mean gate mistakes for rest. e.g. v = 15 m/s,
 * omega = 3 deg/s gives a_c ~ 0.78 m/s^2.
 *
 * Critically, this lateral acceleration is orthogonal to gravity, so it barely changes the
 * acceleration *norm*: |a| = sqrt(g^2 + a_c^2), and for a_c = 0.78 the norm only moves by
 * ~0.031 m/s^2 (= a_c^2 / 2g). A ||a| - g| test is therefore far too insensitive to steady turns.
 * Instead we track gravity with a slow EMA and threshold the *linear* (gravity-compensated)
 * acceleration |a - g_hat|, which sees a_c at full magnitude (~0.78, not 0.031).
 */
class StillnessMonitor {
public:
  StillnessMonitor();
  ~StillnessMonitor() = default;

  /**
   * Publish a new accelerometer verdict. Called only from the accelerometer thread (single
   * writer). Samples are calibrated, rotation-applied accelerations in m/s^2.
   */
  void updateAccel(float ax, float ay, float az, int64_t timestampNs);

  /**
   * Query the latest verdict from the consumer thread.
   * @param timestampNs  the consumer sample timestamp (same clock domain as the accel timestamps).
   * @param fresh        set to true when a recent accel verdict exists; false when accel data is
   *                     unavailable or stale, letting the caller pick a fallback policy.
   * @return             true if the accelerometer currently observes stillness.
   */
  bool isStationary(int64_t timestampNs, bool& fresh) const;

private:
  // Sliding window duration for the variance/mean statistics, expressed in time (not sample count)
  // so the verdict is ODR-invariant. Samples older than this are evicted by timestamp.
  static constexpr int64_t kWindowNs = 160000000;  // 160 ms (~16 samples @ 100 Hz, historical size)
  // Ring-buffer capacity, sized for the window at a high accelerometer ODR (160 ms x 3200 Hz). If
  // the rate ever exceeds this, the oldest in-window sample is dropped to make room.
  static constexpr size_t kMaxSamples = 512;
  // Minimum samples required before a stationarity verdict is published (a near-empty window at
  // very low ODR would otherwise give a noisy variance).
  static constexpr size_t kMinSamples = 4;
  static constexpr float GRAVITY = 9.80665f;  // m/s^2

  // Gate tuning lives here in source (deliberately kept out of the vendor prop file, which holds
  // only deployment config). These are algorithm constants and are shared across all Bosch IMU
  // modules.

  // linear (gravity-compensated) accel |a - g_hat| (m/s^2) still accepted as stationary. Observes
  // horizontal/centripetal acceleration at full magnitude, so steady turns are rejected (unlike a
  // ||a| - g| norm test, which is near-blind to them).
  static constexpr float kLinThreshold = 0.2f;

  // per-axis accel variance ((m/s^2)^2) still accepted as stationary (rejects vibration whose mean
  // is ~0).
  static constexpr float kVarThreshold = 0.02f;

  // EMA time constant of the gravity estimate (ms). Long enough that a turn does not bleed into the
  // gravity reference before the bias estimator confirms.
  static constexpr float kGravTauMs = 10000.0f;

  // hold the gravity EMA when |a - g_hat| exceeds this (m/s^2). Set equal to kLinThreshold so
  // gravity only adapts while the gate already considers the sample stationary.
  static constexpr float kGravFreeze = 0.2f;

  // loose ||a| - g| guard (m/s^2) against free-fall, strong acceleration/braking and a contaminated
  // gravity seed.
  static constexpr float kMagSanity = 0.4f;

  // maximum age of an accel verdict the consumer will trust, given the unsynchronized streams.
  static constexpr int kStalenessMs = 150;

  // How long the "contaminated seed" contradiction (raw |a| ~ g and low variance, yet the linear
  // residual |a - g_hat| stays above the freeze level) must persist before the gravity EMA is
  // re-seeded to the current mean. If the HAL starts mid-motion the seed can be wrong, and because
  // the EMA only adapts below the freeze level it would otherwise self-lock and never recover (the
  // gate stays non-stationary for the whole session, starving the bias estimator). This
  // contradiction does NOT arise on a banked curve (there the linear residual is small, not large),
  // so a sustained occurrence uniquely indicates a bad reference rather than genuine motion.
  static constexpr float kReseedMs = 3000.0f;

  const float mLinThreshold;   // m/s^2, |a - g_hat| (linear acceleration) accepted as still
  const float mVarThreshold;   // (m/s^2)^2, per-axis variance accepted as still
  const float mGravTau;        // s, EMA time constant of the gravity estimate
  const float mGravFreeze;     // m/s^2, hold gravity EMA when linear accel exceeds this
  const float mMagSanity;      // m/s^2, loose ||a| - g| guard against free-fall / strong accel
  const int64_t mStalenessNs;  // max verdict age the consumer will trust
  const int64_t mGapNs;        // drop the stale rolling window after a gap this long (sensor restart)
  const int64_t mReseedNs;     // re-seed the gravity EMA after the contradiction persists this long

  // Accelerometer-thread-only sliding-window state. The ring stores per-sample timestamps so old
  // samples can be evicted by time (making the window ODR-invariant). mHead is the next write slot;
  // the oldest valid sample is (mHead - mCount) modulo capacity.
  std::array<float, kMaxSamples> mBufX{};
  std::array<float, kMaxSamples> mBufY{};
  std::array<float, kMaxSamples> mBufZ{};
  std::array<int64_t, kMaxSamples> mBufTs{};
  size_t mHead{0};
  size_t mCount{0};
  double mSumX{0}, mSumY{0}, mSumZ{0};
  double mSumSqX{0}, mSumSqY{0}, mSumSqZ{0};

  // Slow gravity estimate (EMA of the acceleration vector) and timing, accel-thread only. Seeded
  // once from the first sample and kept across gaps: the IMU is rigidly mounted, so gravity in the
  // body frame is constant and re-seeding from a possibly-moving sample would corrupt it.
  bool mGravInit{false};
  double mGravX{0}, mGravY{0}, mGravZ{0};
  int64_t mLastTsNs{0};
  // Accumulated duration of the "contaminated seed" contradiction; re-seeds the EMA past mReseedNs.
  int64_t mContradictAccumNs{0};

  // Accel-thread-only: ensures the first verdict is logged once; subsequent logs fire only on a
  // rest<->motion transition.
  bool mEverLogged{false};

  // Published verdict: written by the accel thread, read by the consumer thread.
  std::atomic<bool> mStationary{false};
  std::atomic<int64_t> mTimestampNs{0};
};

}  // namespace sensors
}  // namespace bosch

#endif  // ANDROID_HARDWARE_BOSCH_STILLNESS_MONITOR_H
