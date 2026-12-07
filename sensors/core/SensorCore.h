/*
 * Parts of this file are created by GenAI by using GitHub Copilot.
 *
 * Copyright (C) 2024,2025,2026 Robert Bosch GmbH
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

#ifndef ANDROID_HARDWARE_BOSCH_SENSOR_CORE_H
#define ANDROID_HARDWARE_BOSCH_SENSOR_CORE_H

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>

#include "FileHandler.h"
#include "ISensorHal.h"
#include "ISensorThread.h"

namespace bosch {
namespace sensors {

constexpr float gravityToAcceleration(float gravity) { return gravity * 9.80665f; }
constexpr float degreeToRad(float degree) { return degree * M_PI / 180.0f; }
constexpr int64_t us_ns(int64_t us) { return us * 1000; }

class SensorCore : public ISensorHal, public ISensorValues, public std::enable_shared_from_this<SensorCore> {
public:
  explicit SensorCore(const std::shared_ptr<ISensorThread> sensorThread);
  ~SensorCore() override;

  // ISensorHal interface
  void registerObserver(const std::shared_ptr<ISensorValues>& observer) override;
  void removeObserver(const std::shared_ptr<ISensorValues>& observer) override;
  bool readSensorTemperature(float* temperature) override;
  void activate(bool enable) override;
  void batch(int64_t samplingPeriodNs, int64_t maxReportLatencyNs) override;
  void flush() override;
  int64_t getOdrNs() const override { return mOdrNs; };
  const SensorData& getSensorData() const override { return mSensorData; }
  const std::array<float, 9>& getRotationMatrix() const override { return mRotationMatrix; }
  const std::array<float, 3>& getLocationVector() const override { return mLocationVector; }

  // ISensorValues interface
  void update(const std::vector<SensorValues>& values) override;

  virtual void init(int deviceNum) = 0;

  // Composite sensor support
  void registerCompositeObserver(const std::shared_ptr<ICompositeObserverCb>& observer);
  void removeCompositeObserver(const std::shared_ptr<ICompositeObserverCb>& observer);
  void activateByType(BoschSensorType type, bool enable);
  void batchByType(BoschSensorType type, int64_t samplingPeriodNs, int64_t maxReportLatencyNs);

  void updateValidTimestampFactor(int64_t odrNs);
  bool isAvailable() const { return mAvailable; }
  std::array<float, 3> getBias() const;

protected:
  void initBase(int deviceNum);

  virtual void enableSensor(bool enable) = 0;
  virtual void setSamplingRate(int64_t samplingPeriodNs, int64_t reportLatencyNs) = 0;

  bool mAvailable{false};
  SensorData mSensorData{};
  std::string mDevice{};

  void readRotationMatrix();
  void readLocationVector();
  void readBias();
  bool readDynamicCalibrationEnabled();
  AccelRange readAccelRange(AccelRange defaultRange);
  GyroRange readGyroRange(GyroRange defaultRange);
  ScanType readScanType(ScanType defaultScanType);

  // Dynamic calibration on/off (vendor property, default enabled). Read once at init; consulted
  // by the accelerometer/gyroscope update path before feeding the dynamic-calibration estimator.
  bool mDynamicCalibrationEnabled{false};

  // Dynamic-calibration bias persistence. The last learned dynamic bias is stored in a persist
  // vendor property so a converged value can be seeded into the estimator at startup and applied
  // from the first sample (required for the CTS stationary direct-report check after a restart).
  virtual void seedDynamicCalibrator(const std::array<float, 3>& bias) { (void)bias; }
  void maybePersistDynamicBias(const std::array<float, 3>& bias, int64_t nowNs);

  // Update the single applied bias at runtime. The dynamic estimator learns the ABSOLUTE bias
  // (static + drift), so the accelerometer/gyroscope refresh it here every batch and it is the sole
  // value subtracted in SensorCore::update and reported on the uncalibrated stream via getBias().
  // Guarded by mBiasMutex because getBias() is read from the consumer thread.
  void setBias(const std::array<float, 3>& bias);

  // True while the one-shot static calibration service is collecting samples. It is read from a
  // transient vendor property the calibration service sets on entry and clears on exit. The
  // accelerometer/gyroscope update path consults it to suspend dynamic-calibration learning and
  // persistence so the static and dynamic calibrators can never update the shared bias property at
  // the same time (e.g. the user manually triggers a static calibration while the vehicle is at
  // rest and the dynamic estimator is converging).
  bool isStaticCalibrationActive() const;

private:
  // Internal thread
  static void startThread(SensorCore* sensor);
  void run();

  // Sampling rate management
  void updateSamplingRate();

  // Observer list helpers
  void cleanAndCopyObservers(std::vector<std::weak_ptr<ISensorValues>>& observersCopy);
  void cleanAndCopyCompositeObservers(std::vector<std::weak_ptr<ICompositeObserverCb>>& observersCopy);

  // Thread control
  std::shared_ptr<ISensorThread> mSensorThread;
  std::mutex mRunMutex;
  std::condition_variable mWaitCV;
  std::thread mRunThread;
  std::atomic<bool> mStopThread{false};

  // Observer lists
  std::vector<std::weak_ptr<ISensorValues>> mObservers;
  std::vector<std::weak_ptr<ICompositeObserverCb>> mCompositeObservers;

  // Sensor geometry
  std::array<float, 9> mRotationMatrix{1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::array<float, 3> mLocationVector{0.0f, 0.0f, 0.0f};

  // Bias applied to all samples. Seeded from the vendor property at startup and, when dynamic
  // calibration is enabled, refreshed at runtime from the estimator (absolute bias). Guarded by
  // mBiasMutex because it is written on the sensor thread and read from the consumer thread.
  mutable std::mutex mBiasMutex;
  bool mHasBias{false};
  std::array<float, 3> mBias{0.0f, 0.0f, 0.0f};

  // Throttled dynamic-bias persistence state (see maybePersistDynamicBias).
  std::array<float, 3> mLastPersistedDynamicBias{0.0f, 0.0f, 0.0f};
  int64_t mLastDynamicPersistNs{0};

  // Active sampling state
  std::map<BoschSensorType, bool> mEnableState;
  std::map<BoschSensorType, int64_t> mSamplingPeriods;
  std::map<BoschSensorType, int64_t> mReportLatency;
  bool mIsEnabled{false};
  std::atomic<int64_t> mOdrNs{0};

  // Buffered values and timestamp filtering
  std::vector<SensorValues> mSensorValues;
  size_t mSampleCounter{0};
  size_t mDecimationFactor{1};
};

}  // namespace sensors
}  // namespace bosch

#endif  // ANDROID_HARDWARE_BOSCH_SENSOR_CORE_H