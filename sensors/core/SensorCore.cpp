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

#include "SensorCore.h"

#include <android-base/properties.h>
#include <cutils/properties.h>
#include <inttypes.h>
#include <log/log.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>

#include "FileHandler.h"

using namespace bosch::sensors;

namespace {
bool readSysfsFloat(const std::string& device, const std::string& name, float* out) {
  float data;
  bosch::hwctl::ReadHandler handler(device, name);
  if (handler.readFloat(data) != 0) return false;

  *out = data;
  return true;
}
}  // namespace

SensorCore::SensorCore(const std::shared_ptr<ISensorThread> sensorThread) : mSensorThread(sensorThread) {
  mRunThread = std::thread(startThread, this);
}

SensorCore::~SensorCore() {
  mStopThread.store(true);
  mWaitCV.notify_all();
  mRunThread.join();
}

void SensorCore::initBase(int deviceNum) {
  mAvailable = true;
  mDevice = "/sys/bus/iio/devices/iio:device" + std::to_string(deviceNum) + "/";

  readRotationMatrix();
  readLocationVector();
  readBias();
  mDynamicCalibrationEnabled = readDynamicCalibrationEnabled();
  if (mDynamicCalibrationEnabled) {
    // Unified bias: the dynamic estimator seeds from and persists to the SAME property the static
    // calibration service writes (<acc|gyro>_bias.config). It therefore learns the ABSOLUTE bias
    // and last writer wins. The correction is applied once, in SensorCore::update via mBias.
    mLastPersistedDynamicBias = mBias;
    seedDynamicCalibrator(mBias);
  }

  mOdrNs = mSensorData.minDelayUs * 1000;
  batch(mOdrNs, 0);
}

void SensorCore::maybePersistDynamicBias(const std::array<float, 3>& bias, int64_t nowNs) {
  // Only write when the estimate has changed meaningfully and at most once per throttle interval:
  // property_set is an IPC to init and persist properties are written to storage, so it must not
  // run on the per-sample hot path.
  constexpr float kEpsilon = 0.001f;            // rad/s (gyro) or m/s^2 (accel) worth persisting
  constexpr int64_t kThrottleNs = 10000000000;  // >= 10 s between writes

  const float dx = std::fabs(bias[0] - mLastPersistedDynamicBias[0]);
  const float dy = std::fabs(bias[1] - mLastPersistedDynamicBias[1]);
  const float dz = std::fabs(bias[2] - mLastPersistedDynamicBias[2]);
  if (dx < kEpsilon && dy < kEpsilon && dz < kEpsilon) {
    return;
  }
  if (mLastDynamicPersistNs != 0 && (nowNs - mLastDynamicPersistNs) < kThrottleNs) {
    return;
  }

  const std::string biasType = (mSensorData.type == BoschSensorType::ACCEL) ? "acc" : "gyro";
  const std::string prop =
    "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + "." + biasType + "_bias.config";

  char value[64] = {0};
  snprintf(value, sizeof(value), "%f,%f,%f", bias[0], bias[1], bias[2]);
  property_set(prop.c_str(), value);

  mLastPersistedDynamicBias = bias;
  mLastDynamicPersistNs = nowNs;
  ALOGD("SensorCore[%s]: Persisted bias [%f, %f, %f]", mSensorData.sensorName.c_str(), bias[0], bias[1], bias[2]);
}

bool SensorCore::isStaticCalibrationActive() const {
  // Transient (non-persist) flag owned by the static calibration service: "1" while it samples,
  // "0"/unset otherwise. Non-persistent so a crash mid-calibration cannot leave dynamic calibration
  // wedged off across a reboot. Read at most once per update() batch, not per sample.
  return property_get_bool("vendor.bosch.sensor.static_calibration.active", false);
}

void SensorCore::readRotationMatrix() {
  char rotationMatrixBuf[128] = {0};
  const std::string rotationMatrixProp =
    "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + ".rotation_matrix.config";

  property_get(rotationMatrixProp.c_str(), rotationMatrixBuf, "1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0");

  std::stringstream ss(rotationMatrixBuf);
  for (size_t i = 0; i < mRotationMatrix.size() && ss >> mRotationMatrix[i]; ++i) {
    if (ss.peek() == ',') ss.ignore();
  }
}

void SensorCore::readLocationVector() {
  char locationBuf[128] = {0};
  const std::string locationProp =
    "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + ".location_vector.config";

  property_get(locationProp.c_str(), locationBuf, "0.0,0.0,0.0");

  std::stringstream ss(locationBuf);
  for (size_t i = 0; i < mLocationVector.size() && ss >> mLocationVector[i]; ++i) {
    if (ss.peek() == ',') ss.ignore();
  }
}

ScanType SensorCore::readScanType(ScanType defaultScanType) {
  char scanTypeBuf[128] = {0};
  const std::string scanTypeProp =
    "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + ".scan_type.config";

  property_get(scanTypeProp.c_str(), scanTypeBuf, "");

  const std::string scanTypeStr(scanTypeBuf);
  if (scanTypeStr == "drdy") {
    return ScanType::DRDY;
  } else if (scanTypeStr == "hw_fifo") {
    return ScanType::HW_FIFO;
  } else if (scanTypeStr == "sw_timer") {
    return ScanType::SW_TIMER;
  }
  return defaultScanType;
}

AccelRange SensorCore::readAccelRange(AccelRange defaultRange) {
  const std::string rangeProp = "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + ".acc_range.config";
  const int range = property_get_int32(rangeProp.c_str(), static_cast<int32_t>(defaultRange));
  return static_cast<AccelRange>(range);
}

GyroRange SensorCore::readGyroRange(GyroRange defaultRange) {
  const std::string rangeProp = "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + ".gyro_range.config";
  const int range = property_get_int32(rangeProp.c_str(), static_cast<int32_t>(defaultRange));
  return static_cast<GyroRange>(range);
}

void SensorCore::readBias() {
  const std::string biasType = (mSensorData.type == BoschSensorType::ACCEL) ? "acc" : "gyro";
  const std::string biasProp =
    "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + "." + biasType + "_bias.config";

  char biasBuf[128] = {0};
  property_get(biasProp.c_str(), biasBuf, "0.0,0.0,0.0");

  std::stringstream ss(biasBuf);
  for (size_t i = 0; i < mBias.size() && ss >> mBias[i]; ++i) {
    if (ss.peek() == ',') ss.ignore();
  }
  mHasBias = (mBias[0] != 0.0f || mBias[1] != 0.0f || mBias[2] != 0.0f);
  ALOGD("SensorCore[%s]: Read bias [%f, %f, %f]", mSensorData.sensorName.c_str(), mBias[0], mBias[1], mBias[2]);
}

bool SensorCore::readDynamicCalibrationEnabled() {
  const std::string prop =
    "persist.vendor.bosch.sensor." + mSensorData.propertyIdentifier + ".dynamic_calibration.config";
  const bool enabled = property_get_bool(prop.c_str(), false);
  ALOGD("SensorCore[%s]: Dynamic calibration %s", mSensorData.sensorName.c_str(), enabled ? "enabled" : "disabled");
  return enabled;
}

std::array<float, 3> SensorCore::getBias() const {
  std::lock_guard<std::mutex> lock(mBiasMutex);
  return mBias;
}

void SensorCore::setBias(const std::array<float, 3>& bias) {
  std::lock_guard<std::mutex> lock(mBiasMutex);
  mBias = bias;
  mHasBias = (mBias[0] != 0.0f || mBias[1] != 0.0f || mBias[2] != 0.0f);
}

void SensorCore::registerObserver(const std::shared_ptr<ISensorValues>& observer) {
  std::lock_guard<std::mutex> lock(mRunMutex);
  mObservers.push_back(observer);
}

void SensorCore::registerCompositeObserver(const std::shared_ptr<ICompositeObserverCb>& observer) {
  const SensorTypeIndex idx = mSensorData.type == BoschSensorType::ACCEL ? ACCEL_IDX : GYRO_IDX;
  mSensorThread->registerObserver(idx, observer);

  std::lock_guard<std::mutex> lock(mRunMutex);
  mCompositeObservers.push_back(observer);
}

void SensorCore::removeObserver(const std::shared_ptr<ISensorValues>& observer) {
  std::lock_guard<std::mutex> lock(mRunMutex);
  mObservers.erase(
    std::remove_if(mObservers.begin(), mObservers.end(),
                   [observer](const std::weak_ptr<ISensorValues>& obs) { return obs.lock() == observer; }),
    mObservers.end());
}

void SensorCore::removeCompositeObserver(const std::shared_ptr<ICompositeObserverCb>& observer) {
  const SensorTypeIndex idx = mSensorData.type == BoschSensorType::ACCEL ? ACCEL_IDX : GYRO_IDX;
  mSensorThread->removeObserver(idx, observer);

  std::lock_guard<std::mutex> lock(mRunMutex);
  mCompositeObservers.erase(
    std::remove_if(mCompositeObservers.begin(), mCompositeObservers.end(),
                   [observer](const std::weak_ptr<ICompositeObserverCb>& obs) { return obs.lock() == observer; }),
    mCompositeObservers.end());
}

void SensorCore::cleanAndCopyObservers(std::vector<std::weak_ptr<ISensorValues>>& observersCopy) {
  mObservers.erase(std::remove_if(mObservers.begin(), mObservers.end(),
                                  [&observersCopy](const std::weak_ptr<ISensorValues>& obs) {
                                    std::shared_ptr<ISensorValues> sharedObs = obs.lock();
                                    if (sharedObs) {
                                      observersCopy.push_back(obs);
                                      return false;
                                    }
                                    return true;
                                  }),
                   mObservers.end());
}

void SensorCore::cleanAndCopyCompositeObservers(std::vector<std::weak_ptr<ICompositeObserverCb>>& observersCopy) {
  mCompositeObservers.erase(std::remove_if(mCompositeObservers.begin(), mCompositeObservers.end(),
                                           [&observersCopy](const std::weak_ptr<ICompositeObserverCb>& obs) {
                                             std::shared_ptr<ICompositeObserverCb> sharedObs = obs.lock();
                                             if (sharedObs) {
                                               observersCopy.push_back(obs);
                                               return false;
                                             }
                                             return true;
                                           }),
                            mCompositeObservers.end());
}

void SensorCore::activate(bool enable) {
  const SensorTypeIndex idx = mSensorData.type == BoschSensorType::ACCEL ? ACCEL_IDX : GYRO_IDX;

  if (enable) {
    mSensorThread->registerObserver(idx, shared_from_this());
  } else {
    mSensorThread->removeObserver(idx, shared_from_this());
  }

  activateByType(mSensorData.type, enable);
}

void SensorCore::activateByType(BoschSensorType type, bool enable) {
  bool isEnabled = false;
  bool enabledChanged = false;
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    mEnableState[type] = enable;
    mSensorValues.clear();

    if (mSamplingPeriods.find(type) == mSamplingPeriods.end()) {
      // use default sampling period if not set
      mSamplingPeriods[type] = mSensorData.maxDelayUs * 1000;
    }
    if (mReportLatency.find(type) == mReportLatency.end()) {
      // use default report latency if not set
      mReportLatency[type] = mSensorData.maxDelayUs * 1000;
    }

    isEnabled = std::any_of(mEnableState.begin(), mEnableState.end(), [](const auto& state) { return state.second; });
    enabledChanged = (isEnabled != mIsEnabled);
    mIsEnabled = isEnabled;
  }
  updateSamplingRate();

  if (enabledChanged) {
    enableSensor(isEnabled);
  }
}

void SensorCore::batch(int64_t samplingPeriodNs, int64_t maxReportLatencyNs) {
  batchByType(mSensorData.type, samplingPeriodNs, maxReportLatencyNs);
}

void SensorCore::batchByType(BoschSensorType type, int64_t samplingPeriodNs, int64_t maxReportLatencyNs) {
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    mSamplingPeriods[type] = samplingPeriodNs;
    mReportLatency[type] = maxReportLatencyNs;
    mSensorValues.clear();
  }
  updateSamplingRate();
}

void SensorCore::flush() { mSensorThread->flush(); }

void SensorCore::updateSamplingRate() {
  bool updateNeeded = false;
  int64_t usedSamplingPeriod = mSensorData.maxDelayUs * 1000;
  int64_t usedReportLatency = std::numeric_limits<int64_t>::max();
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    for (const auto& samplingPeriod : mSamplingPeriods) {
      if (mEnableState[samplingPeriod.first] && (samplingPeriod.second <= usedSamplingPeriod)) {
        usedSamplingPeriod = samplingPeriod.second;
        updateNeeded = true;
      }
    }
    for (const auto& reportLatency : mReportLatency) {
      if (mEnableState[reportLatency.first] && (reportLatency.second <= usedReportLatency)) {
        usedReportLatency = reportLatency.second;
        updateNeeded = true;
      }
    }
  }

  if (updateNeeded) {
    setSamplingRate(usedSamplingPeriod, usedReportLatency);
  }
}

void SensorCore::updateValidTimestampFactor(int64_t odrNs) {
  std::vector<std::weak_ptr<ICompositeObserverCb>> observersCopy;
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    mOdrNs = odrNs;
    mDecimationFactor = mSamplingPeriods[mSensorData.type] / odrNs;
    ALOGD("SensorCore[%s]: Set decimation factor to %" PRId64 "\n", mSensorData.sensorName.c_str(), mDecimationFactor);

    cleanAndCopyCompositeObservers(observersCopy);
  }

  for (const auto& obs : observersCopy) {
    if (auto observerPtr = obs.lock()) {
      observerPtr->updateValidTimestampFactor(odrNs);
    }
  }
}

bool SensorCore::readSensorTemperature(float* temperature) {
  float raw, scale, offset;

  if (!readSysfsFloat(mDevice, "in_temp_raw", &raw) || !readSysfsFloat(mDevice, "in_temp_scale", &scale) ||
      !readSysfsFloat(mDevice, "in_temp_offset", &offset)) {
    return false;
  }

  *temperature = (raw + offset) * scale / 1000;
  return true;
}

void SensorCore::startThread(SensorCore* sensor) { sensor->run(); }

void SensorCore::run() {
  std::unique_lock<std::mutex> lock(mRunMutex);
  std::vector<SensorValues> values;
  std::vector<std::weak_ptr<ISensorValues>> observersCopy;

  while (!mStopThread) {
    mWaitCV.wait(lock, [this] { return mStopThread || !mSensorValues.empty(); });

    if (mStopThread) break;

    values.clear();
    values.swap(mSensorValues);

    observersCopy.clear();
    cleanAndCopyObservers(observersCopy);
    lock.unlock();

    for (const auto& obs : observersCopy) {
      if (auto observerPtr = obs.lock()) {
        observerPtr->update(values);
      }
    }

    lock.lock();
  }
}

void SensorCore::update(const std::vector<SensorValues>& values) {
  std::lock_guard<std::mutex> lock(mRunMutex);

  for (const auto& value : values) {
    if (value.flushRequest) {
      SensorValues metaData{};
      metaData.type = BoschSensorType::META_DATA;
      metaData.flushRequest = true;
      mSensorValues.push_back(metaData);
    } else {
      mSampleCounter++;
      if (mSampleCounter >= mDecimationFactor) {
        SensorValues calibratedValue = value;

        // Apply the single, current bias (static at startup, refreshed at runtime from the dynamic
        // estimator). Snapshot under mBiasMutex since setBias()/getBias() run on other threads.
        {
          std::lock_guard<std::mutex> biasLock(mBiasMutex);
          if (mHasBias && calibratedValue.data.size() == 3) {
            calibratedValue.data[0] -= mBias[0];
            calibratedValue.data[1] -= mBias[1];
            calibratedValue.data[2] -= mBias[2];
          }
        }

        if (mSensorValues.size() > IIO_BUFFER_LENGTH) {
          mSensorValues.erase(mSensorValues.begin());
        }
        mSensorValues.push_back(calibratedValue);
        mSampleCounter = 0;
      }
    }
  }

  if (!mSensorValues.empty()) {
    mWaitCV.notify_all();
  }
}
