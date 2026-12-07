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

#include "Accelerometer.h"

#include <log/log.h>
#include <unistd.h>

#include "FileHandler.h"

namespace bosch::sensors {

Accelerometer::Accelerometer(const std::shared_ptr<ISensorThread> sensorThread, const AccelData& accelData)
  : SensorCore(sensorThread), mSensorThread(sensorThread), mAccelData(accelData) {
  mSensorData.type = BoschSensorType::ACCEL;
  mSensorData.reportMode = CONTINUOUS;
}

void Accelerometer::init(int deviceNum) {
  SensorCore::initBase(deviceNum);
  mSensorThread->init(ACCEL_IDX, deviceNum, std::bind(&Accelerometer::setOdr, this, std::placeholders::_1),
                      mSensorData.scanType, getRotationMatrix(), mAccelData.sysfsTrigger);
  setScale();
  checkAndUpdateRange();
}

void Accelerometer::enableSensor(bool enable) {
  mSensorThread->enable(ACCEL_IDX, enable, mSysfsPower, enable ? mAccelData.sysfsEnable : mAccelData.sysfsDisable);
}

void Accelerometer::setSamplingRate(int64_t samplingPeriodNs, int64_t reportLatencyNs) {
  mSensorThread->setSamplingRate(ACCEL_IDX, samplingPeriodNs, reportLatencyNs);
}

void Accelerometer::setOdr(int64_t samplingPeriodNs) {
  int64_t selectedPeriodNs = us_ns(mAccelData.odrMap.begin()->first);
  std::string sysfsOdr = mAccelData.odrMap.begin()->second;

  for (auto it = mAccelData.odrMap.rbegin(); it != mAccelData.odrMap.rend(); ++it) {
    if (us_ns(it->first) <= samplingPeriodNs) {
      selectedPeriodNs = us_ns(it->first);
      sysfsOdr = it->second;
      break;
    }
  }

  if (mSensorData.scanType == ScanType::SW_TIMER) {
    selectedPeriodNs = samplingPeriodNs;
  }

  SensorCore::updateValidTimestampFactor(selectedPeriodNs);

  ALOGD("Setting accel ODR to %s", sysfsOdr.c_str());
  bosch::hwctl::WriteReadbackHandler(mDevice, mSysfsOdr, sysfsOdr);
}

void Accelerometer::setScale() {
  const auto range = readAccelRange(mAccelData.defaultRange);

  if (mRangeMap.find(range) == mRangeMap.end()) {
    ALOGE("Invalid accel range for scale setting");
    return;
  }
  const std::string& sysfs = mRangeMap.at(range);

  bosch::hwctl::WriteReadbackHandler(mDevice, mSysfsScale, sysfs);
  usleep(10);
}

void Accelerometer::checkAndUpdateRange() {
  AccelRange range = mAccelData.defaultRange;
  bosch::hwctl::ReadHandler handler(mDevice, mSysfsScale);
  std::string scale;

  if (handler.read(scale) == 0) {
    for (const auto& [rangeKey, scaleValue] : mRangeMap) {
      if (scale == scaleValue) {
        range = rangeKey;
        break;
      }
    }

    if (range < mAccelData.minRange || range > mAccelData.maxRange) {
      range = mAccelData.defaultRange;
      ALOGE("Invalid accel scale read from sysfs '%s', use default: %s", scale.c_str(),
            mRangeMap.at(mAccelData.defaultRange).c_str());
    }
  } else {
    ALOGE("Failed to read accel scale from sysfs");
  }

  mSensorData.range = gravityToAcceleration(static_cast<int>(range));
  mSensorData.resolution = gravityToAcceleration(static_cast<int>(range) / 32768.0f);
  mSensorThread->setResolution(ACCEL_IDX, mSensorData.resolution);
}

void Accelerometer::update(const std::vector<SensorValues>& values) {
  // Suspend dynamic-calibration learning/persistence while the one-shot static calibration service
  // is running, so the two calibrators never update the shared bias property concurrently. The
  // stillness monitor keeps running (it only publishes verdicts, never writes the shared property).
  const bool dynamicActive = mDynamicCalibrationEnabled && !isStaticCalibrationActive();
  int64_t lastTimestampNs = 0;
  for (const auto& value : values) {
    if (!value.flushRequest && value.data.size() >= 3) {
      // Publish accelerometer-based stillness verdicts consumed by the gyro (and this accel's own)
      // bias estimator. The monitor self-calibrates gravity via a slow EMA, so it is fed the
      // physical (raw) acceleration; the streams are not sample-synchronized, so the monitor
      // matches verdicts by timestamp freshness.
      if (mStillnessMonitor) {
        mStillnessMonitor->updateAccel(value.data[0], value.data[1], value.data[2], value.timestamp);
      }
      // Feed RAW accel samples to the gravity-radial bias estimator so it learns the ABSOLUTE bias.
      // This is persisted to the single shared <acc>_bias.config property (last writer wins with the
      // oneshot calibration service) and applied once downstream in SensorCore::update via mBias.
      if (dynamicActive) {
        mDynamicCalibrator.process(value.data[0], value.data[1], value.data[2], value.timestamp);
      }
      lastTimestampNs = value.timestamp;
    }
  }

  // Refresh the single applied bias from the estimator (absolute bias) so runtime drift correction
  // reaches both the calibrated stream (SensorCore::update) and the uncalibrated stream (getBias),
  // then persist it (throttled) so it can be seeded at the next startup.
  if (dynamicActive && lastTimestampNs != 0) {
    const auto estimatedBias = mDynamicCalibrator.getBias();
    setBias(estimatedBias);
    maybePersistDynamicBias(estimatedBias, lastTimestampNs);
  }

  // Forward to base class for normal distribution to observers.
  SensorCore::update(values);
}

void Accelerometer::seedDynamicCalibrator(const std::array<float, 3>& bias) { mDynamicCalibrator.seedBias(bias); }

}  // namespace bosch::sensors