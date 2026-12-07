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

#ifndef ANDROID_HARDWARE_BOSCH_ACCELEROMTER_H
#define ANDROID_HARDWARE_BOSCH_ACCELEROMTER_H

#include <functional>
#include <map>
#include <string>
#include <unordered_map>

#include "DynamicCalibrator.h"
#include "ISensorThread.h"
#include "SensorCore.h"
#include "StillnessMonitor.h"

namespace bosch {
namespace sensors {

struct AccelData {
  std::string sysfsEnable;
  std::string sysfsDisable;
  std::string sysfsTrigger;
  AccelRange defaultRange;
  AccelRange minRange;
  AccelRange maxRange;
  std::map<int64_t, std::string> odrMap;
};

class Accelerometer : public SensorCore {
public:
  Accelerometer(const std::shared_ptr<ISensorThread> sensorThread, const AccelData& accelData);
  ~Accelerometer() = default;

  void init(int deviceNum) override;
  void setOdr(int64_t samplingPeriodNs);

  // ISensorValues interface: publish stillness verdicts and feed the bias estimator before
  // distributing to observers.
  void update(const std::vector<SensorValues>& values) override;

  // Runtime-estimated accel bias (radial / gravity-aligned component) from the standalone
  // estimator (m/s^2).
  std::array<float, 3> getEstimatedBias() const override { return mDynamicCalibrator.getBias(); }

  // Attach the shared stillness monitor that this accelerometer publishes verdicts to (and that
  // also gates its own bias estimator).
  void setStillnessMonitor(const std::shared_ptr<StillnessMonitor>& monitor) {
    mStillnessMonitor = monitor;
    mDynamicCalibrator.setStillnessMonitor(monitor);
  }

protected:
  void enableSensor(bool enable) override;
  void setSamplingRate(int64_t samplingPeriodNs, int64_t reportLatencyNs) override;
  void seedDynamicCalibrator(const std::array<float, 3>& bias) override;

private:
  void setScale();
  void checkAndUpdateRange();

  const std::shared_ptr<ISensorThread> mSensorThread;
  const AccelData& mAccelData;
  mutable DynamicCalibrator mDynamicCalibrator{BiasReference::GravityRadial};
  std::shared_ptr<StillnessMonitor> mStillnessMonitor{};

  const std::string mSysfsPower = "in_accel_en";
  const std::string mSysfsOdr = "in_accel_sampling_frequency";
  const std::string mSysfsScale = "in_accel_scale";
  const std::unordered_map<AccelRange, std::string> mRangeMap = {{AccelRange::RANGE_2G, "0.000598550"},
                                                                 {AccelRange::RANGE_4G, "0.001197101"},
                                                                 {AccelRange::RANGE_8G, "0.002394202"},
                                                                 {AccelRange::RANGE_16G, "0.004788403"}};
};

}  // namespace sensors
}  // namespace bosch

#endif  // ANDROID_HARDWARE_BOSCH_ACCELEROMTER_H