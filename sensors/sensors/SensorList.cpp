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

#include "SensorList.h"

#include "Accelerometer.h"
#include "FileHandler.h"
#include "Gyroscope.h"

namespace bosch::sensors {

SensorList::SensorList() {
  // Wire the shared stillness monitor for each chip: the accelerometer publishes rest verdicts and
  // both the accelerometer's and the gyroscope's bias estimators consume them as a cross-sensor
  // motion gate.
  auto wire = [](const std::shared_ptr<SensorCore>& acc, const std::shared_ptr<SensorCore>& gyro,
                 const std::shared_ptr<StillnessMonitor>& monitor) {
    std::static_pointer_cast<Accelerometer>(acc)->setStillnessMonitor(monitor);
    std::static_pointer_cast<Gyroscope>(gyro)->setStillnessMonitor(monitor);
  };

  wire(mSensorList[SMI330_ACC], mSensorList[SMI330_GYRO], mStillnessMonitors[SMI330_MON]);
  wire(mSensorList[SMI240_ACC], mSensorList[SMI240_GYRO], mStillnessMonitors[SMI240_MON]);
  wire(mSensorList[SMI230_ACC], mSensorList[SMI230_GYRO], mStillnessMonitors[SMI230_MON]);
}

std::vector<std::shared_ptr<ISensorHal>> SensorList::getAvailableSensors() {
  int deviceNum;
  std::vector<std::shared_ptr<ISensorHal>> availableSensors{};

  for (const auto& sensor : mSensorList) {
    if (bosch::hwctl::isSensorAvailable(sensor->getSensorData().driverName, &deviceNum)) {
      sensor->init(deviceNum);
      availableSensors.push_back(sensor);
    }
  }

  for (const auto& compositeSensor : mCompositeSensorList) {
    size_t dependentSensors = 0;
    for (const auto& sensor : compositeSensor->getDependencyList()) {
      if (sensor->isAvailable()) {
        dependentSensors++;
      }
    }
    if (dependentSensors == compositeSensor->getDependencyList().size()) {
      compositeSensor->init();
      availableSensors.push_back(compositeSensor);
    }
  }

  return availableSensors;
};

}  // namespace bosch::sensors