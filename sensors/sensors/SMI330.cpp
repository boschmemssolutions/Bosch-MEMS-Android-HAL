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

#include "SMI330.h"

namespace bosch::sensors {

static constexpr float SMI330_GYRO_VAR = 4.9e-5;  // (rad/s)^2 / Hz

Smi330Acc::Smi330Acc(const std::shared_ptr<ISensorThread> sensorThread) : Accelerometer(sensorThread, mAccelData) {
  mSensorData.driverName = "smi330";
  mSensorData.sensorName = "SMI330 BOSCH Accelerometer Sensor";
  mSensorData.propertyIdentifier = "smi330";
  mSensorData.minDelayUs = 5000;
  mSensorData.scanType = readScanType(ScanType::DRDY);
  if ((mSensorData.scanType == ScanType::DRDY) || (mSensorData.scanType == ScanType::HW_FIFO)) {
    mSensorData.maxDelayUs = 80000;
  } else {
    mSensorData.maxDelayUs = 2000000;
  }
  mSensorData.power = 0.4f;
}

Smi330Gyro::Smi330Gyro(const std::shared_ptr<ISensorThread> sensorThread) : Gyroscope(sensorThread, mGyroData) {
  mSensorData.driverName = "smi330";
  mSensorData.sensorName = "SMI330 BOSCH Gyroscope Sensor";
  mSensorData.propertyIdentifier = "smi330";
  mSensorData.minDelayUs = 5000;
  mSensorData.scanType = readScanType(ScanType::DRDY);
  if ((mSensorData.scanType == ScanType::DRDY) || (mSensorData.scanType == ScanType::HW_FIFO)) {
    mSensorData.maxDelayUs = 80000;
  } else {
    mSensorData.maxDelayUs = 2000000;
  }
  mSensorData.power = 0.4f;
}

Smi330LinearAcc::Smi330LinearAcc(const std::shared_ptr<SensorCore> accel, const std::shared_ptr<SensorCore> gyro)
  : LinearAcceleration(accel, gyro) {
  mSensorData.sensorName = "SMI330 BOSCH Linear Accelerometer Sensor";

  mGyroVar = SMI330_GYRO_VAR;
}

Smi330Gravity::Smi330Gravity(const std::shared_ptr<SensorCore> accel, const std::shared_ptr<SensorCore> gyro)
  : Gravity(accel, gyro) {
  mSensorData.sensorName = "SMI330 BOSCH Gravity Sensor";

  mGyroVar = SMI330_GYRO_VAR;
}

Smi330AccUncalibrated::Smi330AccUncalibrated(const std::shared_ptr<SensorCore> base) : Uncalibrated(base) {
  mSensorData.sensorName = "SMI330 BOSCH Accelerometer Uncalibrated Sensor";
  mSensorData.type = BoschSensorType::ACCEL_UNCALIBRATED;
}

Smi330GyroUncalibrated::Smi330GyroUncalibrated(const std::shared_ptr<SensorCore> base) : Uncalibrated(base) {
  mSensorData.sensorName = "SMI330 BOSCH Gyroscope Uncalibrated Sensor";
  mSensorData.type = BoschSensorType::GYRO_UNCALIBRATED;
}

}  // namespace bosch::sensors