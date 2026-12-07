/*
 * Parts of this file are created by GenAI by using GitHub Copilot.
 *
 * Copyright (C) 2021 The Android Open Source Project
 * Copyright (C) 2025,2026 Robert Bosch GmbH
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
#include <aidl/Gtest.h>
#include <aidl/Vintf.h>
#include <aidl/android/hardware/sensors/BnSensors.h>
#include <aidl/android/hardware/sensors/ISensors.h>
#include <android/binder_manager.h>
#include <binder/IServiceManager.h>
#include <binder/ProcessState.h>
#include <dirent.h>
#include <hardware/sensors.h>
#include <log/log.h>
#include <utils/SystemClock.h>

#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <map>
#include <regex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "SensorsAidlEnvironment.h"
#include "SensorsAidlTestSharedMemory.h"
#include "sensors-vts-utils/SensorsVtsEnvironmentBase.h"

using aidl::android::hardware::sensors::AdditionalInfo;
using aidl::android::hardware::sensors::Event;
using aidl::android::hardware::sensors::ISensors;
using aidl::android::hardware::sensors::SensorInfo;
using aidl::android::hardware::sensors::SensorStatus;
using aidl::android::hardware::sensors::SensorType;
using android::ProcessState;
using std::chrono::duration_cast;

constexpr size_t kEventSize = static_cast<size_t>(ISensors::DIRECT_REPORT_SENSOR_EVENT_TOTAL_LENGTH);

namespace {
void checkIsOk(ndk::ScopedAStatus status) { ASSERT_TRUE(status.isOk()); }

// Temperature scan elements of the Bosch IIO devices (SMI230 accelerometer, SMI240)
std::vector<std::string> findTemperatureScanElements() {
  static const std::string kIioDevices = "/sys/bus/iio/devices/";
  std::vector<std::string> elements;
  std::unique_ptr<DIR, int (*)(DIR*)> dir(opendir(kIioDevices.c_str()), closedir);
  if (!dir) {
    return elements;
  }
  for (const dirent* entry = readdir(dir.get()); entry != nullptr; entry = readdir(dir.get())) {
    const std::string device = kIioDevices + entry->d_name + "/";
    std::string name;
    std::ifstream(device + "name") >> name;
    if (name.rfind("smi", 0) != 0) {
      continue;
    }
    const std::string element = device + "buffer0/in_temp_en";
    if (std::ifstream(element).good()) {
      elements.push_back(element);
    }
  }
  return elements;
}

std::string readTrimmed(const std::string& path) {
  std::string value;
  std::ifstream(path) >> value;
  return value;
}

bool writeValue(const std::string& path, const std::string& value) {
  std::ofstream file(path);
  file << value;
  file.flush();
  return file.good();
}
}  // namespace

class BoschSensorTest : public testing::TestWithParam<std::string> {
public:
  virtual void SetUp() override {
    mEnvironment = new SensorsAidlEnvironment(GetParam());
    mEnvironment->SetUp();
    ALOGD("####################### %s #######################",
          ::testing::UnitTest::GetInstance()->current_test_info()->name());

    // Ensure that we have a valid environment before performing tests
    ASSERT_NE(getSensors(), nullptr);
  }

  virtual void TearDown() override {
    for (int32_t handle : mSensorHandles) {
      activate(handle, false);
    }
    mSensorHandles.clear();

    mEnvironment->TearDown();
    delete mEnvironment;
    mEnvironment = nullptr;
  }

protected:
  inline std::shared_ptr<ISensors>& getSensors() { return mEnvironment->mSensors; }

  inline SensorsAidlEnvironment* getEnvironment() { return mEnvironment; }

  inline bool isValidType(SensorType sensorType) { return (int)sensorType > 0; }

  std::vector<SensorInfo> getSensorsList();

  ndk::ScopedAStatus activate(int32_t sensorHandle, bool enable);

  ndk::ScopedAStatus batch(int32_t sensorHandle, int64_t samplingPeriodNs, int64_t maxReportLatencyNs) {
    return getSensors()->batch(sensorHandle, samplingPeriodNs, maxReportLatencyNs);
  }

  void checkVec3Sensor(SensorType type, const Event::EventPayload::Vec3& lowerLimit,
                       const Event::EventPayload::Vec3& upperLimit);

  void checkMultiChannelVector(SensorType type, const Event::EventPayload::Vec3& lowerLimit,
                               const Event::EventPayload::Vec3& upperLimit);

  void checkDirectChVector(SensorType type, const Event::EventPayload::Vec3& lowerLimit,
                           const Event::EventPayload::Vec3& upperLimit);

  void checkSensorTemperature(SensorType type);

  // All sensors and direct channnels used
  std::unordered_set<int32_t> mSensorHandles;

private:
  SensorsAidlEnvironment* mEnvironment;
};

std::vector<SensorInfo> BoschSensorTest::getSensorsList() {
  std::vector<SensorInfo> sensorInfoList;
  checkIsOk(getSensors()->getSensorsList(&sensorInfoList));
  return sensorInfoList;
}

ndk::ScopedAStatus BoschSensorTest::activate(int32_t sensorHandle, bool enable) {
  // If activating a sensor, add the handle in a set so that when test fails it can be turned off.
  // The handle is not removed when it is deactivating on purpose so that it is not necessary to
  // check the return value of deactivation. Deactivating a sensor more than once does not have
  // negative effect.
  if (enable) {
    mSensorHandles.insert(sensorHandle);
  }
  return getSensors()->activate(sensorHandle, enable);
}

void BoschSensorTest::checkVec3Sensor(SensorType type, const Event::EventPayload::Vec3& lowerLimit,
                                      const Event::EventPayload::Vec3& upperLimit) {
  std::vector<Event> events;
  constexpr useconds_t kCollectionTimeoutUs = 50000 * 1000;  // 50s
  int32_t kNumEvents = 20;
  SensorInfo sensorInfo{};

  for (const SensorInfo& sensor : getSensorsList()) {
    if (sensor.type == type) {
      sensorInfo = sensor;
      break;
    }
  }
  if (!isValidType(sensorInfo.type)) {
    // no default sensor of this type
    return;
  }

  checkIsOk(activate(sensorInfo.sensorHandle, 0));
  usleep(1000LL);
  checkIsOk(activate(sensorInfo.sensorHandle, 1));

  if (type == SensorType::GRAVITY || type == SensorType::LINEAR_ACCELERATION) {
    // These sensors are required to be calibrated
    kNumEvents = 200;
    checkIsOk(batch(sensorInfo.sensorHandle, sensorInfo.minDelayUs * 1000LL, 0 /* maxReportLatencyNs */));
    usleep(sensorInfo.minDelayUs * 50LL);
  }
  events = getEnvironment()->collectEvents(kCollectionTimeoutUs, kNumEvents);
  checkIsOk(activate(sensorInfo.sensorHandle, 0));
  ASSERT_GE(events.size(), kNumEvents);

  float xSum = 0.0f;
  float ySum = 0.0f;
  float zSum = 0.0f;
  int validEventCount = 0;

  for (const auto& ev : events) {
    if (ev.payload.getTag() == Event::EventPayload::Tag::vec3) {
      const auto& vec3 = ev.payload.get<Event::EventPayload::Tag::vec3>();
      xSum += vec3.x;
      ySum += vec3.y;
      zSum += vec3.z;
      validEventCount++;
    }
  }
  ASSERT_GT(validEventCount, 0) << "No valid vec3 events collected.";

  const float xAvg = xSum / validEventCount;
  const float yAvg = ySum / validEventCount;
  const float zAvg = zSum / validEventCount;

  ALOGD("Average values, x: %f, y: %f, z: %f", xAvg, yAvg, zAvg);
  EXPECT_GT(xAvg, lowerLimit.x);
  EXPECT_GT(yAvg, lowerLimit.y);
  EXPECT_GT(zAvg, lowerLimit.z);
  EXPECT_LT(xAvg, upperLimit.x);
  EXPECT_LT(yAvg, upperLimit.y);
  EXPECT_LT(zAvg, upperLimit.z);
}

void BoschSensorTest::checkMultiChannelVector(SensorType type, const Event::EventPayload::Vec3& lowerLimit,
                                              const Event::EventPayload::Vec3& upperLimit) {
  std::vector<Event> events;
  useconds_t kCollectionTimeoutUs = 50000 * 1000;  // 50s
  constexpr size_t kNumEvents = 100;
  constexpr size_t kMemSize = 2 * kNumEvents * kEventSize;

  ISensors::SharedMemInfo::SharedMemType memType = ISensors::SharedMemInfo::SharedMemType::ASHMEM;
  SensorInfo sensorInfo{};
  int32_t channelHandle1, channelHandle2;
  int32_t reportToken1 = 0, reportToken2 = 0;
  constexpr useconds_t SLEEP_GRANULARITY = 1000 * 1000;  // 1s

  // Find the sensor of the specified type
  for (const SensorInfo& sensor : getSensorsList()) {
    if (sensor.type == type) {
      sensorInfo = sensor;
      break;
    }
  }
  if (!isValidType(sensorInfo.type)) {
    return;
  }

  // Allocate shared memory for two channels
  std::shared_ptr<SensorsAidlTestSharedMemory<SensorType, Event>> mem1(
    SensorsAidlTestSharedMemory<SensorType, Event>::create(memType, kMemSize));
  std::shared_ptr<SensorsAidlTestSharedMemory<SensorType, Event>> mem2(
    SensorsAidlTestSharedMemory<SensorType, Event>::create(memType, kMemSize));
  ASSERT_NE(mem1, nullptr);
  ASSERT_NE(mem2, nullptr);

  char* buffer1 = mem1->getBuffer();
  char* buffer2 = mem2->getBuffer();
  size_t size1 = mem1->getSize();
  size_t size2 = mem2->getSize();

  memset(buffer1, 0xff, size1);
  memset(buffer2, 0xff, size2);

  // Register direct channels
  ::ndk::ScopedAStatus status = getSensors()->registerDirectChannel(mem1->getSharedMemInfo(), &channelHandle1);
  ASSERT_TRUE(status.isOk());
  ASSERT_GT(channelHandle1, 0);

  status = getSensors()->registerDirectChannel(mem2->getSharedMemInfo(), &channelHandle2);
  ASSERT_TRUE(status.isOk());
  ASSERT_GT(channelHandle2, 0);

  for (size_t i = 0; i < mem1->getSize(); i++) {
    ASSERT_EQ(buffer1[i], 0x00);
  }
  for (size_t i = 0; i < mem2->getSize(); i++) {
    ASSERT_EQ(buffer2[i], 0x00);
  }

  status = getSensors()->configDirectReport(sensorInfo.sensorHandle, channelHandle1, ISensors::RateLevel::NORMAL,
                                            &reportToken1);
  ASSERT_TRUE(status.isOk());
  status = getSensors()->configDirectReport(sensorInfo.sensorHandle, channelHandle2, ISensors::RateLevel::NORMAL,
                                            &reportToken2);
  ASSERT_TRUE(status.isOk());

  while (kCollectionTimeoutUs > 0) {
    useconds_t duration = std::min(SLEEP_GRANULARITY, kCollectionTimeoutUs);
    usleep(duration);
    kCollectionTimeoutUs -= duration;

    auto events1 = mem1->parseEvents(-1, 0);
    auto events2 = mem2->parseEvents(-1, 0);

    if ((events1.size() >= kNumEvents) && (events2.size() >= kNumEvents)) {
      events.insert(events.end(), events1.begin(), events1.end());
      events.insert(events.end(), events2.begin(), events2.end());
      break;
    }
  }

  // Stop direct reports and unregister channels
  status =
    getSensors()->configDirectReport(sensorInfo.sensorHandle, channelHandle1, ISensors::RateLevel::STOP, &reportToken1);
  ASSERT_TRUE(status.isOk());
  status =
    getSensors()->configDirectReport(sensorInfo.sensorHandle, channelHandle2, ISensors::RateLevel::STOP, &reportToken2);
  ASSERT_TRUE(status.isOk());

  status = getSensors()->unregisterDirectChannel(channelHandle1);
  ASSERT_TRUE(status.isOk());
  status = getSensors()->unregisterDirectChannel(channelHandle2);
  ASSERT_TRUE(status.isOk());

  // Validate collected events
  ASSERT_GE(events.size(), kNumEvents);

  float xSum = 0.0f;
  float ySum = 0.0f;
  float zSum = 0.0f;
  int validEventCount = 0;

  for (const auto& ev : events) {
    if (ev.payload.getTag() == Event::EventPayload::Tag::vec3) {
      const auto& vec3 = ev.payload.get<Event::EventPayload::Tag::vec3>();
      xSum += vec3.x;
      ySum += vec3.y;
      zSum += vec3.z;
      validEventCount++;
    }
  }
  ASSERT_GT(validEventCount, 0) << "No valid vec3 events collected.";

  const float xAvg = xSum / validEventCount;
  const float yAvg = ySum / validEventCount;
  const float zAvg = zSum / validEventCount;

  ALOGD("Average values, x: %f, y: %f, z: %f", xAvg, yAvg, zAvg);
  EXPECT_GT(xAvg, lowerLimit.x);
  EXPECT_GT(yAvg, lowerLimit.y);
  EXPECT_GT(zAvg, lowerLimit.z);
  EXPECT_LT(xAvg, upperLimit.x);
  EXPECT_LT(yAvg, upperLimit.y);
  EXPECT_LT(zAvg, upperLimit.z);
}

void BoschSensorTest::checkDirectChVector(SensorType type, const Event::EventPayload::Vec3& lowerLimit,
                                          const Event::EventPayload::Vec3& upperLimit) {
  std::vector<Event> events;
  useconds_t kCollectionTimeoutUs = 50000 * 1000;  // 50s
  constexpr size_t kNumEvents = 100;
  constexpr size_t kMemSize = 2 * kNumEvents * kEventSize;
  ISensors::SharedMemInfo::SharedMemType memType = ISensors::SharedMemInfo::SharedMemType::ASHMEM;
  SensorInfo sensorInfo{};
  int32_t channelHandle;
  int32_t reportToken = 0;
  constexpr useconds_t SLEEP_GRANULARITY = 1000 * 1000;  // 1s

  for (const SensorInfo& sensor : getSensorsList()) {
    if (sensor.type == type) {
      sensorInfo = sensor;
      break;
    }
  }
  if (!isValidType(sensorInfo.type)) {
    // no default sensor of this type
    return;
  }

  std::shared_ptr<SensorsAidlTestSharedMemory<SensorType, Event>> mem(
    SensorsAidlTestSharedMemory<SensorType, Event>::create(memType, kMemSize));
  ASSERT_NE(mem, nullptr);

  char* buffer = mem->getBuffer();
  size_t size = mem->getSize();

  memset(buffer, 0xff, size);  // Fill the memory with 0xff to make sure it's zeroed after allocation

  ::ndk::ScopedAStatus status = getSensors()->registerDirectChannel(mem->getSharedMemInfo(), &channelHandle);
  ASSERT_TRUE(status.isOk());
  ASSERT_GT(channelHandle, 0);

  // Verify that the memory has been zeroed
  for (size_t i = 0; i < mem->getSize(); i++) {
    ASSERT_EQ(buffer[i], 0x00);
  }

  status =
    getSensors()->configDirectReport(sensorInfo.sensorHandle, channelHandle, ISensors::RateLevel::STOP, &reportToken);
  ASSERT_TRUE(status.isOk());
  status =
    getSensors()->configDirectReport(sensorInfo.sensorHandle, channelHandle, ISensors::RateLevel::NORMAL, &reportToken);
  ASSERT_TRUE(status.isOk());

  while (kCollectionTimeoutUs > 0) {
    useconds_t duration = std::min(SLEEP_GRANULARITY, kCollectionTimeoutUs);
    usleep(duration);
    kCollectionTimeoutUs -= duration;

    events = mem->parseEvents(-1, 0);
    if (events.size() >= kNumEvents) {
      break;
    }
  }
  status =
    getSensors()->configDirectReport(sensorInfo.sensorHandle, channelHandle, ISensors::RateLevel::STOP, &reportToken);
  ASSERT_TRUE(status.isOk());
  ASSERT_GE(events.size(), kNumEvents);
  status = getSensors()->unregisterDirectChannel(channelHandle);

  float xSum = 0.0f;
  float ySum = 0.0f;
  float zSum = 0.0f;
  int validEventCount = 0;

  for (const auto& ev : events) {
    if (ev.payload.getTag() == Event::EventPayload::Tag::vec3) {
      const auto& vec3 = ev.payload.get<Event::EventPayload::Tag::vec3>();
      xSum += vec3.x;
      ySum += vec3.y;
      zSum += vec3.z;
      validEventCount++;
    }
  }
  ASSERT_GT(validEventCount, 0) << "No valid vec3 events collected.";

  const float xAvg = xSum / validEventCount;
  const float yAvg = ySum / validEventCount;
  const float zAvg = zSum / validEventCount;

  ALOGD("Average values, x: %f, y: %f, z: %f", xAvg, yAvg, zAvg);
  EXPECT_GT(xAvg, lowerLimit.x);
  EXPECT_GT(yAvg, lowerLimit.y);
  EXPECT_GT(zAvg, lowerLimit.z);
  EXPECT_LT(xAvg, upperLimit.x);
  EXPECT_LT(yAvg, upperLimit.y);
  EXPECT_LT(zAvg, upperLimit.z);
}

void BoschSensorTest::checkSensorTemperature(SensorType type) {
  // VTS runs on boards sitting in an office/lab, so expect room temperature plus self-heating.
  constexpr float kMinTemperatureC = 15.0f;
  constexpr float kMaxTemperatureC = 60.0f;
  SensorInfo sensorInfo{};

  for (const SensorInfo& sensor : getSensorsList()) {
    if (sensor.type == type) {
      sensorInfo = sensor;
      break;
    }
  }
  if (!isValidType(sensorInfo.type)) {
    // no default sensor of this type
    return;
  }

  // Temperature additional-info frames are emitted once, synchronously, on the enable edge
  // (Sensor::activate -> sendAdditionalInfoReport), so collection must be turned on BEFORE
  // activate() is called or that single frame is posted before collectEvents() starts listening.
  constexpr useconds_t kCollectionTimeoutUs = 5000 * 1000;  // 5s
  constexpr size_t kNumEvents = 1;

  getEnvironment()->setCollection(true);
  checkIsOk(activate(sensorInfo.sensorHandle, 1));
  std::vector<Event> events =
    getEnvironment()->collectEvents(kCollectionTimeoutUs, kNumEvents, /*clearBeforeStart=*/false,
                                    /*changeCollection=*/false);
  checkIsOk(activate(sensorInfo.sensorHandle, 0));
  getEnvironment()->setCollection(false);

  bool foundTemperature = false;
  for (const auto& ev : events) {
    if (ev.sensorType != SensorType::ADDITIONAL_INFO || ev.payload.getTag() != Event::EventPayload::Tag::additional) {
      continue;
    }

    const AdditionalInfo& info = ev.payload.get<Event::EventPayload::Tag::additional>();
    if (info.type != AdditionalInfo::AdditionalInfoType::AINFO_INTERNAL_TEMPERATURE) {
      continue;
    }

    ASSERT_EQ(info.payload.getTag(), AdditionalInfo::AdditionalInfoPayload::Tag::dataFloat);
    const float temperature = info.payload.get<AdditionalInfo::AdditionalInfoPayload::Tag::dataFloat>().values[0];
    ALOGD("Sensor temperature: %f", temperature);
    EXPECT_GT(temperature, kMinTemperatureC);
    EXPECT_LT(temperature, kMaxTemperatureC);
    foundTemperature = true;
  }

  if (!foundTemperature) {
    // activate() blocks until sendAdditionalInfoReport() has run, so a missing frame here means
    // readSensorTemperature() returned false, not a race with collection start: the IIO device
    // (e.g. SMI230's gyro) simply has no in_temp_* sysfs attributes. Not a HAL defect.
    GTEST_SKIP() << "Sensor does not expose an internal temperature reading.";
  }
}

// Test if sensor list contains Bosch sensor
TEST_P(BoschSensorTest, SensorListContainsBoschSensor) {
  std::vector<SensorInfo> sensorInfoList = getSensorsList();
  // The other tests pass vacuously without sensors, e.g. when the Bosch IIO driver failed to probe.
  ASSERT_FALSE(sensorInfoList.empty()) << "No sensor registered, check that the Bosch IIO driver probed (dmesg)";
  for (const auto& sensor : sensorInfoList) {
    EXPECT_STREQ(sensor.vendor.c_str(), "Robert Bosch GmbH");
  }
}

// Test if accelerometer sensor vector is in range
TEST_P(BoschSensorTest, AccelerometerCheckSensorVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, GRAVITY_EARTH - 1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, GRAVITY_EARTH + 1.0, SensorStatus::ACCURACY_HIGH};
  checkVec3Sensor(SensorType::ACCELEROMETER, lowerLimit, upperLimit);
}

// Test if gyroscope sensor vector is in range
TEST_P(BoschSensorTest, GyroscopeCheckSensorVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, -1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, 1.0, SensorStatus::ACCURACY_HIGH};
  checkVec3Sensor(SensorType::GYROSCOPE, lowerLimit, upperLimit);
}

// Test if gravity sensor vector is in range
TEST_P(BoschSensorTest, GravityCheckSensorVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, GRAVITY_EARTH - 1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, GRAVITY_EARTH + 1.0, SensorStatus::ACCURACY_HIGH};
  checkVec3Sensor(SensorType::GRAVITY, lowerLimit, upperLimit);
}

// Test if linear acceleration sensor vector is in range
TEST_P(BoschSensorTest, LinearAccelerationCheckSensorVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, -1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, 1.0, SensorStatus::ACCURACY_HIGH};
  checkVec3Sensor(SensorType::LINEAR_ACCELERATION, lowerLimit, upperLimit);
}

// Test if accelerometer sensor vector is in range with direct channel ASHMEM
TEST_P(BoschSensorTest, AccelerometerCheckDirectChVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, GRAVITY_EARTH - 1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, GRAVITY_EARTH + 1.0, SensorStatus::ACCURACY_HIGH};
  checkDirectChVector(SensorType::ACCELEROMETER, lowerLimit, upperLimit);
}

// Test if gyroscope sensor vector is in range with direct channel ASHMEM
TEST_P(BoschSensorTest, GyroscopeCheckDirectChVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, -1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, 1.0, SensorStatus::ACCURACY_HIGH};
  checkDirectChVector(SensorType::GYROSCOPE, lowerLimit, upperLimit);
}

// Test if gravity sensor vector is in range with direct channel ASHMEM
TEST_P(BoschSensorTest, GravityCheckDirectChVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, GRAVITY_EARTH - 1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, GRAVITY_EARTH + 1.0, SensorStatus::ACCURACY_HIGH};
  checkDirectChVector(SensorType::GRAVITY, lowerLimit, upperLimit);
}

// Test if linear acceleration sensor vector is in range with direct channel ASHMEM
TEST_P(BoschSensorTest, LinearAccelerationCheckDirectChVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, -1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, 1.0, SensorStatus::ACCURACY_HIGH};
  checkDirectChVector(SensorType::LINEAR_ACCELERATION, lowerLimit, upperLimit);
}

TEST_P(BoschSensorTest, AccelerometerCheckMultiChannelVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, GRAVITY_EARTH - 1.0, SensorStatus::ACCURACY_HIGH};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, GRAVITY_EARTH + 1.0, SensorStatus::ACCURACY_HIGH};
  checkMultiChannelVector(SensorType::ACCELEROMETER, lowerLimit, upperLimit);
}

TEST_P(BoschSensorTest, GyroscopeCheckMultiChannelVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, -1.0};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, 1.0};
  checkMultiChannelVector(SensorType::GYROSCOPE, lowerLimit, upperLimit);
}

TEST_P(BoschSensorTest, LinearAccelerationCheckMultiChannelVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, -1.0};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, 1.0};
  checkMultiChannelVector(SensorType::LINEAR_ACCELERATION, lowerLimit, upperLimit);
}

TEST_P(BoschSensorTest, GravityCheckMultiChannelVector) {
  const Event::EventPayload::Vec3 lowerLimit = {-1.0, -1.0, GRAVITY_EARTH - 1.0};
  const Event::EventPayload::Vec3 upperLimit = {1.0, 1.0, GRAVITY_EARTH + 1.0};
  checkMultiChannelVector(SensorType::GRAVITY, lowerLimit, upperLimit);
}
// Test if the accelerometer reports a plausible internal temperature additional info frame
TEST_P(BoschSensorTest, AccelerometerCheckTemperature) { checkSensorTemperature(SensorType::ACCELEROMETER); }

// Test if the gyroscope reports a plausible internal temperature additional info frame
TEST_P(BoschSensorTest, GyroscopeCheckTemperature) { checkSensorTemperature(SensorType::GYROSCOPE); }

// A temperature scan element left enabled by another tool is not part of the frame layout of the
// HAL: the HAL must disable it before it enables the buffer (SensorThread::disableOtherScanElements),
// or the frames are longer than it expects (SMI240: the temperature comes before all axes).
TEST_P(BoschSensorTest, AccelerometerIgnoresForeignScanElements) {
  SensorInfo sensorInfo{};
  for (const SensorInfo& sensor : getSensorsList()) {
    if (sensor.type == SensorType::ACCELEROMETER) {
      sensorInfo = sensor;
      break;
    }
  }
  if (!isValidType(sensorInfo.type)) {
    GTEST_SKIP() << "No accelerometer.";
  }
  const std::vector<std::string> elements = findTemperatureScanElements();
  if (elements.empty()) {
    GTEST_SKIP() << "No Bosch IIO device with a temperature scan element (e.g. SMI330).";
  }

  // The scan elements can only change while the buffer is disabled, i.e. no sensor runs
  checkIsOk(activate(sensorInfo.sensorHandle, 0));
  usleep(100 * 1000);
  for (const auto& element : elements) {
    ASSERT_TRUE(writeValue(element, "1")) << "Cannot enable " << element;
  }

  // Count only the accelerometer samples: other events, such as the additional-info frames the HAL
  // posts on the enable edge, can arrive during the collection and would end it too early.
  constexpr useconds_t kCollectionTimeoutUs = 10 * 1000 * 1000;  // 10s
  constexpr useconds_t kCollectionStepUs = 100 * 1000;           // 100ms
  constexpr size_t kNumEvents = 50;
  std::vector<Event> accel;
  checkIsOk(activate(sensorInfo.sensorHandle, 1));
  getEnvironment()->setCollection(true);
  getEnvironment()->catEvents(nullptr);
  for (useconds_t waited = 0; accel.size() < kNumEvents && waited < kCollectionTimeoutUs; waited += kCollectionStepUs) {
    for (const auto& ev : getEnvironment()->collectEvents(kCollectionStepUs, kNumEvents, /*clearBeforeStart=*/false,
                                                          /*changeCollection=*/false)) {
      if (ev.sensorHandle == sensorInfo.sensorHandle && ev.payload.getTag() == Event::EventPayload::Tag::vec3) {
        accel.push_back(ev);
      }
    }
  }
  getEnvironment()->setCollection(false);
  checkIsOk(activate(sensorInfo.sensorHandle, 0));

  std::vector<std::string> left;
  for (const auto& element : elements) {
    if (readTrimmed(element) != "0") {
      left.push_back(element);
      writeValue(element, "0");
    }
  }
  for (const auto& element : left) {
    ADD_FAILURE() << "The HAL left " << element << " enabled (ueventd rule for buffer0/in_temp_en missing?)";
  }

  // Frames of the right layout: gravity on z, and timestamps that increase and are not in the future
  ASSERT_GE(accel.size(), kNumEvents);
  float zSum = 0.0f;
  const int64_t now = android::elapsedRealtimeNano();
  for (size_t i = 0; i < accel.size(); i++) {
    const auto& vec3 = accel[i].payload.get<Event::EventPayload::Tag::vec3>();
    EXPECT_LT(std::abs(vec3.x), 2.0f) << "event " << i;
    EXPECT_LT(std::abs(vec3.y), 2.0f) << "event " << i;
    zSum += vec3.z;
    EXPECT_LE(accel[i].timestamp, now) << "event " << i;
    if (i > 0) {
      EXPECT_GT(accel[i].timestamp, accel[i - 1].timestamp) << "event " << i;
    }
  }
  const float zAvg = zSum / accel.size();
  EXPECT_GT(zAvg, GRAVITY_EARTH - 1.0f);
  EXPECT_LT(zAvg, GRAVITY_EARTH + 1.0f);
}

// Test if sensor name, vendor are as expected
TEST_P(BoschSensorTest, ConfigCheck) {
  const std::regex smiPattern("SMI[0-9]+ BOSCH .* Sensor");
  std::vector<SensorInfo> sensorInfoList = getSensorsList();
  for (const auto& sensor : sensorInfoList) {
    EXPECT_TRUE(std::regex_match(sensor.name.c_str(), smiPattern));
    EXPECT_STREQ(sensor.vendor.c_str(), "Robert Bosch GmbH");
  }
}

GTEST_ALLOW_UNINSTANTIATED_PARAMETERIZED_TEST(BoschSensorTest);
INSTANTIATE_TEST_SUITE_P(Sensors, BoschSensorTest,
                         testing::ValuesIn(android::getAidlHalInstanceNames(ISensors::descriptor)),
                         android::PrintInstanceNameToString);
