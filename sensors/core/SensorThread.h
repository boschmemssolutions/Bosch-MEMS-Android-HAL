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

#ifndef ANDROID_HARDWARE_BOSCH_SENSOR_THREAD_H
#define ANDROID_HARDWARE_BOSCH_SENSOR_THREAD_H

#include <array>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "FileHandler.h"
#include "ISensorHal.h"
#include "ISensorThread.h"

namespace bosch {
namespace sensors {

enum class IioDevice { ACC_AND_GYRO_COMBINED, ACC_AND_GYRO_SEPARATE };

template <IioDevice Mode>
class SensorThread : public ISensorThread {
public:
  SensorThread() = default;
  ~SensorThread() override;

  void init(SensorTypeIndex idx, int deviceNum, std::function<void(int64_t)> odrCallback, ScanType scanType,
            const std::array<float, 9>& rotationMatrix, const std::string& drdyTrigger = "") override;
  void setResolution(SensorTypeIndex idx, float resolution) override;

  void registerObserver(SensorTypeIndex idx, const std::shared_ptr<ISensorValues>& observer) override;
  void removeObserver(SensorTypeIndex idx, const std::shared_ptr<ISensorValues>& observer) override;

  void enable(SensorTypeIndex idx, bool enable, const std::string& sysfsPwr, const std::string& mode) override;
  void setSamplingRate(SensorTypeIndex idx, int64_t samplingPeriodNs, int64_t reportLatencyNs) override;

  void flush() override;

private:
  static constexpr size_t kOpModeChangeWmLimit = 5;
  static constexpr size_t kPollTimeoutMs = 200;

  // Scan elements of one sensor: x/y/z, each stored as 16-bit little-endian value.
  static constexpr size_t kAxisCount = 3;
  static constexpr size_t kAxisStorageBytes = 2;
  static constexpr size_t kTimestampBytes = sizeof(int64_t);
  // Largest frame: accel x/y/z + gyro x/y/z (combined device) and the 8-byte aligned timestamp.
  static constexpr size_t kMaxFrameLength = Mode == IioDevice::ACC_AND_GYRO_COMBINED ? 24 : 16;

  static constexpr size_t kMaxLocalBufferSize = MAX_LOCAL_FRAMES * kMaxFrameLength;

  // Layout of one frame in the IIO buffer. The IIO core packs the enabled scan elements in scan
  // index order (accel before gyro) and aligns the timestamp to its size, so the layout depends
  // on which sensors have their scan elements enabled.
  struct FrameLayout {
    std::array<bool, IDX_LENGTH> scanEnabled{false, false};
    std::array<size_t, IDX_LENGTH> dataOffset{0, 0};
    size_t timestampOffset{0};
    size_t length{0};
  };
  static FrameLayout computeFrameLayout(const std::array<bool, IDX_LENGTH>& scanEnabled);

  static void startThread(SensorThread* sensor);

  void run();
  void start();
  void stop();

  void switchToDataReadyMode();
  void switchToHwFifoMode();
  void switchToSwTimerMode(SensorTypeIndex idx);
  void setPowerMode(const std::string& sysfsPwr, const std::string& mode);
  bool updateScanElements(const std::array<bool, IDX_LENGTH>& enable);
  bool writeScanElements(SensorTypeIndex idx, bool enable);
  bool disableOtherScanElements();
  bool updateSamplingRate(bool isRunning);
  size_t capToHwFifoWatermark(size_t watermark);
  void readIioBufferAndNotify(int fd);
  void notify(const std::array<uint8_t, kMaxLocalBufferSize>& buf, ssize_t readSize, bool flushRequest);
  void cleanAndCopyObservers(SensorTypeIndex idx, std::vector<std::weak_ptr<ISensorValues>>& observersCopy);

  enum ScanType mScanType;
  int mDeviceNum{-1};
  int mTimerTriggerNum{-1};
  float mAccResolution{1};
  float mGyroResolution{1};
  std::string mIioDevice{};
  std::string mCharDevice{};
  std::string mDrdyTrigger{};
  std::array<std::function<void(int64_t)>, IDX_LENGTH> mOdrCallback{};
  std::array<std::vector<std::weak_ptr<ISensorValues>>, IDX_LENGTH> mObservers{};
  std::array<float, 9> mRotationMatrix{};

  std::array<bool, IDX_LENGTH> mIsEnabled{false, false};
  // Sensors whose scan elements belong to this IIO device (set by init()).
  std::array<bool, IDX_LENGTH> mHasScanElements{false, false};
  // Layout of the frames in the IIO buffer; changed only while the buffer is disabled.
  FrameLayout mFrameLayout{};
  // A scan element write and its rollback failed: the IIO buffer layout is unknown, the buffer
  // stays disabled until all scan elements are written again (sensor thread only, after init()).
  bool mScanUnconfirmed{false};
  std::array<int64_t, IDX_LENGTH> mSamplingPeriodNs{0, 0};
  std::array<int64_t, IDX_LENGTH> mReportLatencyNs{0, 0};
  int64_t mWatermark{1};

  std::atomic_size_t mFlushRequestCount{0};

  std::atomic_bool mStopThread{false};
  std::atomic_bool mSamplingRateChangeRequest{false};
  std::mutex mRunMutex;
  std::thread mRunThread;
};

using SensorThreadCombined = SensorThread<IioDevice::ACC_AND_GYRO_COMBINED>;
using SensorThreadSeparate = SensorThread<IioDevice::ACC_AND_GYRO_SEPARATE>;

}  // namespace sensors
}  // namespace bosch

#endif  // ANDROID_HARDWARE_BOSCH_SENSOR_THREAD_H
