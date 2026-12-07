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

#include "SensorThread.h"

#include <android-base/unique_fd.h>
#include <dirent.h>
#include <inttypes.h>
#include <log/log.h>
#include <poll.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iomanip>
#include <memory>
#include <sstream>

using namespace bosch::sensors;
using namespace bosch::hwctl;

namespace {

constexpr char kScanElementDir[] = "buffer0/";
constexpr char kTimestampScanElement[] = "in_timestamp_en";
// Scan elements of each sensor, below kScanElementDir.
constexpr std::array<std::array<const char*, 3>, IDX_LENGTH> kScanElements = {{
  {"in_accel_x_en", "in_accel_y_en", "in_accel_z_en"},
  {"in_anglvel_x_en", "in_anglvel_y_en", "in_anglvel_z_en"},
}};

}  // namespace

template <IioDevice Mode>
SensorThread<Mode>::~SensorThread() {
  stop();
}

template <IioDevice Mode>
void SensorThread<Mode>::init(SensorTypeIndex idx, int deviceNum, std::function<void(int64_t)> odrCallback,
                              ScanType scanType, const std::array<float, 9>& rotationMatrix,
                              const std::string& drdyTrigger) {
  std::lock_guard<std::mutex> lock(mRunMutex);

  if (deviceNum != mDeviceNum) {
    mDeviceNum = deviceNum;
    mScanType = scanType;
    mRotationMatrix = rotationMatrix;
    mDrdyTrigger = drdyTrigger;
    mIioDevice = "/sys/bus/iio/devices/iio:device" + std::to_string(deviceNum) + "/";
    mCharDevice = "/dev/iio:device" + std::to_string(deviceNum);

    { WriteReadbackHandler(mIioDevice, "buffer0/enable", "0"); }
    { WriteReadbackHandler(mIioDevice, "buffer0/in_timestamp_en", "1"); }
    { WriteReadbackHandler(mIioDevice, "buffer0/length", std::to_string(IIO_BUFFER_LENGTH)); }
    { WriteReadbackHandler(mIioDevice, "buffer0/watermark", "1"); }

    if (mScanType == ScanType::DRDY) {
      switchToDataReadyMode();
    } else if (mScanType == ScanType::HW_FIFO) {
      switchToHwFifoMode();
    } else if (mScanType == ScanType::SW_TIMER) {
      switchToSwTimerMode(idx);
    }
  }

  mOdrCallback[idx] = odrCallback;

  // SMI230 has a separate thread (IIO device) for accel and gyro. The scan elements of a sensor
  // are enabled only while the sensor is enabled (see updateSamplingRate()); start disabled, also
  // if a previous HAL instance left them enabled.
  mHasScanElements[idx] = true;
  if (!writeScanElements(idx, false)) {
    mScanUnconfirmed = true;
  }
  mFrameLayout.scanEnabled[idx] = false;
  mFrameLayout = computeFrameLayout(mFrameLayout.scanEnabled);
}

template <IioDevice Mode>
typename SensorThread<Mode>::FrameLayout SensorThread<Mode>::computeFrameLayout(
  const std::array<bool, IDX_LENGTH>& scanEnabled) {
  FrameLayout layout{};
  layout.scanEnabled = scanEnabled;

  size_t offset = 0;
  for (size_t idx = 0; idx < IDX_LENGTH; idx++) {
    if (scanEnabled[idx]) {
      layout.dataOffset[idx] = offset;
      offset += kAxisCount * kAxisStorageBytes;
    }
  }
  layout.timestampOffset = (offset + kTimestampBytes - 1) / kTimestampBytes * kTimestampBytes;
  layout.length = layout.timestampOffset + kTimestampBytes;
  return layout;
}

template <IioDevice Mode>
bool SensorThread<Mode>::writeScanElements(SensorTypeIndex idx, bool enable) {
  bool ok = true;
  for (const char* element : kScanElements[idx]) {
    WriteReadbackHandler handler(mIioDevice, std::string(kScanElementDir) + element);
    if (handler.writeAndRead(enable ? "1" : "0") != 0) {
      ALOGE("Failed to %s scan element %s%s%s", enable ? "enable" : "disable", mIioDevice.c_str(), kScanElementDir,
            element);
      ok = false;
    }
  }
  return ok;
}

template <IioDevice Mode>
bool SensorThread<Mode>::disableOtherScanElements() {
  // The frame layout holds only the scan elements of this HAL and the timestamp. A device can have
  // more, e.g. the temperature of SMI230 and SMI240, which another tool may have left enabled.
  // Returns false if one of them stays enabled: the layout of the IIO buffer is then unknown.
  const std::string dirPath = mIioDevice + kScanElementDir;
  std::unique_ptr<DIR, int (*)(DIR*)> dir(opendir(dirPath.c_str()), closedir);
  if (!dir) {
    ALOGE("SensorThread[%d]: cannot list %s (errno: %d)", mDeviceNum, dirPath.c_str(), errno);
    return false;
  }

  bool ok = true;
  for (const dirent* entry = readdir(dir.get()); entry != nullptr; entry = readdir(dir.get())) {
    const std::string name = entry->d_name;
    const std::string suffix = "_en";
    if (name.size() <= suffix.size() || name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0 ||
        name == kTimestampScanElement) {
      continue;
    }
    bool own = false;
    for (size_t idx = 0; idx < IDX_LENGTH; idx++) {
      for (const char* element : kScanElements[idx]) {
        own = own || (mHasScanElements[idx] && name == element);
      }
    }
    if (own) {
      continue;
    }

    std::string value;
    if (ReadHandler(dirPath, name).read(value) != 0) {
      ok = false;
    } else if (value != "0" && WriteReadbackHandler(dirPath, name).writeAndRead("0") != 0) {
      ALOGE("SensorThread[%d]: cannot disable scan element %s%s", mDeviceNum, dirPath.c_str(), name.c_str());
      ok = false;
    }
  }
  return ok;
}

template <IioDevice Mode>
bool SensorThread<Mode>::updateScanElements(const std::array<bool, IDX_LENGTH>& enable) {
  // Must only be called while the buffer is disabled: the IIO core rejects scan element changes
  // of an enabled buffer, and the frame layout must not change while frames are read. Returns
  // false if the scan elements, and so the layout of the IIO buffer, are unknown.
  std::array<bool, IDX_LENGTH> scanEnabled;
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    scanEnabled = mFrameLayout.scanEnabled;
  }

  bool changed = false;
  // Checked on every update: a scan element can be enabled from outside while the buffer is off.
  bool confirmed = disableOtherScanElements();
  for (size_t idx = 0; idx < IDX_LENGTH; idx++) {
    const bool wanted = mHasScanElements[idx] && enable[idx];
    // After a failed rollback the cache is not trusted: write all scan elements again.
    if (!mHasScanElements[idx] || (scanEnabled[idx] == wanted && !mScanUnconfirmed)) {
      continue;
    }
    const auto sensor = static_cast<SensorTypeIndex>(idx);
    if (writeScanElements(sensor, wanted)) {
      scanEnabled[idx] = wanted;
    } else if (writeScanElements(sensor, false)) {
      // Axes switched only in part do not match the frame layout. All axes of the sensor are off
      // again, so that it is not reported; the next sampling rate update retries.
      scanEnabled[idx] = false;
    } else {
      ALOGE("SensorThread[%d]: scan elements of sensor %zu unknown", mDeviceNum, idx);
      scanEnabled[idx] = false;
      confirmed = false;
    }
    changed = true;
  }
  mScanUnconfirmed = !confirmed;

  if (changed) {
    std::lock_guard<std::mutex> lock(mRunMutex);
    mFrameLayout = computeFrameLayout(scanEnabled);
    ALOGD("SensorThread[%d]: scan accel=%d gyro=%d, frame length %zu", mDeviceNum, scanEnabled[ACCEL_IDX],
          scanEnabled[GYRO_IDX], mFrameLayout.length);
  }
  return confirmed;
}

template <IioDevice Mode>
void SensorThread<Mode>::switchToDataReadyMode() {
  ALOGD("Switching to data ready mode");

  if (mDrdyTrigger.empty()) {
    ALOGE("Trigger name is empty, cannot switch to data ready mode");
    return;
  }
  WriteReadbackHandler(mIioDevice, "trigger/current_trigger", mDrdyTrigger);
}

template <IioDevice Mode>
void SensorThread<Mode>::switchToHwFifoMode() {
  ALOGD("Switching to hardware fifo mode");

  WriteHandler(mIioDevice, "trigger/current_trigger", "none");

  std::string readback;
  ReadHandler handler(mIioDevice, "trigger/current_trigger");
  const int ret = handler.read(readback);
  if (ret) {
    ALOGE("Failed to read current trigger");
  } else {
    if (!readback.empty()) ALOGE("Failed to switch to hardware fifo mode");
  }
}

template <IioDevice Mode>
void SensorThread<Mode>::switchToSwTimerMode(SensorTypeIndex idx) {
  ALOGD("Switching to software timer mode");

  const std::string trigger = "bosch_hrtimer_trigger" + std::to_string(idx);
  const int ret = createDirectory("/config/iio/triggers/hrtimer/" + trigger);
  if (ret) {
    ALOGE("Failed to create hrtimer trigger directory");
    return;
  }

  const bool triggerExists = isTriggerAvailable(trigger, &mTimerTriggerNum);
  if (!triggerExists) {
    ALOGE("Trigger %s not available", trigger.c_str());
    return;
  }

  WriteReadbackHandler(mIioDevice, "trigger/current_trigger", trigger);
}

template <IioDevice Mode>
void SensorThread<Mode>::setResolution(SensorTypeIndex idx, float resolution) {
  std::lock_guard<std::mutex> lock(mRunMutex);

  if (idx == ACCEL_IDX) {
    mAccResolution = resolution;
  } else if (idx == GYRO_IDX) {
    mGyroResolution = resolution;
  }
}

template <IioDevice Mode>
void SensorThread<Mode>::start() {
  std::lock_guard<std::mutex> lock(mRunMutex);
  if (mRunThread.joinable()) {
    ALOGW("SensorThread[%d]: already running", mDeviceNum);
    return;
  }

  mStopThread.store(false);
  mRunThread = std::thread(startThread, this);
}

template <IioDevice Mode>
void SensorThread<Mode>::stop() {
  mStopThread.store(true);

  std::thread threadToJoin;
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    if (!mRunThread.joinable()) {
      ALOGW("SensorThread[%d]: already stopped", mDeviceNum);
      return;
    }

    threadToJoin = std::move(mRunThread);
  }
  threadToJoin.join();
}

template <IioDevice Mode>
void SensorThread<Mode>::startThread(SensorThread<Mode>* sensor) {
  sensor->run();
}

template <IioDevice Mode>
void SensorThread<Mode>::run() {
  android::base::unique_fd fd(open(mCharDevice.c_str(), O_RDONLY | O_NONBLOCK));
  if (fd.get() < 0) {
    ALOGE("Failed to open iio char device: %s", mCharDevice.c_str());
    return;
  }

  pollfd iioPollfd;
  iioPollfd.fd = fd.get();
  iioPollfd.events = POLLIN;

  if (updateSamplingRate(false)) {
    WriteReadbackHandler(mIioDevice, "buffer0/enable", "1");
  }

  while (!mStopThread.load()) {
    bool specialEvent = false;
    const int ret = poll(&iioPollfd, 1, kPollTimeoutMs);

    if (mFlushRequestCount.load() > 0) {
      specialEvent = true;
      readIioBufferAndNotify(iioPollfd.fd);
    }
    if (mSamplingRateChangeRequest.load()) {
      specialEvent = true;
      updateSamplingRate(true);
    }
    if ((ret > 0) && (iioPollfd.revents & POLLIN)) {
      if (!specialEvent) {
        readIioBufferAndNotify(iioPollfd.fd);
      }
    }
  }

  WriteReadbackHandler(mIioDevice, "buffer0/enable", "0");
}

template <IioDevice Mode>
void SensorThread<Mode>::readIioBufferAndNotify(int fd) {
  ssize_t readSize = 0;
  ssize_t combinedReadSize = 0;
  std::array<uint8_t, kMaxLocalBufferSize> buffer{};
  size_t frameLength;
  {
    // Only this thread changes the frame layout, so it stays valid for this read.
    std::lock_guard<std::mutex> lock(mRunMutex);
    frameLength = mFrameLayout.length;
  }
  const size_t readLength = MAX_LOCAL_FRAMES * frameLength;

  if (mScanUnconfirmed) {
    // The buffer is disabled, but frames of the previous layout can remain in it and keep poll()
    // reporting data. Their layout is unknown: drop them unparsed. A flush completes without data.
    while (read(fd, buffer.data(), buffer.size()) > 0) {
    }
  }

  while (!mScanUnconfirmed && (readSize = read(fd, buffer.data(), readLength)) > 0) {
    notify(buffer, readSize, false);
    combinedReadSize += readSize;

    if (mFlushRequestCount.load() > 0) {
      // A flush completes after all samples batched before it, not after a watermark: read until
      // the IIO buffer, which the driver refills from its hardware FIFO, returns fewer frames.
      if (readSize < static_cast<ssize_t>(readLength)) {
        break;
      }
    } else if (combinedReadSize >= static_cast<ssize_t>(mWatermark * frameLength)) {
      break;
    }
    if (readSize == static_cast<ssize_t>(readLength)) {
      usleep(100);  // Yield to other threads
    }
  }

  while (mFlushRequestCount.load() > 0) {
    notify(buffer, 0, true);
  }
}

template <IioDevice Mode>
void SensorThread<Mode>::notify(const std::array<uint8_t, kMaxLocalBufferSize>& buf, ssize_t readSize,
                                bool flushRequest) {
  std::vector<SensorValues> accValues{};
  std::vector<SensorValues> gyroValues{};
  std::vector<std::weak_ptr<ISensorValues>> accObserversCopy;
  std::vector<std::weak_ptr<ISensorValues>> gyroObserversCopy;
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    const FrameLayout& layout = mFrameLayout;
    const ssize_t frameCount = readSize / static_cast<ssize_t>(layout.length);

    // A sensor is reported only if it is enabled and its scan elements are in the frame. Both can
    // differ briefly after enable()/disable() until the thread has updated the scan elements.
    const bool reportAcc = mIsEnabled[ACCEL_IDX] && layout.scanEnabled[ACCEL_IDX];
    const bool reportGyro = mIsEnabled[GYRO_IDX] && layout.scanEnabled[GYRO_IDX];
    const size_t accXIdx = layout.dataOffset[ACCEL_IDX];
    const size_t accYIdx = accXIdx + kAxisStorageBytes;
    const size_t accZIdx = accYIdx + kAxisStorageBytes;
    const size_t gyroXIdx = layout.dataOffset[GYRO_IDX];
    const size_t gyroYIdx = gyroXIdx + kAxisStorageBytes;
    const size_t gyroZIdx = gyroYIdx + kAxisStorageBytes;
    const size_t timestampIdx = layout.timestampOffset;

    if (frameCount > 1) {
      if (reportAcc) {
        accValues.reserve(frameCount);
      }
      if (reportGyro) {
        gyroValues.reserve(frameCount);
      }
    }

    for (ssize_t i = 0; i < frameCount; i++) {
      const size_t idx = i * layout.length;
      // The kernel emits IIO timestamps in the CLOCK_BOOTTIME domain (the driver calls
      // iio_device_set_clock(indio_dev, CLOCK_BOOTTIME)), which is exactly the domain of
      // Android's elapsedRealtimeNano(). Use it verbatim so that on SMI230 the accel and gyro
      // (separate IIO devices) share one common clock and their samples can be paired for
      // gravity/linear-acceleration fusion. Samples are captured before we read them, so the
      // timestamp is always <= now, which satisfies CTS EventTimestampSynchronizationVerification
      // without any synthetic-clock correction. For HW-FIFO batches the driver already back-dates
      // each historical frame, so per-sample spacing is preserved.
      int64_t timestamp;
      memcpy(&timestamp, buf.data() + timestampIdx + idx, sizeof(timestamp));

      if (reportAcc) {
        SensorValues value{};
        value.type = BoschSensorType::ACCEL;
        value.timestamp = timestamp;
        const int16_t x = static_cast<int16_t>((buf.at(accXIdx + idx + 1) << 8) | buf.at(accXIdx + idx));
        const int16_t y = static_cast<int16_t>((buf.at(accYIdx + idx + 1) << 8) | buf.at(accYIdx + idx));
        const int16_t z = static_cast<int16_t>((buf.at(accZIdx + idx + 1) << 8) | buf.at(accZIdx + idx));
        const float x_rot = mRotationMatrix[0] * x + mRotationMatrix[1] * y + mRotationMatrix[2] * z;
        const float y_rot = mRotationMatrix[3] * x + mRotationMatrix[4] * y + mRotationMatrix[5] * z;
        const float z_rot = mRotationMatrix[6] * x + mRotationMatrix[7] * y + mRotationMatrix[8] * z;
        value.data[0] = x_rot * mAccResolution;
        value.data[1] = y_rot * mAccResolution;
        value.data[2] = z_rot * mAccResolution;
        accValues.push_back(value);
      }

      if (reportGyro) {
        SensorValues value{};
        value.type = BoschSensorType::GYRO;
        value.timestamp = timestamp;
        const int16_t x = static_cast<int16_t>((buf.at(gyroXIdx + idx + 1) << 8) | buf.at(gyroXIdx + idx));
        const int16_t y = static_cast<int16_t>((buf.at(gyroYIdx + idx + 1) << 8) | buf.at(gyroYIdx + idx));
        const int16_t z = static_cast<int16_t>((buf.at(gyroZIdx + idx + 1) << 8) | buf.at(gyroZIdx + idx));
        const float x_rot = mRotationMatrix[0] * x + mRotationMatrix[1] * y + mRotationMatrix[2] * z;
        const float y_rot = mRotationMatrix[3] * x + mRotationMatrix[4] * y + mRotationMatrix[5] * z;
        const float z_rot = mRotationMatrix[6] * x + mRotationMatrix[7] * y + mRotationMatrix[8] * z;
        value.data[0] = x_rot * mGyroResolution;
        value.data[1] = y_rot * mGyroResolution;
        value.data[2] = z_rot * mGyroResolution;
        gyroValues.push_back(value);
      }
    }

    if (flushRequest) {
      if (mIsEnabled[ACCEL_IDX]) {
        SensorValues value{};
        value.type = BoschSensorType::ACCEL;
        value.flushRequest = true;
        accValues.push_back(value);
      }
      if (mIsEnabled[GYRO_IDX]) {
        SensorValues value{};
        value.type = BoschSensorType::GYRO;
        value.flushRequest = true;
        gyroValues.push_back(value);
      }
      mFlushRequestCount.fetch_sub(1);
    }

    cleanAndCopyObservers(ACCEL_IDX, accObserversCopy);
    cleanAndCopyObservers(GYRO_IDX, gyroObserversCopy);
  }

  if (!accValues.empty()) {
    for (const auto& obs : accObserversCopy) {
      if (auto observerPtr = obs.lock()) {
        observerPtr->update(accValues);
      }
    }
  }
  if (!gyroValues.empty()) {
    for (const auto& obs : gyroObserversCopy) {
      if (auto observerPtr = obs.lock()) {
        observerPtr->update(gyroValues);
      }
    }
  }
}

template <IioDevice Mode>
void SensorThread<Mode>::flush() {
  mFlushRequestCount.fetch_add(1);
}

template <IioDevice Mode>
void SensorThread<Mode>::registerObserver(SensorTypeIndex idx, const std::shared_ptr<ISensorValues>& observer) {
  std::lock_guard<std::mutex> lock(mRunMutex);
  mObservers[idx].push_back(observer);
}

template <IioDevice Mode>
void SensorThread<Mode>::removeObserver(SensorTypeIndex idx, const std::shared_ptr<ISensorValues>& observer) {
  std::lock_guard<std::mutex> lock(mRunMutex);
  mObservers[idx].erase(
    std::remove_if(mObservers[idx].begin(), mObservers[idx].end(),
                   [observer](const std::weak_ptr<ISensorValues>& obs) { return obs.lock() == observer; }),
    mObservers[idx].end());
}

template <IioDevice Mode>
void SensorThread<Mode>::cleanAndCopyObservers(SensorTypeIndex idx,
                                               std::vector<std::weak_ptr<ISensorValues>>& observersCopy) {
  mObservers[idx].erase(std::remove_if(mObservers[idx].begin(), mObservers[idx].end(),
                                       [&observersCopy](const std::weak_ptr<ISensorValues>& obs) {
                                         std::shared_ptr<ISensorValues> sharedObs = obs.lock();
                                         if (sharedObs) {
                                           observersCopy.push_back(obs);
                                           return false;
                                         }
                                         return true;
                                       }),
                        mObservers[idx].end());
}

template <IioDevice Mode>
void SensorThread<Mode>::enable(SensorTypeIndex idx, bool enable, const std::string& sysfsPwr,
                                const std::string& mode) {
  bool wasAnyEnabled = false;
  bool isAnyEnabled = false;
  {
    std::lock_guard<std::mutex> lock(mRunMutex);
    if (enable == mIsEnabled[idx]) {
      return;  // nothing changed
    }
    wasAnyEnabled = mIsEnabled[ACCEL_IDX] || mIsEnabled[GYRO_IDX];
    mIsEnabled[idx] = enable;
    isAnyEnabled = mIsEnabled[ACCEL_IDX] || mIsEnabled[GYRO_IDX];
  }

  if (enable) {
    setPowerMode(sysfsPwr, mode);
  }

  mSamplingRateChangeRequest.store(true);

  if (enable && !wasAnyEnabled) {
    start();
  } else if (!isAnyEnabled) {
    stop();
  }

  if (!enable) {
    setPowerMode(sysfsPwr, mode);
  }
}

template <IioDevice Mode>
void SensorThread<Mode>::setPowerMode(const std::string& sysfsPwr, const std::string& mode) {
  if (!sysfsPwr.empty() && !mode.empty()) {
    { WriteHandler(mIioDevice, sysfsPwr, mode); }
    usleep(100000);

    std::string readback;
    ReadHandler handler(mIioDevice, sysfsPwr);
    const int ret = handler.read(readback);
    if (ret || (readback != mode)) ALOGE("Failed to set power mode %s to %s", mode.c_str(), sysfsPwr.c_str());
  }
}

template <IioDevice Mode>
void SensorThread<Mode>::setSamplingRate(SensorTypeIndex idx, int64_t samplingPeriodNs, int64_t reportLatencyNs) {
  std::lock_guard<std::mutex> lock(mRunMutex);
  mSamplingPeriodNs[idx] = samplingPeriodNs;
  mReportLatencyNs[idx] = reportLatencyNs;
  mSamplingRateChangeRequest.store(true);
}

template <IioDevice Mode>
size_t SensorThread<Mode>::capToHwFifoWatermark(size_t watermark) {
  static const std::string kAttr = "buffer0/hwfifo_watermark_max";
  // Not all drivers report the limit (e.g. SMI230); ReadHandler would log a missing file as error.
  if (access((mIioDevice + kAttr).c_str(), R_OK) != 0) {
    return watermark;
  }

  float max = 0;
  ReadHandler handler(mIioDevice, kAttr);
  if (handler.readFloat(max) != 0 || max < 1) {
    return watermark;
  }
  const size_t limit = static_cast<size_t>(max);
  if (watermark <= limit) {
    return watermark;
  }
  // Split into equal batches that fit the hardware FIFO: 500 samples with a limit of 335 become
  // 2 x 250. Capping at the limit instead delivers 335 samples per batch, so the second batch
  // comes after 670 samples, later than the requested latency allows for two batches.
  const size_t batches = (watermark + limit - 1) / limit;
  return (watermark + batches - 1) / batches;
}

template <IioDevice Mode>
bool SensorThread<Mode>::updateSamplingRate(bool isRunning) {
  // Returns false if the buffer must stay disabled, as the layout of the IIO buffer is unknown.
  int64_t usedHwSamplingPeriodNs = INT64_MAX;
  int64_t usedReportLatencyNs = INT64_MAX;
  size_t watermark = 1;
  std::array<std::function<void(int64_t)>, IDX_LENGTH> callbacks;
  std::array<bool, IDX_LENGTH> enabledCopy;

  {
    std::lock_guard<std::mutex> lock(mRunMutex);

    if (!mIsEnabled[ACCEL_IDX] && !mIsEnabled[GYRO_IDX]) {
      return !mScanUnconfirmed;
    }

    mSamplingRateChangeRequest.store(false);

    for (size_t idx = 0; idx < IDX_LENGTH; idx++) {
      if (mIsEnabled[idx]) {
        usedHwSamplingPeriodNs = std::min<int64_t>(usedHwSamplingPeriodNs, mSamplingPeriodNs[idx]);
        usedReportLatencyNs = std::min<int64_t>(usedReportLatencyNs, mReportLatencyNs[idx]);
      }
    }

    if (usedHwSamplingPeriodNs <= 0) {
      ALOGE("Invalid sampling period: %" PRId64, usedHwSamplingPeriodNs);
      return !mScanUnconfirmed;
    }

    watermark = std::max(
      size_t{1}, std::min(IIO_BUFFER_LENGTH / 2, static_cast<size_t>(usedReportLatencyNs / usedHwSamplingPeriodNs)));

    mWatermark = watermark;

    callbacks = mOdrCallback;
    enabledCopy = mIsEnabled;
  }

  if (isRunning) {
    WriteReadbackHandler(mIioDevice, "buffer0/enable", "0");
  }

  // Buffer only the enabled sensors. A disabled sensor keeps its last ODR, so leaving its scan
  // elements enabled lets the SMI330 driver reject the buffer when the ODRs differ, and would
  // buffer data nobody reads. With one sensor, the ODR is not bound to the other sensor and the
  // hardware FIFO stores only this sensor.
  const bool scanConfirmed = updateScanElements(enabledCopy);

  for (size_t idx = 0; idx < IDX_LENGTH; idx++) {
    if (enabledCopy[idx] && callbacks[idx]) {
      callbacks[idx](usedHwSamplingPeriodNs);
    }
  }

  if (mScanType == ScanType::HW_FIFO && watermark > kOpModeChangeWmLimit) {
    // The hardware FIFO interrupts after at most hwfifo_watermark_max samples, which follows the
    // scan elements set above. poll() reports data once the IIO buffer holds the watermark, so a
    // larger watermark can wait for more than one hardware batch, beyond the requested latency:
    // use equal batches that fit the hardware FIFO, whether or not the driver splits it itself.
    watermark = capToHwFifoWatermark(watermark);
    std::lock_guard<std::mutex> lock(mRunMutex);
    mWatermark = watermark;
  }

  {
    ALOGD("Setting watermark to %ld", watermark);
    WriteReadbackHandler(mIioDevice, "buffer0/watermark", std::to_string(watermark));
  }

  if (mScanType == ScanType::HW_FIFO) {
    if (watermark > kOpModeChangeWmLimit) {
      switchToHwFifoMode();
    } else {
      switchToDataReadyMode();
    }
  } else if (mScanType == ScanType::SW_TIMER) {
    const int64_t frequency = (1e9 + usedHwSamplingPeriodNs - 1) / usedHwSamplingPeriodNs;
    const std::string sysfsPath = "/sys/bus/iio/devices/trigger" + std::to_string(mTimerTriggerNum) + "/";

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6) << static_cast<double>(frequency);
    WriteReadbackHandler(sysfsPath, "sampling_frequency", oss.str());
  }

  if (!scanConfirmed) {
    // Frames of an unknown layout cannot be parsed: keep the buffer disabled until the next
    // sampling rate update writes the scan elements again.
    ALOGE("SensorThread[%d]: scan elements unknown, IIO buffer stays disabled", mDeviceNum);
    return false;
  }
  if (isRunning) {
    WriteReadbackHandler(mIioDevice, "buffer0/enable", "1");
  }
  return true;
}

template class bosch::sensors::SensorThread<IioDevice::ACC_AND_GYRO_COMBINED>;
template class bosch::sensors::SensorThread<IioDevice::ACC_AND_GYRO_SEPARATE>;
