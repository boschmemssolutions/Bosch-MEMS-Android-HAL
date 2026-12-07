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

#define LOG_TAG "vendor.bosch.sensors.calibrate"

#include <android-base/properties.h>
#include <dirent.h>
#include <log/log.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

static std::string driverToPropertyId(const std::string& driver) {
  if (driver.find("smi230") != std::string::npos) return "smi230";
  if (driver.find("smi240") != std::string::npos) return "smi240";
  if (driver.find("smi330") != std::string::npos) return "smi330";
  return "";
}

// Standard gravity in m/s^2. The Bosch IIO drivers report in_accel_scale in m/s^2 per LSB (IIO ABI),
// so the accelerometer samples read below are in m/s^2, as are the biases the HAL applies.
static constexpr float kStandardGravity = 9.80665f;

struct PowerConfig {
  std::string accelEnable;  // value to write to in_accel_en
  std::string gyroEnable;   // value to write to in_anglvel_en
};

static PowerConfig getPowerConfig(const std::string& propId) {
  if (propId == "smi330") return {"1", "7"};
  if (propId == "smi230") return {"1", "1"};
  return {"", ""};
}

struct IioDevice {
  std::string path;
  std::string driverName;
  std::string propId;  // smi230, smi240, smi330
  bool hasAccel = false;
  bool hasGyro = false;
};

// Read a string from a sysfs file
static std::string readSysfs(const std::string& path) {
  std::ifstream f(path);
  std::string val;
  if (f.is_open()) std::getline(f, val);
  return val;
}

static float readSysfsFloat(const std::string& path) {
  std::string val = readSysfs(path);
  if (val.empty()) return 0.0f;
  return std::strtof(val.c_str(), nullptr);
}

// Write a string to a sysfs file
static bool writeSysfs(const std::string& path, const std::string& value) {
  std::ofstream f(path);
  if (!f.is_open()) {
    ALOGE("Failed to open %s for writing", path.c_str());
    return false;
  }
  f << value;
  f.close();
  ALOGI("Wrote '%s' to %s", value.c_str(), path.c_str());
  return true;
}

// Disable IIO buffer (unlocks sysfs raw attributes) and enable sensor channels for calibration reads
static void enableIioForCalibration(const IioDevice& dev) {
  writeSysfs(dev.path + "/buffer0/enable", "0");
  usleep(50000);

  PowerConfig cfg = getPowerConfig(dev.propId);

  if (dev.hasAccel && !cfg.accelEnable.empty()) {
    writeSysfs(dev.path + "/in_accel_en", cfg.accelEnable);
  }
  if (dev.hasGyro && !cfg.gyroEnable.empty()) {
    writeSysfs(dev.path + "/in_anglvel_en", cfg.gyroEnable);
  }

  usleep(100000);
}

static std::vector<IioDevice> discoverIioDevices() {
  std::vector<IioDevice> devices;
  const std::string iioBase = "/sys/bus/iio/devices/";

  DIR* dir = opendir(iioBase.c_str());
  if (!dir) {
    ALOGE("Cannot open %s", iioBase.c_str());
    return devices;
  }

  struct dirent* entry;
  while ((entry = readdir(dir)) != nullptr) {
    std::string name = entry->d_name;
    if (name.find("iio:device") == std::string::npos) continue;

    IioDevice dev;
    dev.path = iioBase + name;
    dev.driverName = readSysfs(dev.path + "/name");
    dev.propId = driverToPropertyId(dev.driverName);

    if (dev.propId.empty()) continue;

    dev.hasAccel = std::ifstream(dev.path + "/in_accel_x_raw").good();
    dev.hasGyro = std::ifstream(dev.path + "/in_anglvel_x_raw").good();

    ALOGI("Found IIO device: %s driver=%s accel=%d gyro=%d", dev.path.c_str(), dev.driverName.c_str(), dev.hasAccel,
          dev.hasGyro);
    devices.push_back(dev);
  }
  closedir(dir);
  return devices;
}

static std::array<float, 3> readAccelRaw(const std::string& devicePath) {
  float x = readSysfsFloat(devicePath + "/in_accel_x_raw");
  float y = readSysfsFloat(devicePath + "/in_accel_y_raw");
  float z = readSysfsFloat(devicePath + "/in_accel_z_raw");

  float scale = readSysfsFloat(devicePath + "/in_accel_scale");
  if (scale == 0.0f) scale = 1.0f;

  return {x * scale, y * scale, z * scale};
}

static std::array<float, 3> readGyroRaw(const std::string& devicePath) {
  float x = readSysfsFloat(devicePath + "/in_anglvel_x_raw");
  float y = readSysfsFloat(devicePath + "/in_anglvel_y_raw");
  float z = readSysfsFloat(devicePath + "/in_anglvel_z_raw");

  float scale = readSysfsFloat(devicePath + "/in_anglvel_scale");
  if (scale == 0.0f) scale = 1.0f;

  return {x * scale, y * scale, z * scale};
}

static int odrPollIntervalMs(const std::string& devicePath, bool isAccel) {
  const std::string freqPath =
    isAccel ? devicePath + "/in_accel_sampling_frequency" : devicePath + "/in_anglvel_sampling_frequency";
  float freq = readSysfsFloat(freqPath);
  if (freq <= 0.0f) return 20;  // fallback: assume 50 Hz
  return static_cast<int>(1000.0f / freq) + 1;
}

// Collect N samples and compute mean
static std::array<float, 3> collectAndComputeBias(const std::string& devicePath, bool isAccel, int numSamples) {
  const int pollIntervalMs = odrPollIntervalMs(devicePath, isAccel);
  ALOGI("Poll interval for %s %s: %d ms", devicePath.c_str(), isAccel ? "accel" : "gyro", pollIntervalMs);

  std::array<double, 3> sum = {0.0, 0.0, 0.0};
  int collected = 0;

  for (int i = 0; i < numSamples; ++i) {
    auto sample = isAccel ? readAccelRaw(devicePath) : readGyroRaw(devicePath);
    sum[0] += sample[0];
    sum[1] += sample[1];
    sum[2] += sample[2];
    collected++;
    std::this_thread::sleep_for(std::chrono::milliseconds(pollIntervalMs));
  }

  if (collected == 0) return {0.0f, 0.0f, 0.0f};

  float n = static_cast<float>(collected);

  std::array<float, 3> bias;
  bias[0] = static_cast<float>(sum[0] / n);
  bias[1] = static_cast<float>(sum[1] / n);
  bias[2] = static_cast<float>(sum[2] / n);

  if (isAccel) {
    int gravAxis = 0;
    float maxVal = std::fabs(bias[0]);
    for (int i = 1; i < 3; ++i) {
      if (std::fabs(bias[i]) > maxVal) {
        maxVal = std::fabs(bias[i]);
        gravAxis = i;
      }
    }
    // The sensor rests with one axis along gravity: remove 1 g (in m/s^2) from that axis.
    const float gravSign = (bias[gravAxis] > 0) ? 1.0f : -1.0f;
    bias[gravAxis] -= gravSign * kStandardGravity;
  }

  return bias;
}

// Persist bias to Android property
static void persistBias(const std::string& propName, const std::array<float, 3>& bias) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6) << bias[0] << "," << bias[1] << "," << bias[2];
  android::base::SetProperty(propName, oss.str());
  ALOGI("Persisted bias to %s: %s", propName.c_str(), oss.str().c_str());
}

// Transient flag telling the running HAL to suspend dynamic calibration while we sample, so the
// static and dynamic calibrators never write the shared *_bias.config property at the same time.
static constexpr char kStaticCalibActiveProp[] = "vendor.bosch.sensor.static_calibration.active";

// Init services of the Bosch sensor HAL variants: the standalone AIDL HAL and the AIDL Multi-HAL
// proxy that hosts the Bosch sub-HAL. A product ships one of them; both are handled so that the
// calibration works with either.
static const std::array<std::string, 2> kHalServices = {
  "vendor.sensors-hal-aidl-bosch",
  "vendor.sensors-hal-aidl-multihal-bosch",
};

static std::string halServiceState(const std::string& service) {
  return android::base::GetProperty("init.svc." + service, "");
}

// Wait until the sensor HAL init service reaches the requested state ("stopped"/"running"), so we
// never sample the IIO device while the HAL's polling thread and dynamic calibrator are still live.
// Bounded by a timeout so a stuck service cannot hang calibration forever.
static void waitForHalState(const std::string& service, const std::string& desiredState, int timeoutMs) {
  const int stepMs = 50;
  for (int waited = 0; waited < timeoutMs; waited += stepMs) {
    if (halServiceState(service) == desiredState) {
      ALOGI("Sensor HAL %s reached state '%s' after %d ms", service.c_str(), desiredState.c_str(), waited);
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(stepMs));
  }
  ALOGW("Timed out (%d ms) waiting for sensor HAL %s state '%s'", timeoutMs, service.c_str(), desiredState.c_str());
}

// Stop every Bosch sensor HAL service that is defined and not stopped, and return the stopped ones
// so that exactly these are restarted afterwards. An undefined service has no init.svc property.
// Stopping the Multi-HAL proxy also pauses the other sub-HALs it hosts for the calibration time.
static std::vector<std::string> stopSensorHals() {
  std::vector<std::string> stopped;
  for (const auto& service : kHalServices) {
    const std::string state = halServiceState(service);
    if (state.empty() || state == "stopped") continue;
    ALOGI("Stopping sensor HAL %s (state '%s')", service.c_str(), state.c_str());
    android::base::SetProperty("ctl.stop", service);
    stopped.push_back(service);
  }
  for (const auto& service : stopped) {
    waitForHalState(service, "stopped", 5000);
  }
  if (stopped.empty()) ALOGW("No running Bosch sensor HAL service found");
  return stopped;
}

static void startSensorHals(const std::vector<std::string>& services) {
  for (const auto& service : services) {
    ALOGI("Restarting sensor HAL %s", service.c_str());
    android::base::SetProperty("ctl.start", service);
  }
}

int main() {
  ALOGI(" Bosch Sensor Calibration Service starting ");

  // Claim the calibration lock BEFORE stopping the HAL: if the stop request has not fully taken
  // effect yet, the still-running dynamic calibrator observes this flag and stops touching the
  // shared bias property, guaranteeing the two calibrators never run concurrently.
  android::base::SetProperty(kStaticCalibActiveProp, "1");

  const std::vector<std::string> stoppedHals = stopSensorHals();

  auto devices = discoverIioDevices();
  if (devices.empty()) {
    ALOGE("No Bosch IIO devices found!");
    android::base::SetProperty(kStaticCalibActiveProp, "0");
    startSensorHals(stoppedHals);
    return EXIT_FAILURE;
  }

  for (auto& dev : devices) {
    const std::string base = "persist.vendor.bosch.sensor." + dev.propId + ".";

    // Read sample count from property
    const std::string samplesStr = android::base::GetProperty(base + "calibration_samples.config", "30");
    int numSamples = std::atoi(samplesStr.c_str());
    if (numSamples < 2) numSamples = 30;

    ALOGI("Calibrating device %s (%s) with %d samples", dev.driverName.c_str(), dev.propId.c_str(), numSamples);

    enableIioForCalibration(dev);

    if (dev.hasAccel) {
      ALOGI("Collecting %d accelerometer samples from %s", numSamples, dev.path.c_str());
      auto bias = collectAndComputeBias(dev.path, true, numSamples);
      persistBias(base + "acc_bias.config", bias);
      ALOGI("Accelerometer bias: [%.6f, %.6f, %.6f]", bias[0], bias[1], bias[2]);
    }

    if (dev.hasGyro) {
      ALOGI("Collecting %d gyroscope samples from %s", numSamples, dev.path.c_str());
      auto bias = collectAndComputeBias(dev.path, false, numSamples);
      persistBias(base + "gyro_bias.config", bias);
      ALOGI("Gyroscope bias: [%.6f, %.6f, %.6f]", bias[0], bias[1], bias[2]);
    }
  }

  // Release the calibration lock before the HAL restarts. The HAL re-reads the freshly written
  // *_bias.config at startup and seeds the dynamic calibrator from it, so dynamic calibration
  // resumes from the new static baseline.
  android::base::SetProperty(kStaticCalibActiveProp, "0");
  startSensorHals(stoppedHals);

  ALOGI("Calibration complete");
  return EXIT_SUCCESS;
}
