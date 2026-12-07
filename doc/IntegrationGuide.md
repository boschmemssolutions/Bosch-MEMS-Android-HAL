# Bosch MEMS Android HAL – Integration Guide

Comprehensive step‑by‑step instructions to integrate Bosch MEMS sensor kernel drivers and the Bosch Sensors HAL into an Android platform build and verify runtime functionality.

---

## Table of Contents

1. [Prerequisites](#1-prerequisites)
2. [Obtain Source Trees](#2-obtain-source-trees)
3. [Kernel Integration](#3-kernel-integration)
4. [Device / Policy Configuration](#4-device--policy-configuration)
5. [Runtime Configuration & Properties](#5-runtime-configuration--properties)
6. [Platform (HAL) Integration](#6-platform-hal-integration)
7. [Verification & Usage](#7-verification--usage)
8. [Troubleshooting](#8-troubleshooting)

---

## 1. Prerequisites

### 1.1 Build Environment
* Ubuntu 22.04 (recommended) with Android build prereqs per [AOSP docs](https://source.android.com/setup/build/initializing)
* RAM ≥ 32 GB (>= 64 GB recommended), Disk ≥ 400 GB free
* Cross compiler toolchain (example: `aarch64-linux-gnu-`)
* Stable network connection for large repo sync

### 1.2 Hardware
* Target board (e.g., Raspberry Pi 4, other ARM64 dev board)
* Bosch sensors (SMI230 / SMI240 / SMI330) connected via SPI or I2C + GPIO interrupt lines
> ⚠️ **Warning**: SMI230 Data Sync mode is not supported.

### 1.3 Software
* Linux kernel common tree (example branch `common-android15-6.6`)
* Android platform tree (example tag `android-15.0.0_r32`)
* Bosch sensor Linux driver sources (Industrial I/O compliant)
* Bosch Android Sensor HAL sources (this repository)

---

## 2. Obtain Source Trees

Create two separate working directories: one for kernel, one for platform.

Kernel (example):
```bash
repo init -u https://android.googlesource.com/kernel/manifest -b common-android15-6.6
repo sync
```

Platform (example Raspberry Pi manifest layering):
```bash
repo init -u https://android.googlesource.com/platform/manifest -b android-15.0.0_r32 --depth=1
curl -o .repo/local_manifests/manifest_brcm_rpi.xml -L \
  https://raw.githubusercontent.com/raspberry-vanilla/android_local_manifest/android-15.0/manifest_brcm_rpi.xml --create-dirs
curl -o .repo/local_manifests/remove_projects.xml -L \
  https://raw.githubusercontent.com/raspberry-vanilla/android_local_manifest/android-15.0/remove_projects.xml
repo sync
```

---

## 3. Kernel Integration

### 3.1 Add Bosch Driver
1. Copy driver directory (e.g. `smi330`) into `drivers/iio/imu/`.
2. Edit `drivers/iio/imu/Kconfig` -> add: `source "drivers/iio/imu/smi330/Kconfig"`
3. Edit `drivers/iio/imu/Makefile` -> add: `obj-y += smi330/`

> ⚠️ **Driver version**: Use a Bosch IIO driver release that matches this HAL release. The HAL expects the driver to report acceleration in m/s² (`in_accel_scale`) and angular rate in rad/s (`in_anglvel_scale`), to timestamp samples with `CLOCK_BOOTTIME` (`current_timestamp_clock` reads `boottime`), and, for SMI330, to accept the sampling frequency in Hz with six decimal places (e.g. `12.500000`). An older driver leads to wrong sensor values and CTS timestamp failures.

### 3.2 Enable via Configuration
Load the standard kernel configuration for your hardware. Dependent on the HW, you can find the standard configuration under build.config.xxx. Example: for the Qualcomm db845c board, the standard configuration is db845c_gki_defconfig defined in build.config.db845c.

```bash
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- <board>_gki_defconfig
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- menuconfig
```
Enable:
```
Device Drivers  --->
  Industrial I/O support  --->
    Inertial measurement units  --->
      <*> Bosch SMIxxx driver
    Triggers - standalone  --->
      <*> High resolution timer trigger
```

> 📝 **Note**: The `High resolution timer trigger` (`CONFIG_IIO_HRTIMER_TRIGGER`) is required if you plan to use `sw_timer` scan type mode. This is mandatory for SMI240 and optional for SMI230/SMI330.

### 3.3 Device Tree (Examples)
SPI:
```dts
imu@0 {
    compatible = "bosch,smi330";
    reg = <0>;
    spi-max-frequency = <10000000>;
    interrupt-parent = <&gpio>;
    interrupts = <26 IRQ_TYPE_EDGE_RISING>, <20 IRQ_TYPE_EDGE_RISING>;
    interrupt-names = "INT1", "INT2";
};
```
I2C:
```dts
imu@68 {
    compatible = "bosch,smi330";
    reg = <0x68>;
    vddio-supply = <&vddio>;
    vdd-supply = <&vdd>;
    interrupt-parent = <&gpio>;
    interrupts = <26 IRQ_TYPE_EDGE_RISING>;
    interrupt-names = "INT1";
};
```
Adjust GPIO numbers, interrupt flags, and bus addresses for your hardware. Consult your board vendor if unsure.

### 3.4 Build Kernel
```bash
make -j$(nproc) ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- Image modules dtbs
```

### 3.5 Provide Kernel to Platform
Two options:
1. Export environment variable before platform build:
   ```bash
   export TARGET_PREBUILT_KERNEL="/absolute/path/to/arch/arm64/boot/Image"
   ```
2. Or replace the prebuilt referenced in `device/<vendor>/<device>/device.mk` with your new built kernel.

---

## 4. Device / Policy Configuration

### 4.1 SELinux File Contexts
Append to `$(ANDROID_ROOT)/device/<vendor>/<device>/sepolicy/file_contexts`:
```bash
# Bosch Sensor HAL (AIDL only)
/vendor/bin/hw/android\.hardware\.sensors@aidl-service\.bosch            u:object_r:hal_sensors_default_exec:s0
/vendor/bin/hw/android\.hardware\.sensors@aidl-service\.multihal\.bosch  u:object_r:hal_sensors_default_exec:s0

# Bosch Sensor Calibration Service (standalone oneshot binary)
/vendor/bin/hw/vendor\.bosch\.sensors\.calibrate                         u:object_r:bosch_sensor_calibrate_exec:s0
```

The calibration binary is not a binder service and needs no `service_contexts` entry.

### 4.2 SELinux Policy Rules
The Bosch properties get their own property type: on devices launching with Android P or later, AOSP forbids every domain except `init` and `vendor_init` to set `vendor_default_prop`, the default type of `persist.vendor.*` and `vendor.*`.

Append to `$(ANDROID_ROOT)/device/<vendor>/<device>/sepolicy/property.te`:
```te
# Configuration, bias and calibration lock of the Bosch sensors:
# persist.vendor.bosch.sensor.* and vendor.bosch.sensor.*
vendor_restricted_prop(vendor_bosch_sensor_prop)

# ctl.start/ctl.stop of the Bosch sensor HAL services (used by the calibration binary)
vendor_internal_prop(vendor_bosch_sensor_ctl_prop)
```

Append to `$(ANDROID_ROOT)/device/<vendor>/<device>/sepolicy/property_contexts`:
```plaintext
# Bosch sensors
persist.vendor.bosch.sensor.                     u:object_r:vendor_bosch_sensor_prop:s0
vendor.bosch.sensor.                             u:object_r:vendor_bosch_sensor_prop:s0
ctl.start$vendor.sensors-hal-aidl-bosch          u:object_r:vendor_bosch_sensor_ctl_prop:s0 exact string
ctl.stop$vendor.sensors-hal-aidl-bosch           u:object_r:vendor_bosch_sensor_ctl_prop:s0 exact string
ctl.start$vendor.sensors-hal-aidl-multihal-bosch u:object_r:vendor_bosch_sensor_ctl_prop:s0 exact string
ctl.stop$vendor.sensors-hal-aidl-multihal-bosch  u:object_r:vendor_bosch_sensor_ctl_prop:s0 exact string
```

Append to `$(ANDROID_ROOT)/device/<vendor>/<device>/sepolicy/hal_sensors.te`:
```te
# Allow hal_sensors_default to create IIO hrtimer triggers in configfs
allow hal_sensors_default configfs:dir { add_name create };
allow hal_sensors_default configfs:dir { write remove_name };
allow hal_sensors_default configfs:file { create write open read getattr setattr };

# Allow hal_sensors_default access to sysfs device iio
allow hal_sensors_default sysfs:dir { open read };
allow hal_sensors_default sysfs:file { open read write getattr };
allow hal_sensors_default iio_device:chr_file rw_file_perms;

# Read the sensor configuration and the calibration lock, persist the dynamic calibration bias
set_prop(hal_sensors_default, vendor_bosch_sensor_prop)

# Binder calls to the sensor service, e.g. on the ISensorsCallback passed to initialize()
binder_call(hal_sensors_server, hal_sensors_client)
```

Create `$(ANDROID_ROOT)/device/<vendor>/<device>/sepolicy/bosch_sensor_calibrate.te`:
```te
# Bosch sensor calibration (oneshot binary vendor.bosch.sensors.calibrate)
type bosch_sensor_calibrate, domain;
type bosch_sensor_calibrate_exec, exec_type, vendor_file_type, file_type;

init_daemon_domain(bosch_sensor_calibrate)

# Stop and restart the Bosch sensor HAL services
set_prop(bosch_sensor_calibrate, vendor_bosch_sensor_ctl_prop)

# Read the sample count, write the bias and the calibration lock
set_prop(bosch_sensor_calibrate, vendor_bosch_sensor_prop)

# Configure the IIO devices and read raw samples from sysfs
allow bosch_sensor_calibrate sysfs:dir { open read };
allow bosch_sensor_calibrate sysfs:file { open read write getattr };
```

These policy rules grant the sensor HAL the necessary permissions to:
- Create and manage IIO hrtimer triggers in configfs for timer-based sampling modes
- Read and write sysfs attributes for IIO sensor device configuration
- Read sensor data from the IIO character devices (`/dev/iio:deviceN`, labelled `iio_device` by AOSP)
- Read the `persist.vendor.bosch.sensor.*` configuration and write the bias of the dynamic calibration
- Call back into the sensor service

The calibration binary runs in its own domain and may only:
- Stop and restart the Bosch sensor HAL services via `ctl.stop`/`ctl.start`
- Configure the IIO devices and read raw samples from sysfs
- Read the sample count and write the bias and the lock `vendor.bosch.sensor.static_calibration.active`

The Multi-HAL proxy is labelled `hal_sensors_default_exec` as well (Section 4.1), so the same rules apply to it.

### 4.3 UEvent Rules (Permissions to IIO)
Append to `$(ANDROID_ROOT)/device/<vendor>/<device>/ramdisk/ueventd.rc`:
```plaintext
# Bosch IIO Sensor Permissions
/dev/iio:device*                                                  0666 system system
/sys/bus/iio/devices/iio:device* in_accel_en                      0666 system system
/sys/bus/iio/devices/iio:device* in_anglvel_en                    0666 system system
/sys/bus/iio/devices/iio:device* in_sampling_frequency            0666 system system
/sys/bus/iio/devices/iio:device* in_accel_sampling_frequency      0666 system system
/sys/bus/iio/devices/iio:device* in_anglvel_sampling_frequency    0666 system system
/sys/bus/iio/devices/iio:device* in_accel_scale                   0666 system system
/sys/bus/iio/devices/iio:device* in_anglvel_scale                 0666 system system
/sys/bus/iio/devices/iio:device* trigger/current_trigger          0666 system system
/sys/bus/iio/devices/trigger*    sampling_frequency               0666 system system

# Buffer controls
/sys/bus/iio/devices/iio:device* buffer0/enable                   0666 system system
/sys/bus/iio/devices/iio:device* buffer0/length                   0666 system system
/sys/bus/iio/devices/iio:device* buffer0/watermark                0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_accel_x_en            0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_accel_y_en            0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_accel_z_en            0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_anglvel_x_en          0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_anglvel_y_en          0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_anglvel_z_en          0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_timestamp_en          0666 system system
/sys/bus/iio/devices/iio:device* buffer0/in_temp_en               0666 system system
```

The HAL buffers only the accelerometer, gyroscope and timestamp scan elements. Before it enables the buffer, it disables any other scan element that is enabled, e.g. the temperature of SMI230 and SMI240 left on by another tool; such an element would change the frame layout. If one cannot be disabled, the HAL keeps the buffer disabled and logs `cannot disable scan element`.

### 4.4 Init Script
Append to `$(ANDROID_ROOT)/device/<vendor>/<device>/ramdisk/init.rc`:
```plaintext
on post-fs
    # Change ownership so the Sensor HAL group (usually 'system') can write
    chown system system /config/iio/triggers/hrtimer
    chmod 0775 /config/iio/triggers/hrtimer
```

### 4.5 Calibration Service Init RC
The calibration service ships with its own init script (`vendor.bosch.sensors.calibrate.rc`) installed automatically alongside the binary. Verify it is present after build:
```bash
adb shell ls /vendor/etc/init/ | grep calibrate
```

Expected content (for reference):
```plaintext
service vendor.bosch.sensors.calibrate /vendor/bin/hw/vendor.bosch.sensors.calibrate
    class vendor
    user system
    group system
    disabled
    oneshot
```

The `disabled` + `oneshot` flags ensure the service only runs when explicitly triggered via `ctl.start vendor.bosch.sensors.calibrate` (see Section 7.1).

---

## 5. Runtime Configuration & Properties

Extend the system properties in one of two ways:

1. Add them to `PRODUCT_VENDOR_PROPERTIES` in `$(ANDROID_ROOT)/device/<my device>/device.mk` (`key=value` without spaces around `=`), for example:
   ```makefile
   PRODUCT_VENDOR_PROPERTIES += \
       persist.vendor.bosch.sensor.smi330.rotation_matrix.config=1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0 \
       persist.vendor.bosch.sensor.smi330.location_vector.config=0.0,0.0,0.0 \
       persist.vendor.bosch.sensor.smi330.scan_type.config=drdy \
       persist.vendor.bosch.sensor.smi330.acc_range.config=8 \
       persist.vendor.bosch.sensor.smi330.gyro_range.config=250
   ```
2. Alternatively use the property file `sensors/bosch_sensors.prop` of this repository, which contains the defaults listed below. Open `$(ANDROID_ROOT)/device/<my device>/device.mk` and add:
   ```makefile
   TARGET_VENDOR_PROP += $(YOUR_PATH_TO)/bosch_sensors.prop
   ```

Available properties with example values (format of `bosch_sensors.prop`):
```properties
# SMI230
persist.vendor.bosch.sensor.smi230.rotation_matrix.config = 1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0
persist.vendor.bosch.sensor.smi230.location_vector.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi230.scan_type.config = drdy
persist.vendor.bosch.sensor.smi230.acc_range.config = 4
persist.vendor.bosch.sensor.smi230.gyro_range.config = 250

# SMI240
persist.vendor.bosch.sensor.smi240.rotation_matrix.config = 1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0
persist.vendor.bosch.sensor.smi240.location_vector.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi240.scan_type.config = sw_timer

# SMI330
persist.vendor.bosch.sensor.smi330.rotation_matrix.config = 1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0
persist.vendor.bosch.sensor.smi330.location_vector.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi330.scan_type.config = drdy
persist.vendor.bosch.sensor.smi330.acc_range.config = 8
persist.vendor.bosch.sensor.smi330.gyro_range.config = 250

# Calibration bias defaults (all sensors, updated automatically by calibration service)
persist.vendor.bosch.sensor.smi230.acc_bias.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi230.gyro_bias.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi240.acc_bias.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi240.gyro_bias.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi330.acc_bias.config = 0.0,0.0,0.0
persist.vendor.bosch.sensor.smi330.gyro_bias.config = 0.0,0.0,0.0

# Number of samples collected per sensor during calibration (default: 30)
persist.vendor.bosch.sensor.smi230.calibration_samples.config = 30
persist.vendor.bosch.sensor.smi240.calibration_samples.config = 30
persist.vendor.bosch.sensor.smi330.calibration_samples.config = 30

# Dynamic calibration: track slow bias drift while driving (default: off)
persist.vendor.bosch.sensor.smi230.dynamic_calibration.config = off
persist.vendor.bosch.sensor.smi240.dynamic_calibration.config = off
persist.vendor.bosch.sensor.smi330.dynamic_calibration.config = off
```

> 📝 **Note**: SMI240 does not support configurable range properties as its measurement ranges are hardware-dependent.

> ⚠️ **Warning**: Changing the scan type requires a power cycle for the sensor to work correctly.

**Property Descriptions:**
- `rotation_matrix.config`: 3x3 rotation matrix to align sensor coordinate system with device
- `location_vector.config`: X,Y,Z position vector relative to device center
- `scan_type.config`: Data acquisition method 
  - `drdy` - Data ready interrupt mode (supported by SMI230, SMI330)
  - `hw_fifo` - Hardware FIFO buffer mode (supported by SMI230, SMI330)
  - `sw_timer` - Software timer polling mode (supported by all sensors)
- `acc_range.config`: Accelerometer measurement range in g-force
  - **SMI230/SMI330**: Valid values are `2`, `4`, `8`, `16` (±2g, ±4g, ±8g, ±16g)
  - **SMI240**: Not configurable (hardware dependent, fixed at ±16g)
- `gyro_range.config`: Gyroscope measurement range in degrees per second
  - **SMI230/SMI330**: Valid values are `125`, `250`, `500`, `1000`, `2000` (±125°/s, ±250°/s, ±500°/s, ±1000°/s, ±2000°/s)
  - **SMI240**: Not configurable (hardware dependent, fixed at ±300°/s)
- `acc_bias.config`: Accelerometer bias offset (X,Y,Z in m/s²). Automatically updated by the calibration service, but can be set manually.
- `gyro_bias.config`: Gyroscope bias offset (X,Y,Z in rad/s). Automatically updated by the calibration service, but can be set manually.
- `calibration_samples.config`: Number of sysfs samples collected per sensor during calibration (default: `30`, minimum: `2`). Higher values yield a more accurate bias estimate at the cost of longer calibration time (each sample is spaced by one ODR period).
- `dynamic_calibration.config`: Enable (`on`) / disable (`off`) dynamic calibration (default: `off`; a missing property also means off). When enabled, an in-memory Kalman-filter estimator tracks slow bias drift (e.g. temperature) while driving. It shares the unified `*_bias.config` bias: seeded from the persisted value at startup, fed raw samples so it learns the **absolute** bias, applied at runtime (no restart needed) and persisted (throttled) so a converged estimate survives reboots. A change takes effect on the next HAL start.

---

## 6. Platform (HAL) Integration

### 6.1 Copy HAL Sources
Create folder:
```
$(ANDROID_ROOT)/hardware/bosch/sensors
```
Copy the Bosch HAL source contents there (core, hwctl, sensors, multihal, aidl, calibration directories etc.).

### 6.2 Choose HAL Variant (device.mk)
Add exactly one of the following blocks depending on your needs:
```makefile
# AIDL Single-HAL
PRODUCT_PACKAGES += android.hardware.sensors@aidl-service.bosch
PRODUCT_PACKAGES += vendor.bosch.sensors.calibrate

# AIDL Multi-HAL
PRODUCT_PACKAGES += android.hardware.sensors@aidl-service.multihal.bosch
PRODUCT_PACKAGES += vendor.bosch.sensors.calibrate
PRODUCT_COPY_FILES += \
  hardware/bosch/sensors/multihal/common/hals.conf:$(TARGET_COPY_OUT_VENDOR)/etc/sensors/hals.conf
```

> **Note**: This HAL implementation is designed for Android 13 and Android 15 and only supports AIDL interfaces.

### 6.3 Build 
```bash
source build/envsetup.sh
lunch <your-lunch-target>

# Build images containing the HAL service
make bootimage systemimage vendorimage
```

Check binary output (example path for rpi4):
```
out/target/product/rpi4/vendor/bin/hw/
```
Expect: `android.hardware.sensors@aidl-service.bosch` or `android.hardware.sensors@aidl-service.multihal.bosch`

---

## 7. Verification & Usage

After boot, verify:
```bash
adb shell service list | grep -i sensor
adb shell getprop | grep -i bosch
adb shell ls /sys/bus/iio/devices/
adb logcat -d | grep -i bosch
```

Typical log snippet indicates registration:
```
AddSensor[0] SMI330 BOSCH Accelerometer Sensor
```

List sensors via framework:
```bash
adb shell dumpsys sensorservice | grep -i bosch -A3
```

### 7.1 Calibration Service

The calibration service is a standalone oneshot binary (`vendor.bosch.sensors.calibrate`) that:
1. Sets a transient lock `vendor.bosch.sensor.static_calibration.active=1` so the running HAL suspends dynamic calibration
2. Stops the running Bosch sensor HAL service and waits for it to reach the `stopped` state: `vendor.sensors-hal-aidl-bosch` for the AIDL HAL, `vendor.sensors-hal-aidl-multihal-bosch` for the AIDL Multi-HAL (stopping the Multi-HAL also pauses the other sub-HALs it hosts)
3. Reads directly from IIO sysfs (disables buffer, enables sensor channels)
4. Collects 30 samples per sensor (configurable via property)
5. Computes bias: mean of samples, with gravity removed from the dominant accelerometer axis
6. Persists bias to `persist.vendor.bosch.sensor.<id>.*_bias.config` (the same property the dynamic estimator uses; last writer wins)
7. Clears the lock and restarts the HAL service it stopped — which seeds the new bias into the dynamic estimator and applies it from the first sample

**Trigger calibration:**
```bash
adb shell setprop ctl.start vendor.bosch.sensors.calibrate
```

**Watch progress:**
```bash
adb logcat | grep vendor.bosch.sensors.calibrate
```

**Check computed bias values after completion:**
```bash
adb shell getprop persist.vendor.bosch.sensor.smi330.acc_bias.config
adb shell getprop persist.vendor.bosch.sensor.smi330.gyro_bias.config
```

**Configure number of samples (optional, default 30):**
```bash
adb shell setprop persist.vendor.bosch.sensor.smi330.calibration_samples.config 50
```

**Set bias manually (without running calibration):**
```bash
adb shell setprop persist.vendor.bosch.sensor.smi330.acc_bias.config "0.1,0.05,0.0"
```

> 📝 **Note**: The sensor must be stationary during calibration. For accelerometers, gravity (9.80665 m/s²) is automatically subtracted from the dominant axis. Bias values survive reboots via `persist.*` properties. The service is declared `disabled` + `oneshot` in its RC file — it runs once and stops automatically (~3 seconds total).

---

## 8. Troubleshooting

| Symptom | Likely Cause | Fix |
|---------|--------------|-----|
| HAL binary missing under `vendor/bin/hw` | Not included in `PRODUCT_PACKAGES` or build failed | Re-check `device.mk`, rebuild modules/images |
| `service list` shows no sensor service | SELinux denial or binary crash | Inspect `logcat` for `avc: denied`; confirm file_contexts entries |
| Permission denied reading `/sys/bus/iio/...` | Missing `ueventd.rc` rules | Add rules and rebuild ramdisk / vendor |
| No IIO devices appear | Driver not loaded or DT wrong | Validate kernel config, dmesg for probe errors, verify DT addresses |
| Wrong / zero sensor values | Incorrect rotation matrix or range | Adjust properties, reboot (or setprop + restart service if supported) |
| Sensor fails with scan type error | Kernel mode incompatible with HAL scan type | SMI240 requires `sw_timer`, check kernel driver operating mode matches scan type |
| No sensor data in `hw_fifo` or `drdy` mode | Missing interrupt configuration | Verify device tree interrupt lines, check kernel driver compiled with interrupt support |
| Calibration binary not found | Not included in `PRODUCT_PACKAGES` | Add `vendor.bosch.sensors.calibrate` to `PRODUCT_PACKAGES` (Section 6.2); rebuild vendor image |
| Calibration produces zero bias | Sensor not powered on or IIO buffer not released | Check logcat; verify `buffer0/enable` ueventd rule (Section 4.3) |
| Calibration service stuck / long wait | Sensor not stationary or ODR not readable | Ensure sensor is at rest; check `in_accel_sampling_frequency` sysfs attribute |

Quick SELinux check:
```bash
adb logcat | grep -i "avc: denied" | grep sensors
```

---

## Notes
* This HAL implementation is designed specifically for Android 13 and Android 15 and only supports AIDL interfaces.
* Re-run full images after SELinux or uevent permission changes; incremental pushes may miss ramdisk updates.
* Scan type `hw_fifo` provides the best power efficiency through hardware batching.
* Scan type `drdy` provides the lowest latency for real-time applications.
* SMI240 does not support hardware interrupts and must use `sw_timer` mode.

---

