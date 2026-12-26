## Why

The scanner is a Raspberry Pi 5 in a handheld housing, used in caves and outdoors. The user asked (2026-12-14) that dLidar measure the Pi's temperature and its fan speed as a percentage, and send both to the mobile app, so the surveyor can see when the computer gets hot or its fan stops.

## What Changes

- **A new port, `SystemSensors`.** Its `Read()` returns a `SystemHealth`, with each value empty when the computer does not offer it:
  - `cpu_temp_c`: the CPU temperature in °C;
  - `fan_percent`: the fan's PWM duty, 0–100;
  - `fan_rpm`: the fan's tachometer reading.
- **A new adapter, `src/adapters/system/` (`SysfsSystemSensors`).** It reads the Pi 5's sysfs, and looks each device up by name on every read, because the numbers change between boots:
  - the CPU temperature from thermal zone `cpu-thermal`, or else from hwmon `cpu_thermal`;
  - the fan from hwmon `pwmfan`: `pwm1` (0–255) as a percentage, and `fan1_input` in rpm.
- **`SystemMonitor` (application) and a new event, `DeviceEvents::OnSystem(SystemHealth)`.**
  - The monitor reads every 5 s on its own thread, whether or not a recording runs.
  - It publishes the first reading, then each change a user would see: 1 °C or more from the value last published, another fan duty, or a value appearing or going. The rpm alone never triggers a publish.
- **Phone protocol:**
  - a new event `system`, with `{cpu_temp_c, fan_percent, fan_rpm}` (each `null` when not offered);
  - a new `status.get` field `system` (`null` before the first reading);
  - `hello` lists `system`;
  - the mailbox and a backlogged client keep the latest one, as with `sensor`.
- It is no warning, and no threshold is applied. How to show a hot Pi is the app's business.
- No recording byte changes. Nothing is written to the scan's files.

## Capabilities

### New Capabilities
- `system-health`: the scanner computer's temperature and fan are read and pushed to the phone.

### Modified Capabilities
<!-- none: the phone protocol additions are listed under system-health -->

## Impact

- **Code:**
  - `src/application/ports/system_sensors.h`, `device_events.h` (`OnSystem`);
  - `src/application/device/system_monitor.h`, `event_hub.h`;
  - `src/application/capture/recorded_events.h` (forwards it);
  - `src/adapters/system/`;
  - the phone adapter (`mailbox.h`, `phone_server.*`, `protocol_codec.*`);
  - `main.cpp`;
  - CMake (`dlidar_system`).
- **Tests:** `system_monitor`, `sysfs_system_sensors`, `protocol_codec`, `phone_server`.
- **Docs:** `docs/phone-protocol.md`, the manual, architecture, CLAUDE.md.
- **App:** the app agent is told about the new event and field.
