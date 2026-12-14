## Context

- The Pi 5 exposes its CPU temperature in two places:
  - `/sys/class/thermal/thermal_zone0` (type `cpu-thermal`, in m°C);
  - `/sys/class/hwmon/hwmonN` (name `cpu_thermal`).
- Its fan, the Active Cooler or a case fan on the fan header, appears as hwmon `pwmfan`:
  - `pwm1` is 0–255. The firmware steps it from the temperature: 0, 75, 125, 175, 250.
  - `fan1_input` is the speed in rpm.
- Measured on the dev board on 2026-12-14: 47.95 °C, `pwm1` 75 (29 %), 3180 rpm. Under load: 57.3 °C, 49 %, 5520 rpm.
- The hwmon numbers depend on the probe order.

## Goals / Non-Goals

**Goals**
- The app always has the Pi's temperature and fan, pushed on change.
- Clean layers: a port in the application, sysfs only in an adapter.

**Non-Goals**
- Warnings or thresholds. The app decides (user decision: how the app reacts is not dLidar's business).
- Throttling and undervoltage flags (`rpi_volt`). Possible later, as added fields.
- Writing these values into a recording's files.

## Decisions

1. **Port `SystemSensors::Read()` returns `SystemHealth`, with optional fields.** "Not offered" (no fan, another computer) is a normal case, not an error. The struct lives in the port header, which `device_events.h` includes, as with `SensorHealth`.
2. **Own thread, not the controller's worker.** The worker already watches the sensor once a second, but the computer's health has nothing to do with the device state machine (single responsibility). Recordings must also never wait on a sysfs read. So `SystemMonitor` keeps its own thread, with a condition variable for prompt stops and a 5 s period.
3. **Change rule (`SystemHealthChanged`, pure):**
   - publish the first reading;
   - publish when a field appears or goes;
   - publish when the temperature is 1 °C or more away from the value last published (measured against the published value, so a slow drift is still reported);
   - publish when the fan percent changes.
   - The rpm wobbles at a steady duty, so it never triggers alone, but it travels with every event.
   - `fan_stopped` (added 2026-12-14 at the app agent's request) is computed in `SystemMonitor`, not in the adapter. It is true when the fan is driven at 0 rpm in two readings in a row, so a spin-up reading never raises it. A flip publishes. Without it, a fan that stopped at a steady duty and temperature would never be reported, and a duty-change event read before the tach spun up would look like a stuck fan.
   - Result: a few events per minute at most, with the temperature changing about once a minute under load.
4. **Lookup by name on every read.** The adapter lists `thermal_zone*` and `hwmon*`, at most about 5 entries each, every 5 s. That is cheap, and it survives a fan driver loaded late. Temperatures are rounded to 0.1 °C. The percentage is `round(pwm·100/255)`.
5. **Phone: handled like `sensor`.**
   - `Mailbox::Event::System`; overflow never drops the latest one.
   - `PhoneServer` keeps `system_` for `status.get` and a per-client `held_system` for a backlogged client.
   - `hello` lists `system`.
   - Protocol 1 stays: new events and fields are allowed by the evolution rules.
6. **Started in `main.cpp`** after the phone link joins the hub, and stopped before the link shuts down. The console does not print the values (they change every minute). The replay tools do not run it.

## Risks / Trade-offs

- A Pi without a fan sends `fan_percent: null`. The app must accept nulls, which the protocol already documents.
- The `pwmfan` name and the `cpu-thermal` type are those of the Raspberry Pi OS kernel (6.12). A rename would leave the values empty, which the tests on this machine would show.
