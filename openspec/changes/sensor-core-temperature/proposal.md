## Why

The app agent asked on 2026-12-14. The app's Scanner box shows only the sensor's core temperature (the user's choice). Today the app reads that number out of the `sensor` event's `text` ("… core 38.10 C …") with a regular expression, which breaks if the wording changes. The `sensor` event is also not sent when only the temperature changes, so the shown value goes stale.

## What Changes

- `SensorHealth` gains `core_temp_c`, the sensor's own core temperature in °C. It is empty when the sensor does not report one. The Mid-360S fills it from its status push (`core_temp`, 0.01 °C); the L2 reports none.
- The phone's `sensor` event and the `sensor` field of `status.get` carry `core_temp_c`: a number, or `null`.
- A move of the core temperature by 1 °C or more from the value last published counts as a change the user sees, so it sends the `sensor` event, like the `system` event's rule. Smaller moves do not.
- No recording byte changes. The text of the event, the warnings and the journal lines stay as they are.

## Capabilities

### New Capabilities
<!-- none -->

### Modified Capabilities
- `sensor-state` (from `scanner-recovery`): the core temperature as a number, published on a 1 °C move.

## Impact

- **Code:**
  - `src/application/ports/lidar_sensor.h` (`SensorHealth::core_temp_c`);
  - `src/application/capture/health_monitor.h` (`SameSensorStatus`), which also serves the controller's idle watch;
  - `src/adapters/livox_mid360s/livox_health.cpp`;
  - `src/adapters/phone/protocol_codec.cpp`.
- **Tests:** `record_session`, `livox_health`, `protocol_codec`.
- **Docs:** `docs/phone-protocol.md`, architecture, CLAUDE.md.
