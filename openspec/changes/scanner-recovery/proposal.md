## Why

On 2026-12-09, after the cable-out tests, the scanner was left in two states its user could not see or fix from the phone:

- **Error that the app cannot leave.** After a failed start the device stays in `error` until a new start. The app hid its start button in error and `recording.stop` was refused there, so the phone had no way back to idle.
- **The Mid-360S left sampling.** A recording stopped while the cable was out. Its "work mode idle" command got no answer and was never sent again. After the cable came back, the sensor sampled (spinning, warm, drawing power) with no recording running. Meanwhile the phone showed "idle": dLidar's state, not the sensor's. Between recordings dLidar did not look at the sensor at all.

The user asked for both: the app must recover from an error, and it must show the sensor's current state, with every change pushed to it.

## What Changes

- **`recording.stop` in error goes back to idle.** It answers `accepted: true` with the state seen, and `state: idle` follows. A start from error stays allowed.
- **The sensor is watched between recordings (service only).** dLidar keeps a connection to the sensor while no recording runs, so the sensor's own status keeps arriving:
  - it opens the connection at service start;
  - it retries every 15 s while that fails, naming the cause, e.g. no address on the sensor's network (cable out);
  - it reconnects when a sensor that reported its status stops reporting for 5 s.
- **A Mid-360S found sampling while no recording runs is set back to idle.** This applies after 3 consecutive checks about 1 s apart, with a journal warning. It covers a lost idle command and the sensor's power-up default.
- **New phone event `sensor`, and a `sensor` field in `status.get`:** `{connected, state, fault, warning, text, cause}`.
  - `state` is the sensor's own work state ("idle", "sampling", "error", …), null while unknown.
  - `cause` says why the sensor is not connected.
  - The event is sent on every change the user would see: connection, cause, state, fault or warning, or a new code. A temperature change alone does not send it.
  - During a recording the same reading comes from the existing once-a-second health check.
  - `hello` lists the event.
  - A backlogged client gets the latest status later, like the state. The mailbox never drops the latest status.
- No recording byte changes. Replays and the golden replay do not watch.

## Capabilities

### New Capabilities
- `sensor-state`: the sensor's connection and its own work state are known and pushed to the phone between and during recordings; a Mid-360S is kept idle while no recording runs.

### Modified Capabilities
- `device-control`: `recording.stop` (and any stop) in Error returns to Idle.

## Impact

- **Application layer:**
  - port `LidarSensor::Watch()`;
  - `SensorHealth::state`;
  - `SensorStatus` and `DeviceEvents::OnSensor`;
  - `HealthMonitor` publishes the status;
  - `ScannerController` gets `ClearError()` and the once-a-second idle watch;
  - `DeviceApi::Stop` in error.
- **Composition (`src/app`):** `DeferredSensor` gets a watch mode (`main.cpp` only).
- **Livox adapter:**
  - `LivoxHealthTracker`: state, and staleness after 5 s;
  - `LiveLivoxSource::Watch()` keeps the sensor idle;
  - a repeated open failure is printed once.
- **Phone adapter:** `Mailbox::Event::Sensor`, `PhoneServer` (event, `status.get`, held status), `protocol_codec` (`EncodeSensorEvent`, `SensorFields`).
- **Docs:** `docs/phone-protocol.md`, `docs/architecture.md`, `docs/manual.html`, `docs/livox_mid360s.md`, `CLAUDE.md`.
- **The app agent:** must use `recording.stop` to leave an error, and show the `sensor` event or field. How it shows them is its own decision.
