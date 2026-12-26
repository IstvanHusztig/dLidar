## 1. Stop clears an error

- [x] 1.1 `DeviceControl::ClearError()`, `ScannerController::ClearError()` (Idle only with no start pending and every accepted recording reported), `DeviceApi::Stop` in Error
- [x] 1.2 Tests (`test_device_api`: fake and controller scenario), docs (phone-protocol `recording.stop`, architecture, manual)

## 2. Sensor status in the core

- [x] 2.1 Port: `SensorHealth::state`, `LidarSensor::Watch()`, `SensorStatus`, `DeviceEvents::OnSensor` (EventHub, RecordedEvents forward it)
- [x] 2.2 `SensorStatusOf` / `SameSensorStatus`; `HealthMonitor::Check` publishes on change during a recording
- [x] 2.3 `ScannerController`: 1 s idle watch on the worker, publishes on change, keeps the last published
- [x] 2.4 Tests: `TestSensorStatusPublished` (record session), the controller's idle watch (`test_deferred_sensor`)

## 3. Watching the sensor

- [x] 3.1 `DeferredSensor` watch mode: open, 15 s retry with the cause, drop after 5 s silent once a sensor reported, health cleared after a failed start; `main.cpp` switches it on
- [x] 3.2 `LivoxHealthTracker`: state name, `Health()`/`WorkState()` empty after 5 s
- [x] 3.3 `LiveLivoxSource::Watch()`: idle after 3 checks of sampling/motor start-up while no recording runs; `Reason()` prints a repeated text once
- [x] 3.4 Tests: `test_deferred_sensor` (watch, retry, silence, L2), `test_livox_health` (`TestFreshness`)

## 4. Phone

- [x] 4.1 `Mailbox::Event::Sensor` (latest never dropped), `PhoneEvents::OnSensor`, `PhoneServer` (event, held latest, `status.get` `sensor`, `hello`)
- [x] 4.2 Codec: `EncodeSensorEvent`, `SensorFields`; tests (codec, server, mailbox overflow)
- [x] 4.3 Tell the app agent: `recording.stop` leaves an error; the `sensor` event and field

  **2026-12-26:** told on 2026-12-14.

## 5. Docs, checks, live

- [x] 5.1 Docs: phone-protocol (event, `status.get`, `hello`), architecture, manual, livox_mid360s, CLAUDE.md
- [x] 5.2 Build, ctest, golden replay against 7ae1bd2 (L2 and Mid-360S logs) byte-identical
- [x] 5.3 Architecture review, push

  **2026-12-26:** reviewed and pushed (`main`, 2026-12-14).

- [ ] 5.4 Live on the dev board: the service shows the sensor idle; cable out → not connected with a cause, back → connected; a sensor left sampling goes idle
