## 1. Port and core

- [x] 1.1 `src/application/ports/lidar_sensor.h`: add `SensorHealth` (`fault`, `text`, `generation`) and `virtual std::optional<SensorHealth> Health()` (default none, cached, non-blocking)
- [x] 1.2 `src/application/ports/device_events.h`: add `WarningKind::SensorFault` last (`"sensor_fault"`, level Error, `KeepWarning` true), and move `WarningKindFromName`'s loop bound to it
- [x] 1.3 `src/application/capture/health_monitor.h`: `Check` (at most 1/s of steady-clock time, one warning per new `generation` with `fault`) and `FaultText`
- [x] 1.4 `RecordSession`:
  - on a failed `Prepare`, raise `SensorFault` first, then `SensorFailed` with the fault appended;
  - in `Capture`, call `HealthMonitor::Check` once per `Poll()`;
  - append the fault to the `SensorSilent` text
- [x] 1.5 `src/app/deferred_sensor.h`: forward `Health()`; keep the last reading across the reset after a failed `Prepare`; clear it at the next `Prepare`
- [x] 1.6 Tests (`tests/application/`, `FakeSensor` with a settable health):
  - fault before the start → `sensor_fault` then `sensor_failed` with the text, no files;
  - a new fault during a recording → one warning, an `eventsNNNN.tsv` row (level error) and a summary entry; the recording goes on;
  - the same generation repeated → no second warning;
  - silence after a fault → the text ends with the fault;
  - no health → output identical to today;
  - `DeferredSensor` keeps the reading after a failed `Prepare`

## 2. Mid-360S adapter

- [x] 2.1 `src/adapters/livox_mid360s/livox_health.{h,cpp}` (no SDK include): `LivoxStatus`, `ParseStatusJson`, `ParseInternalInfo`, `DescribeStatus`, `LivoxHealthTracker` (journal line on a change of state or codes, prefix by highest level, `generation` on a new error/fatal code or the error state)
- [x] 2.2 The HMS table from Livox's Mid-360 HMS page (livox-wiki-en `hms_code_mid360`), source URL in a comment; at least 0x0116, 0x0210–0x0219 (error and fatal remedies), 0x0401; work state names per the Mid-360 protocol
- [x] 2.3 `LivoxPacketSource::Health()` (default none); `LivoxMid360sSensor::Health()` forwards to it
- [x] 2.4 `live_livox_source.cpp`:
  - `SetLivoxLidarInfoCallback(&OnStatus, this)` → tracker, with one journal line per change;
  - `Health()`;
  - in `Prepare`'s failures after the device was found, one `QueryLivoxLidarInternalInfo` (2 s) when no status has arrived
- [x] 2.5 Tests (`tests/adapters/livox_mid360s/test_livox_health.cpp`):
  - the pinned SDK's exact JSON text for the 2026-12-09 status (state 4, the four codes) → state, codes, the `ERROR:` line naming 0x0116 and its remedy, `fault`, generation 1;
  - the same status again → no line, same generation;
  - the idle status with only 0x04010002 → a `WARNING:` line, no fault;
  - the fault cleared → a line without a prefix;
  - unknown ID → "not in Livox's table";
  - a malformed or cut JSON, a wrong array length → ignored;
  - an internal-info key-value list → the same status
- [x] 2.6 `tools/check_architecture.py` still passes; `live_livox_source.cpp` stays the only Livox SDK API user

## 3. Docs

- [x] 3.1 `docs/phone-protocol.md`: the warning kind `sensor_fault` (level error, never dropped), with an example text
- [x] 3.2 `docs/recording-format.md`: `sensor_fault` in the events kinds (format 6 unchanged)
- [x] 3.3 `docs/livox_mid360s.md`: the status message (keys, units, work states), the HMS layout and table, and troubleshooting (the 2026-12-09 battery case)
- [x] 3.4 `docs/architecture.md`, `docs/manual.html`, `CLAUDE.md`: the health reading, `HealthMonitor`, and the Livox status callback

## 4. Verification

- [x] 4.1 `cmake --build build` and `ctest --test-dir build --output-on-failure` all pass
- [x] 4.2 `tools/golden_replay.sh` against the base commit: every file identical (replays have no status messages); `tools/verify_recording_format.py` passes
- [x] 4.3 On the dev board with the Mid-360S (done 2026-12-09: status lines at every recording; the unplug gave `sensor_silent` in scan 0005 and the phone; no 0x0401 line after reconnecting, because the recording's SDK session had ended and the code was already held; the voltage fault only by the unit tests):
  - a short recording logs the first status line (state, temperature, no fault, or the 0x0401 warning);
  - unplugging the sensor's Ethernet during a recording gives the `sensor_silent` error as today, with a `WARNING:` 0x0401 line after reconnecting;
  - if the battery can be run low safely, a start with the voltage fault names 0x0116 (otherwise the start error is verified only by the unit tests)
- [x] 4.4 Architecture review (architecture-reviewer agent) passes for the commit
- [x] 4.5 Tell the app agent the new kind `sensor_fault` (the app decides how to show it)

  **2026-12-26:** told on 2026-12-14.

## 5. Warnings and start causes to the phone (added after the live test)

- [x] 5.1 Port and core:
  - `SensorHealth.warning` and `warning_generation`;
  - `WarningKind::SensorWarning` (`"sensor_warning"`, level Warning, appended last);
  - `HealthMonitor` raises it once per new warning generation, not together with `sensor_fault`;
  - `LidarSensor::StartFailure()`;
  - `RecordSession`'s `sensor_failed` text with the reason
- [x] 5.2 `DeferredSensor`: the open function takes `std::string &why`; it keeps the open failure or the sensor's `StartFailure()` after the reset; `sensor_factory.cpp` passes `why`
- [x] 5.3 Livox:
  - the HMS table's journal-only flag (0x0401);
  - the tracker's `warning` and `warning_generation`;
  - `LiveLivoxSource` start failure reasons;
  - `Open(config, why)` with the `getifaddrs` check for the host address
- [x] 5.4 Tests:
  - `HealthMonitor` (warning once, fault wins, 0x0401 none);
  - `RecordSession` (`sensor_warning` row with level warning; start reason text; no reason → today's text);
  - `DeferredSensor` (an open failure's `why`, the sensor's `StartFailure` after the reset);
  - `livox_health` (warning generation, journal-only code)
- [x] 5.5 Docs (phone-protocol warning kinds and levels, recording-format kinds, livox_mid360s, architecture, manual, CLAUDE.md), the app message, build, ctest, golden replay, review, and a live check: the cable out at the start, and the unplug during a recording

  **2026-12-26:** live checks from the journal of 2026-12-09: cable out at the start (14:57, the error names the missing address and the cable), unplug during a recording (15:01, "no points from the sensor for 10 s", what was captured was saved). Merged after review.
