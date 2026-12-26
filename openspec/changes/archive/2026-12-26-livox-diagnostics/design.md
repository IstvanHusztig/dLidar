# Design: livox-diagnostics

## Context

- **How the adapter works today.** `LiveLivoxSource` (`src/adapters/livox_mid360s/live_livox_source.cpp`, the only Livox-SDK2 user) registers three callbacks: point data, IMU data, and the device announcement (`SetLivoxLidarInfoChangeCallback`). It does not register the status callback.
- **How the SDK delivers status.** Livox-SDK2 receives the Mid-360S status message (cmd 0x0102, port 56200 → `push_msg_port` 56201) anyway. In `Mid360sCommandHandler::OnCommandCmd` → `ParseLidarStateInfo::Parse`, it turns the message into a pretty-printed JSON object. It hands that JSON to the `LivoxLidarInfoCallback` registered with `SetLivoxLidarInfoCallback(cb, client_data)`, as `const char *info` on the SDK's command thread.
- **The keys we need** (as `LivoxLidarStateInfoToJson` writes them):
  - `"cur_work_state"` (uint);
  - `"core_temp"` (int, 0.01 °C: 5475 → 54.75 °C, matching the 2026-12-09 capture);
  - `"status_code"` (a string of 32 hex bytes, separated by spaces);
  - `"lidar_diag_status"` (uint);
  - `"FW_TYPE"` (uint);
  - `"hms_code"` (an array of 8 uints).
- **Rate.** The status message comes about once a second, in every state, including while the sensor sends no data. Seen on 2026-12-09 in the error state, and after the battery swap in idle.
- **Work states.** The Mid-360 protocol's work state values: 0x01 sampling, 0x02 idle, 0x04 error, 0x05 self-check, 0x06 motor start-up, 0x08 upgrade. The SDK's names for the same numbers (`kLivoxLidarNormal`, `kLivoxLidarWakeUp`, …) are HAP names, and they are misleading for the Mid-360S. `live_livox_source.cpp` already notes this for IDLE.
- **HMS codes.** Each is 32 bits: abnormal ID in bits 31–16, reserved 15–8, level in 7–0 (1 info, 2 warning, 3 error, 4 fatal). Livox publishes the meanings and remedies in the Mid-360 HMS table (livox-wiki-en, `hms_code_mid360`). The rows confirmed so far:
  - 0x0116: abnormal external voltage, "check the external voltage";
  - 0x0210–0x0219: scan module abnormal. At level error the remedy is "trying to recover; if it lasts too long, restart the device". At level fatal it is "restart the device";
  - 0x0401: communication link was down, now recovered, "check the communication link".
- **Where the sensor lives.** `DeferredSensor` (`src/app/deferred_sensor.h`) opens a new sensor (a new SDK) at each recording's `Prepare`. After a failed `Prepare` it deletes that sensor. A successful recording's stopped sensor is kept until the next `Prepare`, so status messages keep arriving while idle.
- **Today's error paths.** `RecordSession` raises `SensorFailed` ("ERROR: the sensor did not start.") when `Prepare` fails. Its watchdog raises `SensorSilent` after 10 s without points. Neither has any detail from the sensor.

## Goals / Non-Goals

**Goals:**
- Show the sensor's own fault in the journal, in both errors, and as a `sensor_fault` warning on the phone and in the scan.
- Keep the port sensor-neutral: the core knows "fault + text", never HMS codes.
- No change to any recorded byte, and golden replays identical.

**Non-Goals:**
- Acting on a fault: no automatic sensor reset (`LivoxLidarRequestReset`), no retries. The user decides, and the app decides how to show it.
- New `status.get` or `info.get` fields (the warnings already reach `status.get`'s `warnings`). The warning already appears in `status.get`'s `warnings` and in the scan summary. A live "sensor state" field would show nothing between recordings, because the SDK may not be open then.
- The sensor's log files (`LivoxLidarStartLogger`): see decision 7.
- The Unitree L2. Its health (if any) is a separate change; its IMU is broken, so it cannot be tested.

## Decisions

### 1. Port: one optional, cached health reading
`LidarSensor` gains this:

```cpp
struct SensorHealth {
    bool fault = false;       // the sensor reports a fault (error/fatal or its error state)
    std::string text;         // the description: "Mid-360S state error; fatal 0x0116 abnormal external voltage: ..."
    uint64_t generation = 0;  // incremented by the sensor each time a new fault appears
};
virtual std::optional<SensorHealth> Health() { return std::nullopt; }
```

- It is non-blocking, like `LensDirtiness()`: it returns the adapter's cached copy under a mutex.
- `generation` lets the core raise one warning per new fault without comparing texts. A changing core temperature does not count as a new fault.

**Alternative considered:** pushing health as events from the adapter into `DeviceEvents`. Rejected: adapters do not see the event hub, and the pull model matches `LensDirtiness`.

### 2. Core: `HealthMonitor` next to `LensMonitor`
`src/application/capture/health_monitor.h`:

- **`Check(sensor, events)`** is called once per `Poll()` in `RecordSession::Capture` (also when `Poll()` returns None, so it runs while the sensor is silent). It reads `Health()` at most once a second of steady-clock time. On a `generation` it has not seen, with `fault`, it raises `{WarningKind::SensorFault, "ERROR: the sensor reports a fault: " + text}`.
- **`FaultText(sensor)`** returns `" The sensor reports: " + text` when there is a fault, or empty. It is appended to the `SensorFailed` and `SensorSilent` texts.
- **On a failed `Prepare`,** `RecordSession` first raises `SensorFault` (if there is a fault), then `SensorFailed` with the appended text.

The first fault of a recording is reported even if it was already present before the recording (a fresh monitor has seen no generation). The warning goes through `RecordedEvents`, so it lands in `eventsNNNN.tsv` and `summaryNNNN.json` with its `t`, with no storage change.

### 3. Warning kind `sensor_fault`
In `device_events.h`:

- `WarningKind::SensorFault`, named `"sensor_fault"`;
- `Level` = Error;
- `KeepWarning` true: rare and important, so it is never dropped from a phone queue;
- `WarningKindFromName`'s loop bound moves to the new last kind. `SensorFault` is appended last, so the existing values do not move.

The events file (`kind` column) and the summary file take it as they are. A format 6 reader of an older build skips unknown kinds (`ReadScanEvents` / `ReadSummaryFile`), which is acceptable. **The recording format stays 6:** only a new value is added, no column and no file. `docs/recording-format.md` lists the kind.

### 4. Adapter: pure `livox_health.{h,cpp}`, SDK only in `live_livox_source.cpp`
`src/adapters/livox_mid360s/livox_health.h` includes no SDK header, so it can be tested without hardware.

- **`struct LivoxStatus`**: `optional work_state`, `optional core_temp_centi`, `optional diag_status`, `array<uint32_t,8> hms`, `bool has_hms`.
- **`bool ParseStatusJson(const char *, LivoxStatus &)`**: a small scanner for the six keys of the SDK's flat JSON object (integers and one integer array). It is not a general JSON parser: nlohmann stays `protocol_codec.cpp`'s only user. Anything unexpected → false, and the message is ignored.
- **`bool ParseInternalInfo(const uint8_t *data, size_t len, uint16_t param_num, LivoxStatus &)`**: parses the key-value list of `QueryLivoxLidarInternalInfo` (keys 0x8006, 0x8007, 0x800E, 0x8011), the same layout `OnFirmware` already reads.
- **`struct HmsEntry { uint16_t id_first, id_last; uint8_t level_or_0; const char *meaning, *remedy; }`** and the table. The rows are transcribed from Livox's Mid-360 HMS page, with the source URL in a comment.
- **`std::string DescribeStatus(const LivoxStatus &)`** builds the text: state name, then each non-zero code as "fatal 0x0116 abnormal external voltage: check the external voltage". Unknown IDs read "error 0x0xyz (not in Livox's table)". Info and warning codes appear in the journal text but do not set `fault`.
- **`class LivoxHealthTracker`** (pure, thread-safe):
  - `Update(const LivoxStatus &)` → an `optional<std::string>` journal line when the state or the set of non-zero codes changed (or for the first status). The prefix is `ERROR:` while an error/fatal code or the error state is held, and `WARNING:` for a warning code only on the line where it appears (found in the live test: the Mid-360S keeps `0x04010002` until its next power-up, so every normal state change of a recording — idle, motor start-up, ready, sampling — would otherwise be a warning line).
  - It increments `generation` when a fatal/error code appears that the previous status did not have, or when the state becomes error.
  - `Health()` → `SensorHealth`.

`LiveLivoxSource`:

- It registers `SetLivoxLidarInfoCallback(&OnStatus, this)` in `Open` and keeps a `LivoxHealthTracker`.
- `OnStatus` runs on the SDK thread. It parses, updates, and writes a returned line with one `std::cout << line << std::endl` (or `std::cerr` for prefixed lines, like the existing warnings).
- **In `Prepare`, on every `return false` after the device was found:** if the tracker has seen no status, it sends `QueryLivoxLidarInternalInfo` once with the existing `Pending`/`Await` (2 s) and feeds the answer through `ParseInternalInfo` → `Update`.
- `LivoxPacketSource` gains `virtual std::optional<SensorHealth> Health() { return std::nullopt; }`. `SyntheticLivoxSource` keeps the default. `LivoxMid360sSensor::Health()` forwards to the source.

### 5. `DeferredSensor` keeps the last reading
After a failed `Prepare`, `DeferredSensor` deletes the sensor. It therefore copies `sensor_->Health()` into `last_health_` just before the reset. `Health()` returns the live sensor's reading when there is a sensor, otherwise `last_health_`. A new `Prepare` clears `last_health_`.

### 6. Logging threads
The journal lines come from the SDK thread. Each is one string written in one `<<` chain with `std::endl`, like the existing lines. Lines from separate threads may still interleave at line granularity, which is acceptable for the journal. The core's warnings go through `DeviceEvents` as today.

### 7. The sensor's log stays out
Livox-SDK2 1.5.2's `LivoxLidarStartLogger` says "currently, only setting real-time log is supported". The SDK's logger writes `.dat` files to `LivoxLidarLoggerCfgInfo::lidar_log_path`, which is set once at `LivoxLidarSdkInit`. The files are a binary format meant for Livox support. Writing them per scan would mean either re-initialising the SDK per recording to point the path at the scan folder, or moving files afterwards. Both are for an unknown benefit. If Livox support asks for a log, a later change can add a setting.

### 8. Sensor warnings reach the phone (added after the live test)
After the live test, the user asked that the sensor's warnings also reach the app.

- **Port:** `SensorHealth` gains `warning` (a notifiable warning code is held) and `warning_generation` (counted up when such a code appears that was not held). In the tracker, a code is notifiable when it is at level warning and its table row is not marked journal-only. 0x0401 is the only journal-only row: the Mid-360S keeps it from every power-up.
- **`HealthMonitor`:** on a new `warning_generation` with `warning`, it raises `sensor_warning` ("WARNING: the sensor reports: " + text), unless it raises `sensor_fault` for the same reading. The fault's text already holds every code.
- **Once per recording:** each recording opens a new SDK session, so a code held at the start is new to that session's tracker. A dirty window therefore warns once per recording, which is wanted.
- **Not dropped:** `sensor_warning` is not `KeepWarning`. It is a warning like `lens_dirty`, so a full phone queue may drop it, and it stays in `status.get`, the events file and the summary.

### 9. Start failure reasons
- **Port:** `LidarSensor` gains `virtual std::string StartFailure() { return {}; }`: the reason for the last failed `Prepare`, as one sentence without the "ERROR:" prefix.
- **`LiveLivoxSource`:** it stores the reason at each `return false` in `Prepare` (not found, not a Mid-360S, no packet, no points). `Open` takes an optional `std::string *why` for its failures (SDK in use, configuration file, SDK init).
  - **Network check:** when `LivoxLidarSdkInit` fails, `getifaddrs` checks whether any interface holds the host address. If none does, the reason is "this computer has no address 192.168.1.5 on the sensor's network: is the sensor's Ethernet cable plugged in?" (NetworkManager removes the address when the link goes down; seen in the live test as "bind failed").
- **`DeferredSensor`:** its open function becomes `std::unique_ptr<LidarSensor>(std::string &why)`. It keeps `why` from a failed open, or the sensor's `StartFailure()` before deleting it. `OpenSensor` in `sensor_factory.cpp` passes `why` to `LiveLivoxSource::Open`. The L2 gives none.
- **`RecordSession`:** with a reason, the text is "ERROR: the sensor did not start: " + reason, then `FaultText`. Without one it stays "ERROR: the sensor did not start." exactly.

## Risks / Trade-offs

- **The SDK's JSON shape could change with an SDK update** → The submodule is pinned (`c0796f0`). The parser is tested against the exact text the pinned SDK writes, and on any surprise it ignores the message.
- **Meanings in the HMS table could be wrong or incomplete** → The raw code is always printed. Unknown IDs say so. The table cites its source.
- **Callback on the SDK thread during `LivoxLidarSdkUninit`** → No callback runs after `Uninit` (already relied on for the packet pool). The tracker lives in the source and outlives `Uninit`.
- **A fault present before the recording reaches the phone at the first check** → Wanted: the user should know at the start. It costs one warning per recording at most for a persistent fault.
- **Status messages at about 1 Hz add parsing on the SDK thread** → A few µs per message, no allocation beyond the journal line on change.

## Migration Plan

No migration is needed. Old scans, the protocol (still v1) and the settings do not change. An older app shows `sensor_fault` as an unknown kind, which the protocol already allows (kinds may be added).

## Open Questions

- The complete HMS table: rows beyond 0x0116, 0x0210–0x0219 and 0x0401 are transcribed at implementation from the Livox page (task 2.2). Rows that cannot be fetched are left out; their codes then print as unknown.
- `status_code` (32 bytes) is logged raw only when non-zero. Its meaning is not published.
