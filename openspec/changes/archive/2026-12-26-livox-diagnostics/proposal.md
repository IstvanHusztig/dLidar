# Proposal: livox-diagnostics

## Why

On 2026-12-09 the Mid-360S stopped sending points, and dLidar told the user only this:

- "The Mid-360S sent no packet for 10 s."
- "ERROR: the sensor did not start."

The sensor knew the reason and said it. It kept answering on the network and sending its status message about once a second (command 0x0102, port 56200 → 56201). Those messages held:

- work state 4 (error);
- the fault codes (Livox calls them HMS codes):
  - `0x01160004`: fatal, "abnormal external voltage";
  - `0x02160003`, `0x02100003`: error, "scan module is abnormal, trying to recover";
  - `0x04010002`: warning, "link was down, now recovered".

The cause was an almost empty battery. It took a packet capture to find it, which a user in a cave cannot do. dLidar already receives these messages through Livox-SDK2 and throws them away.

## What Changes

- **The Mid-360S adapter reads the sensor's status message.**
  - It registers `SetLivoxLidarInfoCallback`.
  - It keeps the latest values: work state, fault codes, diagnostic status, core temperature.
  - When no status message has arrived by the time a start fails, it asks once with `QueryLivoxLidarInternalInfo`.
- **Journal.** When the work state or the set of fault codes changes, dLidar logs one line in the journal. That line gives:
  - each code's level, and Livox's meaning and remedy for the codes in Livox's published Mid-360 HMS table;
  - codes outside the table with their number.

  Fatal and error codes, and the error state, get the `ERROR:` prefix on every line while they are held. A warning code gets `WARNING:` on the line where it appears. Other lines get no prefix. The phone's `log.get` therefore shows them at the right level.
- **Errors name the cause.** "The sensor did not start" and "no points from the sensor for 10 s" now end with the sensor's own fault, when it reports one. Example: "the Mid-360S reports: fatal 0x0116 abnormal external voltage: check the external voltage".
- **New warning kind `sensor_fault` (level `error`).** It is raised while a recording runs, whenever the sensor reports a new fault: an error or fatal code, or the error work state.
  - It goes through the existing `warning` event and `status.get`'s `warnings`.
  - It goes into the scan's `eventsNNNN.tsv` and `summaryNNNN.json` (format 6, openspec `scans-summary`).
  - It is never dropped from a phone's event queue.
  - Codes at the warning and info levels go only to the journal.
  - A failed start raises `sensor_fault` before `sensor_failed` (the start writes no files, so it reaches only the phone and the journal).
  - The app decides how to show it.
- **New warning kind `sensor_warning` (level `warning`), added after the live test at the user's request: "this kind of errors and warnings need to be communicated with the mobile app".**
  - It reaches the phone once per recording for each warning code the sensor reports: window dirty (0x0104), temperature (0x0102, 0x0103, 0x0201), time sync and the others in Livox's table.
  - It is kept in the scan's events and summary like every warning.
  - 0x0401 ("link was down, now recovered") stays journal-only. The sensor keeps it from every power-up, so it would fire on every recording and tell nothing.
  - Info codes and normal state changes stay journal-only.
- **The start error names its cause.** `sensor_failed` says why the start failed, not just that it failed. Examples:
  - the Pi has no address on the sensor's network (cable out or link down);
  - no Mid-360S found within 10 s;
  - no packet for 10 s;
  - no Cartesian points within 60 s;
  - not a Mid-360S.

  A sensor without a reason keeps today's text.
- **A sensor-neutral port.** `LidarSensor` gains an optional, non-blocking health reading: whether the sensor reports a fault or a warning, and a text describing it. It also gains the reason for its last failed start. The core checks it the way it checks lens dirtiness. The L2 and the replay sources report nothing, so their recordings do not change.
- **Output bytes.** No recorded byte of the LAZ, the IMU CSV or any other file changes. The recording format version stays 6, because `sensor_fault` is only a new value in the events file's `kind` column. Golden replays stay identical, since replays have no status messages. dMapper is not affected: it reads only `.csv`/`.las`/`.laz`.
- **Not in this change: the sensor's own log** (`LivoxLidarStartLogger`).
  - Livox-SDK2 1.5.2 supports only the real-time log, not the exception log.
  - The SDK writes it itself as `.dat` files, to a folder fixed when the SDK starts.
  - It is a binary format for Livox support.

  If needed, a later change can add it.

## Capabilities

### New Capabilities
- `sensor-health`: how a sensor's self-reported faults reach the user: in the journal, in the start and silence errors, and in the `sensor_fault` warning with its record in the scan.

### Modified Capabilities
- `sensor-integration`: the requirement "Optional identity, health and diagnostics" gains the optional health reading (fault and text). A sensor without one still records without errors.

## Impact

- **Port:** `src/application/ports/lidar_sensor.h` gains the optional `Health()`. `src/app/deferred_sensor.h` forwards it and keeps the last reading after a failed `Prepare`, which deletes the sensor.
- **Core:**
  - `src/application/ports/device_events.h`: the kind `sensor_fault`, level error, never dropped;
  - a `HealthMonitor` in `src/application/capture/`, used by `RecordSession`: its start error, the capture loop, and the silence error.
- **Mid-360S adapter:**
  - `src/adapters/livox_mid360s/`: new pure `livox_health.h/.cpp` (status message parsing, HMS table, texts) and its tests;
  - `live_livox_source.cpp` registers the callback and queries once;
  - `LivoxMid360sSensor::Health()`.

  `live_livox_source.cpp` stays the only user of the SDK API.
- **Phone:** the kind is listed in `docs/phone-protocol.md`. The protocol stays version 1, and no command changes.
- **Docs:**
  - `docs/recording-format.md` (the new kind);
  - `docs/livox_mid360s.md` (status message, HMS table, troubleshooting);
  - `docs/architecture.md`, `docs/manual.html`, `CLAUDE.md`.
- **Dependencies:** this change builds on branch `feature/scans-summary` (format 6 events and summary file).
