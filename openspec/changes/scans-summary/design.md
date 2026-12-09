# Design: scans-summary

## Context

See proposal.md (Why) for motivation.

What the scanner has today:
- **Warnings during a recording** are raised on four threads, all through `DeviceEvents::OnWarning`:
  - the capture loop in the worker: `lens_dirty`, `sensor_silent`, `storage_slow`;
  - the writer: `storage_low_space`, `storage_failed`;
  - the blind-passage detector: `blind_passage`, `blind_passage_end`, `blind_passage_failed`;
  - the worker at the end: `recording_failed`.

  `ScannerController` also raises `recording_failed` when a session never reached its final state. That happens after the session, when no file of it is open any more.
- **Before the files exist** the session raises `sensor_failed` and the open failure's `storage_failed`. No folder is created.
- **The events file:** `FilePassageLog` writes `eventsNNNN.tsv` (start and end rows, format 5) and `passageNNNN.tsv` (windows), one `write()` per row on `O_APPEND` fds. `PassageMonitor` calls `AppendEvent` itself.
- **The summary:** the phone's `summary` comes from `RecordingSummary`. Every recording also writes the same values into `timingNNNN.json`, from `ImuTimeline::Report()`, one `"key": value` per line, with strings escaped only for `"` and `\`:
  - `imu_time_source` holds `ModeName(ActiveMode())`, or `undecided`;
  - `decision`;
  - `imu_samples_in`, `imu_samples_out`;
  - `lost_samples`.
- **Kind names** live only in the phone codec (`WarningKindName`).
- **Scans:** `Scans` (application) checks names and busy over the `ScanStore` port. `FileScanStore` (storage adapter) does the file system work.

## Goals / Non-Goals

**Goals:**
- Every warning raised while a recording's files exist ends up in its events file, from any thread, without ever delaying or failing the recording.
- `scans.summary` reads any scan, from any build, without a JSON library in the storage adapter.

**Non-Goals:**
- Rebuilding old scans' warnings from the journal. It rotates, and a scan folder can be renamed.
- Paging the events: the app shows the count left out.
- Changing the live `warning` event, `status.get`, or the console texts.

## Decisions

### 1. A recording decorator records the warnings
`RecordSession` passes a private `RecordedEvents : DeviceEvents` to everything that raises warnings during the recording:
- its own capture and writer code;
- `LensMonitor`;
- `PassageMonitor`.

`RecordedEvents` forwards every call to the controller's `DeviceEvents` unchanged. On `OnWarning` it first appends a row to the recording's `EventLog`, if one is open.

`t` is the newest point's time. The capture thread stores it in a `std::atomic<double>` (NaN = none yet) next to `status_.rec_t`, so the writer and detector threads read it without a lock. A blind-passage row keeps its own `t` (the stretch's start), as in format 5.

- **Alternative: append in each place that raises a warning.** Ten call sites and three threads, each easy to forget.
- **Alternative: an EventHub channel that writes the file.** The hub's async queues may drop events, and the hub does not know which recording's file is open.

### 2. Split the log port: `EventLog` and `PassageLog`
`PassageLog` keeps only `AppendWindow`, for `passageNNNN.tsv`. A new port `EventLog`:
- `void Append(const DeviceWarning &w, std::optional<double> t)`;
- `RecordingStorage::OpenEventLog()`, with a default of nullptr;
- `FileEventLog` in the storage adapter.

`PassageMonitor` no longer writes event rows. It raises the warning, and `RecordedEvents` writes the start or end row from `w.passage`: the same columns as format 5, plus `level` and `text`.

The event log opens right after `storage_.Open()`, before the writer starts. It closes at the end of `Run`, after the final `recording_failed` warning. Its `O_APPEND` fd stays open past `storage_.Close()`, so warnings raised during finalization are kept.

- **Alternative: one class for both files.** It would have two reasons to change (SOLID). The windows are the detector's diagnostics; the events are the recording's.

### 3. Names and levels belong to the application port
`device_events.h` gets two functions:
- `const char *WarningKindName(WarningKind)`, which moves from the codec with the same strings;
- `WarningLevel Level(WarningKind)`, the mapping in the spec.

The codec, `FileEventLog` and the reader use them. A new kind then gets its name and level in one place.

### 4. Row layout (format 6)
The header is the format 5 header plus `level` and `text`:
`kind t decided_t since axis_x axis_y axis_z reading value l_min ratio duration note level text`.
- Blind-passage rows keep `start` / `end` as their kind.
- Other rows use the kind's name (`lens_dirty`, …). Their passage columns are empty, and `t` is empty before the first point.
- In the text, tabs, CR and LF become spaces, and it is cut at 1024 bytes on a UTF-8 boundary.

Like format 5, a row is formatted into one buffer and written with one `write()`. A failed or short write is ignored: the events file is diagnostics, never a reason to stop a recording.

### 5. Recording format 6
- `kRecordingFormatVersion` becomes 6, which changes `timingNNNN.json` and LAZ byte 83.
- The temp magic `dLptsv6` is added. `DetectPointsTempLayout` accepts v4, v5 and v6, all with the same layout.
- Nothing else changes: the LAZ points, the IMU CSV, `packetstate`, `passage` and `packets` are identical.

### 6. Reading a scan: `ScanStore::Summary`
`ScanResult Summary(const std::string &name, ScanSummary &out, std::string &error)`. `ScanSummary` holds:
- `std::optional<RecordingSummary>`;
- `std::vector<ScanEvent>`;
- `bool events_recorded`.

`ScanEvent` is `{optional<double> t, WarningKind kind, std::string text, optional<PassageEvent> passage, optional<double> duration, bool closed}`.

`FileScanStore::Summary`:
- **Finding the files:** a folder holds the files of one recording, numbered alike. It takes the `timing*.json` and `events*.tsv` with the highest number. A `recovered_<time>/` folder of an old build can hold several; the newest recording is the one shown, as `scans.list` shows the folder.
- **Timing:** a line scanner reads the five top-level keys (`"key": "string"` or `"key": integer`) and unescapes `\"` and `\\`, which is exactly what `Report()` writes. A missing key or a file that cannot be read gives no summary (null).
- **Events:** the file's header decides the layout. With `level`/`text`, `events_recorded` is true. Without them (format 5), the text of a start is rebuilt as the detector formats it, and `events_recorded` is false. No events file gives `[]` and false.
- **Pairing blind passages:** an `end` row closes the open stretch, and the stretch's entry stays at the start's place. A stretch with no end gives `duration` null.

`Scans::Summary` adds the name check (`bad_request`) and busy, as for rename and delete.

- **Alternative: nlohmann/json in the storage adapter.** It is the phone adapter's private dependency (CLAUDE.md), and five keys of a file we write ourselves do not need it.
- **Alternative: a summary file per recording.** That is a new file, and old scans would not have it; the timing file already holds the values.

### 7. The summary file (`summaryNNNN.json`)
The user asked for one summary file per scan. The events file's rows stay: they are written as each warning happens, so a kill loses none. The summary file is derived from them.

- **When it is written:** at the end of `RecordSession::Run`, after the event log is closed (after the final warning), through a new port call `RecordingStorage::WriteSummary()`. Its default does nothing.
  - `FileRecordingStorage` builds a `ScanSummary` from the recording's `timingNNNN.json` and `eventsNNNN.tsv`, with the same readers as `scans.summary`, and writes it.
  - Recovery does the same after it finishes a leftover. A recording that ends in Error gets the file from whatever exists (summary null without a timing file).
- **Format:**
  - `{"recording_format_version": 6, "summary": {…}|null, "events_recorded": bool, "events": [{t, level, kind, text, passage?}]}`, one event per line;
  - the `scans.summary` field names;
  - numbers with the shortest text that reads back exactly (`%.15g`, else `%.17g`).

  It is written to `summaryNNNN.json.tmp`, then fsynced and renamed, so a reader sees it whole or not at all.
- **Reading:** `scans.summary` reads the summary file of the newest recording in the folder, or otherwise timing and events as above. Both give the same `ScanSummary`.
- **JSON code:** `summary_file.cpp` has a small writer and a small recursive-descent reader. They handle objects, arrays, strings with escapes including `\uXXXX` and surrogates, numbers, true, false and null, and are bounded in depth and size. nlohmann/json stays the phone adapter's only (`docs/architecture.md`: `protocol_codec.cpp` is its only user).
  - **Alternative: nlohmann/json in the storage adapter.** It would break that single-owner rule, which only the user may change.
  - **Alternative: summary file only, without the rows.** The user chose both. Without the rows, a kill before saving would lose the warnings.

### 8. Answer cut
`EncodeScanSummary(id, summary)`:
1. It encodes the summary.
2. It adds events in order while the message stays within `kMaxMessageBytes`. Each event's size is measured with the same encoder.
3. It sets `truncated` to the count left out, with room for that field reserved first.

The text is clipped at `kMaxWarningText` (512), as in the live event.

## Risks / Trade-offs

- **[A long recording with a persistently dirty lens writes a row every 10 s]** That is 360 rows an hour, about 50 KB: harmless on disk. The answer is cut at 16 KiB with `truncated`.
- **[The events file may lose a row when the disk is full or failing]** The recording is never affected. The row is lost, and so is the journal's line in that case.
- **[A rename while `scans.summary` reads]** The reader opens the files by path once. A vanished folder gives `not_found`, never a crash.
- **[The timing file's layout changes some day]** The reader is tested against `Report()`'s real output, in the same test binary as the writer, so a change breaks the test first.

## Migration Plan

- Old scans stay as they are. `scans.summary` reads them with `events_recorded` false.
- **Rollback:** an older build ignores the two extra columns. No reader of `eventsNNNN.tsv` other than this one exists, and dMapper does not read `.tsv`.
- **Dev board:** rebuild and restart the service, then tell the app agent the commit with the frozen `docs/phone-protocol.md`.
