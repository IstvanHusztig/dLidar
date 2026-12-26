# Design

## Context

`FileRecordingStorage` (`src/adapters/storage/file_recording_storage.h`) writes every recording flat into one directory. `ContinuousDataWriter::Open(dir)` picks the session number with `NextSessionIndex(dir)` (`recording_files.h`), and `RecoverInterruptedRecording(dir, move_aside, …)` (`recovery.cpp`) finishes `points_tempNNNN.bin` files found directly in `dir`. `Location()` returns that directory, and `RecordSession`/`ScannerController` copy it into `DeviceStatus::location`. That field goes to the console ("Recording is in …") and to the phone (`location`). `RecordSession` opens the storage on its writer thread (`WriterLoop`), while the Run thread already publishes Recording.

`[phone] name` (`DeviceSettings::phone.name`, 1–20 printable ASCII, default `kBleName` = `"dLidar"`) already exists and is in the shipped `dlidar.toml`. It may contain `/`, spaces and other characters that do not belong in a folder name.

`replay_capture` and `tools/golden_replay.sh` build `FileRecordingStorage` on an output directory and `cmp` the files at fixed names against an older revision.

## Goals / Non-Goals

**Goals:**
- The per-scan folder lives entirely in the storage adapter; the domain and the `RecordingStorage` port keep their shape.
- Recording bytes stay identical; golden replay keeps working against revisions before this change.

**Non-Goals:**
- Moving or renaming existing flat recordings (no migration of old data).
- A separate station-name key, or tightening the `[phone] name` character set.
- Any dMapper change (dMapper is pointed at a scan folder; it is out of this project's scope).

## Decisions

1. **Folder layout is a `FileRecordingStorage` option.** The constructor gets an optional station name. With it, `Open()` computes the scan number from the base directory, creates `<station>-scan-<nr>` (`mkdir`, fails on `EEXIST` → next number, a few tries), and opens the writer there with session = `<nr>`. Without it (replay tools, existing tests), the flat layout is unchanged. *Alternative:* a decorator storage around the flat one. Rejected: the flat storage would still number files by its own `NextSessionIndex` in the empty folder (always 0001), and recovery has to know both layouts anyway.

2. **Files keep their names, NNNN = scan number.** `ContinuousDataWriter::Open(dir, session)` gets an overload that takes the number instead of `NextSessionIndex(dir)`. Files copied out of their folder still say which scan they belong to, and every file name rule in `docs/recording-format.md` stays valid. *Alternative:* fixed names (`lidar.laz`) inside the folder. Rejected: it changes what dMapper and the tools see and makes copied files ambiguous.

3. **Numbering helpers in `recording_files.h`:** `ScanFolderName(station, nr)` (sanitizes: keeps `[A-Za-z0-9._-]`, else `_`; a leading `.` becomes `_`; `%04d`) and `NextScanNumber(dir)`, which is the maximum of `ParseScanNumber` over subfolder names (`*-scan-<digits>`, the last `-scan-` wins, any station) and `NextSessionIndex(dir) - 1` (flat files of older builds), plus 1. The rule is pure, so it can be unit-tested without a sensor.

4. **Recovery visits scan folders in place.** `RecoverLeftovers(move_aside)` first runs the existing flat recovery on the base directory (unchanged: `recovered_<time>/` on start, in place with `--finalize`). It then walks each subfolder that parses as a scan folder and calls `RecoverSession(sub, index, /*move_aside=*/false, profiles)` for its leftovers. In place is safe because the next recording takes a new folder. The existing `recovered_*` folders are not scan folders, so they are skipped.

5. **Location.** `Location()` returns the current scan folder once `Open()` created it and keeps it after `Close()`; before the first `Open()` it returns the base directory. To make the Recording state carry the folder, `RecordSession::Run` opens the storage on its own thread right before it starts the writer thread and publishes Recording (today `WriterLoop` opens it). It then sets `status_.location = storage_.Location()`. A failed open ends the recording the same way as now (StorageFailed warning, Error, sensor stopped). This changes only when the files are created, by milliseconds, not their bytes. *Alternative:* keep the open on the writer thread and refresh the location at Finalizing. Rejected: the phone would show the base directory for the whole recording.

6. **Composition root.** `main.cpp` passes `settings.phone.name` as the station name. The `dlidar.toml` and `docs/manual.html` comments say the name also names the scan folders.

## Risks / Trade-offs

- [Users or scripts look for files directly in `~/PointCloudDump/`] → Documented as a layout change in the manual and in `recording-format.md`; old recordings stay where they are. The recording format version is not bumped: file contents do not change.
- [dMapper pointed at `~/PointCloudDump/` finds no new recordings] → The manual says to point it at a scan folder; that is the intended use (one pair per folder).
- [Two stations writing to one shared directory] → Not a use case (the directory is local to the Pi). `mkdir` failing with `EEXIST` still moves to the next number.
- [Opening the storage on the Run thread delays the first `Poll()` by the file creation time] → A few ms. Live packets are buffered by the SDK and the Livox packet pool, and replays are timed from the packet log, so the golden replay stays identical.
- [A name that sanitizes to something odd, such as `____`] → Still a valid, unique folder because of the number; no extra rule.

## Migration Plan

Deploy as usual (build, restart `dlidar.service`). Existing flat recordings stay; the first new scan continues their numbering. Rollback: an older build writes flat files again and does not see leftovers inside scan folders. Finish them with this build's `--finalize` before downgrading.
