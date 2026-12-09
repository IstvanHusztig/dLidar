# Proposal: scans-summary

## Why

The phone app lists the scans (`scans.list`). For any scan, it wants to show that scan's summary and every warning and error raised during that recording (question 40 of the app's protocol open questions).

Today the scanner keeps neither per scan:
- The summary only exists while the scanner runs, as `status.get`'s last `summary`.
- A scan folder holds only its blind passages (`eventsNNNN.tsv`, format 5).
- Every other warning and error (lens dirty, storage slow, disk nearly full, sensor silent, storage or recording failure, detector stopped) only goes to the journal, which rotates.

## What Changes

- **Recording format 6 (additive):** every warning and error raised during a recording, once its files exist, also becomes a row in `eventsNNNN.tsv`.
  - The row holds the kind, the recording time `t` (s), the level, and the text.
  - Two columns, `level` and `text`, are appended to the format 5 header. The blind-passage start and end rows keep every format 5 column and also fill the new ones.
  - The version (`kRecordingFormatVersion`, `timingNNNN.json`, LAZ `generating_software`) moves to 6, and the points temp magic becomes `dLptsv6`. Recovery still finishes `dLptsv5` (and older) leftovers.
  - The LAZ points, the IMU CSV and every other file stay byte-identical.
  - dMapper is not affected: it reads only `.csv`/`.las`/`.laz`, and the file stays `.tsv`.
- **A summary file per scan, `summaryNNNN.json`** (format 6, user's request), written when the recording is saved, after its last warning. It holds the summary (the `status.get` summary fields) and every warning and error with its time, blind passages as one entry each, in the shape of the `scans.summary` answer.
  - Startup recovery writes it for a recording that was interrupted.
  - It is derived from `timingNNNN.json` and `eventsNNNN.tsv`. The crash-safe rows stay, so a kill or power loss before saving loses no warning.
- **New phone command `scans.summary {"name"}`** (protocol stays 1, listed in `hello`, behind the BLE bond like every command). It answers:
  - It reads the scan's `summaryNNNN.json`. A scan without one (older builds) is answered from `timingNNNN.json` and `eventsNNNN.tsv`.
  - `summary`: from the scan's `timingNNNN.json`, with the same fields as `status.get`'s `summary` (`imu_mode`, `decision`, `imu_in`, `imu_out`, `lost_samples`), or null without a timing file.
  - `events`: the warnings and errors in the order raised. Each entry has `t`, `level` (`warning`|`error`), `kind`, `text`, and for a blind passage a `passage` object. There is one entry per blind passage, built from its start and end rows, with `since`, `duration` and `note`.
  - `events_recorded`: true for format 6 scans. Older scans give their blind passages (format 5) or no events.
  - `truncated`: the number of events left out to keep the answer within 16 KiB. It is absent when none are left out.
  - Errors: `not_found`, `bad_request` (a name that leaves the output directory), and `busy` (the scan is being recorded or saved).
- **Levels:** `error` for `storage_failed`, `sensor_failed`, `sensor_silent`, `recording_failed` and `blind_passage_failed`; `warning` for `lens_dirty`, `storage_slow`, `storage_low_space` and `blind_passage`.
  - The same mapping is fixed in the scanner's code, so the file, the command and the journal agree.
  - The live `warning` event does not change.
- The app decides how to show any of it. This change only stores and delivers.

## Capabilities

### New Capabilities
- `scan-summary`: what a recording keeps about its own warnings and errors, and how a remote client reads a scan's summary and events.

### Modified Capabilities
<!-- none: phone-scans and blind-passage-warning are not archived yet; their requirements are unchanged -->

## Impact

- **Domain / application:**
  - `WarningKind` gets a stable name and a level (`device_events.h`). The phone codec's names move there unchanged.
  - `RecordSession` records every warning it, its writer and its detector raise once the storage is open, with the current recording time.
  - New port `EventLog` (`eventsNNNN.tsv`), split from `PassageLog` (`passageNNNN.tsv`).
  - `ScanStore::Summary` and `Scans::Summary`.
- **Storage adapter:**
  - `FileEventLog` (the events file) and `FilePassageLog` (only the windows).
  - `summary_file.{h,cpp}`: writes and reads `summaryNNNN.json` with its own small JSON code (nlohmann/json stays the phone adapter's only). It is written at the end of each recording (`RecordingStorage::WriteSummary`) and by recovery.
  - `FileScanStore::Summary`, which reads the summary file, or otherwise `timing*.json` (only the five top-level keys it needs, with no JSON library) and `events*.tsv`.
  - Format 6: the version and the temp magic `dLptsv6`.
- **Phone adapter:** the command `scans.summary` and `EncodeScanSummary` (the 16 KiB cut).
- **Docs:** `docs/phone-protocol.md` (the command, frozen for the app agent), `docs/recording-format.md` (format 6), `docs/architecture.md`, `docs/manual.html`, `CLAUDE.md`.
- **Golden replay:** against the blind-passage branch (1b045e9), the only differences allowed are the version digits (LAZ byte 83, `timingNNNN.json`) and the `eventsNNNN.tsv` header line with the two new columns, plus the new `summaryNNNN.json`. `tools/verify_recording_format.py` must pass.
- **dMapper:** no effect.
