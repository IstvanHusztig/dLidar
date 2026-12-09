# Tasks

## 1. Names, levels and the event log port

- [x] 1.1 Move `WarningKindName` from the phone codec into `src/application/ports/device_events.h`, with the same strings, and add `WarningLevel` / `Level(WarningKind)` as the spec maps it. Verify: `test_protocol_codec` passes unchanged, and a new check covers every kind's level.
- [x] 1.2 Split the port: `PassageLog` keeps only `AppendWindow`. Add the new port `EventLog` (`Append(const DeviceWarning&, std::optional<double> t)`) and `RecordingStorage::OpenEventLog()`. `PassageMonitor` no longer calls `AppendEvent`. Verify: `test_passage_monitor` passes with `MemoryStorage` holding the event rows through `EventLog`.

## 2. Recording the warnings (application)

- [x] 2.1 Add `RecordedEvents` (decorator) and the atomic `t` to `RecordSession`. The capture code, writer, `LensMonitor` and `PassageMonitor` raise through it. The event log opens after `storage_.Open()` and closes after the final warning. Verify: a `test_record_session` case with a dirty lens, a slow storage and a blind passage holds rows in the order raised with the right `t` and levels.
- [x] 2.2 Failure paths. A storage write failure, a silent sensor and an internal error keep their rows. A sensor that does not start, or storage that does not open, creates no event log. A throwing `EventLog::Append` never changes the recording or its final state. Verify: `test_record_session` cases for each.

## 3. Storage adapter: format 6

- [x] 3.1 `FileEventLog` in `src/adapters/storage/`. The header is format 5's plus `level text`. Blind-passage rows are byte-identical to format 5 in the first 13 columns. In the text, tabs/CR/LF become spaces, and it is cut at 1024 bytes on a UTF-8 boundary. One `write()` per row; a failure is ignored. `FilePassageLog` keeps only the windows. Verify: the `test_datawriter` rows match the expected text exactly.
- [x] 3.2 Set `kRecordingFormatVersion = 6` and the temp magic `dLptsv6`. Recovery still accepts `dLptsv4`/`dLptsv5`. Verify: `test_datawriter` finishes format 5 and format 6 leftovers, and `tools/golden_replay.sh 1b045e9` shows only the version digits and the events header as differences. `tools/verify_recording_format.py` passes.

- [x] 3.3 `summary_file.{h,cpp}`: `WriteSummaryFile` (tmp, fsync, rename) and `ReadSummaryFile` (small JSON reader) for `summaryNNNN.json`, plus the file name in `recording_files.h` (`NextSessionIndex`, recovery's move-aside list). `RecordingStorage::WriteSummary()` is called by `RecordSession` after the event log closes; `FileRecordingStorage` derives it from timing and events; recovery writes it for a finished leftover; `FileScanStore::Summary` prefers it. Verify: `test_datawriter` writes the file of a recording and of a recovered leftover and it reads back equal to timing+events; `test_record_session` checks WriteSummary comes after the last warning, also on Error; `test_file_scan_store` reads a summary file.

## 4. Reading a scan

- [x] 4.1 `ScanStore::Summary` and `FileScanStore::Summary`:
  - finding the timing and events files (the highest number);
  - the timing line reader (five keys);
  - the events reader for format 5 and format 6 headers;
  - pairing blind passages, including a stretch with no end.

  Verify: `test_file_scan_store` reads folders made by the real writers (a format 6 recording via `FileRecordingStorage`, a format 5 events file, an old folder without an events file, a folder without a timing file), and the timing reader matches `ImuTimeline::Report()` output.
- [x] 4.2 `Scans::Summary`: `bad_request`, `not_found`, `busy` (Recording or Finalizing of that folder). Verify: `test_scans` cases.

## 5. Phone command

- [x] 5.1 `scans.summary {"name"}` in `PhoneServer` (listed in `hello` with the other scans commands) and `EncodeScanSummary`:
  - `summary` | null, `events`, `events_recorded`;
  - `truncated` only when some are left out;
  - the 16 KiB cut in order.

  Verify: `test_protocol_codec` has an exact JSON example and the cut (an answer with 500 events stays ≤ 16384 bytes and `truncated` + listed = 500); `test_phone_server` covers the errors.
- [x] 5.2 `docs/phone-protocol.md`: the command, the answer with an example, the levels, `events_recorded`, `truncated`, the errors. Verify: the doc's example is the one the codec test checks.
- [ ] 5.3 Send the app agent the frozen contract and the commit; tell it when the dev board runs the build. Verify: the message is sent once 5.2 is final, and the app agent's questions are answered.

## 6. Docs and review

- [x] 6.1 Update the docs:
  - `docs/recording-format.md`: the format 6 row, the events file columns and kinds, the temp magic;
  - `docs/architecture.md`: the `EventLog` port, `RecordedEvents`, `ScanStore::Summary`;
  - `docs/manual.html`: files and where-table;
  - `CLAUDE.md`: format 6.

  Verify: each names format 6 and the command where it lists the others.
- [x] 6.2 Run ctest. Verify: all tests pass.
- [x] 6.3 Run a live test on the dev board: a recording over the local socket, then `scans.summary` for it and for an older scan. Verify: the answers match the files. (2026-12-09: dLidar-pityu-scan-0005, Ethernet pulled during the recording: `sensor_silent` with t 33.08 in events0005.tsv, summary0005.json and the answer; the format 3 scan "kanyar felső ág, folyt?" answers from its timing file, `events_recorded` false.)
- [x] 6.4 Run the architecture review. Verify: PASS recorded for the final commit. (Reviewed with livox-diagnostics: PASS recorded for 55401a8, which contains cf40d39; cf40d39 itself has no approval of its own.)

## Workflow follow-up

- Merge after the blind-passage branch; archive both changes together once the user has tested the app.
