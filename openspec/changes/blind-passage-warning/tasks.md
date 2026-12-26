# Tasks

## 1. Domain: readings and tracker

- [x] 1.1 `src/domain/passage/eigen3.h`: cyclic Jacobi for symmetric 3×3 in `double`, eigenvalues sorted with their vectors. Verify: `tests/domain/test_passage.cpp` checks random symmetric matrices against `A·v = λ·v` within 1e-12 and the diagonal and degenerate cases.
- [x] 1.2 `src/domain/passage/blind_passage.h`: `PassageSettings`, voxel centroids, the hash-grid neighbours within `radius`, pieces (`min_neighbours`, `flatness_max`), `S`, the weak axis with its sign rule, unread below `min_pieces`, range limits. Verify: tests on synthetic clouds. A cylinder along X gives an axis within 2° of X and `l_min` near 0; a cylinder with a wall across gives a clearly larger `l_min`; a sparse window is unread.
- [x] 1.3 `PassageTracker`: hysteresis `on`/`off`, `persist` over read windows, unread windows skipped, event time and decision time, the duration on the end, `recording_end` closing, no events without thresholds. Verify: tests for each scenario of the spec's "Start and end" requirement.

## 2. Application: monitor and ports

- [x] 2.1 `PassageLog` port (`src/application/ports/passage_log.h`: `AppendWindow`, `AppendEvent`) and `RecordingStorage::OpenPassageLog()`. `MemoryStorage` gains a memory version. Verify: it builds, and ctest `architecture` passes.
- [x] 2.2 `DeviceWarning` gains the optional `PassageEvent`, plus `WarningKind::BlindPassage` and `BlindPassageEnd`. Verify: the console prints the start as `WARNING: …` and the end without the prefix (console test).
- [x] 2.3 `PassageMonitor` thread: double buffer, window grouping by `floor(t)`, drop-and-log when busy, the final window and closing on stop, exceptions end only the monitor with an `ERROR:` line. Verify: `tests/application/test_passage_monitor.cpp` with a slow fake computation (drops logged, the capture never waits) and with a throwing one (the recording completes).
- [x] 2.4 Wire the monitor into `RecordSession`: fed by the capture thread before the queue, publishing to `EventHub`, logging to `PassageLog`, joined before finalizing. Verify: `test_record_session` with `FakeSensor` sees the start and end warnings and the rows in `MemoryStorage`, and the recorded chunks are unchanged.

## 3. Storage: format 5 files

- [x] 3.1 `FilePassageLog`: `eventsNNNN.tsv` and `passageNNNN.tsv` with headers at open, whole-row writes, fixed number formats. Verify: `test_datawriter` reads both files after a normal stop and after a kill (rows complete, headers present).
- [x] 3.2 Format 5: `kRecordingFormatVersion` = 5, temp magic `dLptsv5` with v4/v3/v2 still read, and the `blind_passage` settings object in `timingNNNN.json`. Verify: recovery tests for format 2–5 leftovers pass, and `tools/golden_replay.sh 723b327` differs only in the format number (timing.json, LAZ byte 83) plus the two new header-only files. `tools/verify_recording_format.py` passes.
- [x] 3.3 `laz_reader.cpp` (LASzip read, the second LASzip user in the adapter). Verify: a round trip of a test LAZ written by `laz_encoder` gives the same points and times.

## 4. Phone

- [x] 4.1 Codec: `passage` in `warning` data (with `since`), `blind_passage`, `blind_passage_monitor` and `rec_t` in `status.get`, `rec_t` in `progress`, the kinds `blind_passage` / `blind_passage_end`. Verify: `test_protocol_codec`, including the new examples in `docs/phone-protocol.md` (`TestDocumentExamples`).
- [x] 4.2 Never drop the two kinds: `Mailbox` and the per-client queues keep `blind_passage` / `blind_passage_end` when they drop events. Verify: `test_mailbox` and `test_phone_server` fill the queues past their limits, and both warnings still arrive in order, with `dropped` counting only other events.
- [x] 4.3 `PhoneServer`: tracks the open stretch, keeps blind-passage kinds out of `warnings`, and clears it on a new recording. Verify: `test_phone_server` covers start → `status.get` shows it, end → `null`, and 20 blind warnings never push out a `storage_failed`.

- [x] 4.4 Send the app agent the contract: the kinds, `passage`, `status.get` `blind_passage`, how a missed event is recovered (`status.get` after a reconnect or `dropped`), the test recipe `on = 1000000000` / `off = 2000000000`, and the commit. Verify: the message is sent once `docs/phone-protocol.md` is final, and the app agent's questions are answered.
- [x] 4.5 End to end on the dev board: with the test recipe in `dlidar.toml` and the phone connected over Bluetooth, start a recording. Verify: the phone (or `tools/phone_client.py` over the socket) receives `blind_passage` about `persist` s after the start and within 1 s of `decided_t`, then `blind_passage_end` with `recording_end` at the stop.

## 5. Settings and tools

- [x] 5.1 `[blind_passage]` in `src/app/settings.h` with validation and the draft defaults (no `on`/`off`), plus `dlidar.toml` comments. Verify: settings tests for each bad value (line number named), and an old file without the section still starts.
- [x] 5.2 `bin/replay_capture` keeps the detector off unless `--blind-passage` is given. Verify: golden replay stays deterministic (two runs of the same build compare equal).
- [x] 5.3 `bin/blind_passage_replay LAZ OUT_DIR [settings]`: writes the two files and prints ms per window. Verify: it runs on a Livox recording from `~/PointCloudDump` and prints a per-window table.

## 6. Match dMapper's reference (waits for its frozen settings and outputs)

- [x] 6.1 Put dMapper's frozen values into the defaults (`on`, `off`, `reading` and the rest). Verify: the settings test asserts them.
- [x] 6.2 Run `blind_passage_replay` on recording 9, Livox 3 and Livox 4, and compare row for row with dMapper's per-window tables and events (`tools/compare_passage.py`): counts equal, eigenvalues within 1e-6 relative, events equal. Verify: the script reports all three recordings matching.
  Done 2026-12-09 against dMapper af54017c (`reference/`): all 853 windows and 20 events of recordings 9, 3 and 4 match. Needed: double coordinates on the LAZ grid (`LazCoordinate`, float32 put boundary points in the other cube), the mean reading and axis of events, and the `limit` setting (30 s, note `limit`, re-arm).
- [x] 6.3 Live against replay: record (or replay with `replay_capture --blind-passage` at real speed) and compare `passageNNNN.tsv` with `blind_passage_replay` on the same LAZ. Verify: the windows not dropped agree within tolerance.

  **2026-12-26:** `blind_passage_replay` on the LAZ of the two recordings of 2026-12-26 (106 and 117 windows) equals the live `passageNNNN.tsv` in every window: counts, eigenvalues, ratio and state, difference 0.

## 7. Cost and field check on the dev board

- [ ] 7.1 Measure the ms per window of `blind_passage_replay` on the Pi 5 for the three recordings (median, p99), and the live `ms` column and drops during a 10 min recording. Verify: numbers in the change's notes, with no `storage_slow` warning and no dropped chunks.

  **2026-12-26, fails:** `blind_passage_replay` needs 99–107 ms per window (p99 140–153 ms), but live the detector is far slower: median 733 and 797 ms in the two short recordings, and 1208 ms (p99 1823 ms) in the 660 s forest recording, where 139 of 661 windows were dropped. The capture itself was not affected (no `storage_slow`, no lost packet). To do: make the live detector faster than its 1 s window, then measure again.
  **2026-12-26, fix built, not yet measured live:** the reading is now its own library `dlidar_passage`, always `-O2` (it was compiled into the `-O0` `main.cpp`), with flat tables instead of `std::unordered_map`. Same results as dMapper's tables for recordings 9, 3 and 4 (853 windows, 20 events, 0 differences; 9 again after the solver moved to `eigen3.cpp`). Replay: median 23 to 66 ms per window, with several running at once. The 660 s forest recording, replayed as the scanner runs it (`-O0` caller, another replay beside it): median 155 ms, longest 225 ms. All 661 windows give the same two events as the live recording with its 139 dropped windows. To do (later, user 2026-12-26): the `ms` column and the drops of a live 10 min recording; the fix is in `main` and `v27.1a` since 2026-12-26 (user's decision, before this check).
- [ ] 7.2 Board test with the user: a corridor walked toward and away from a board of known size at one end, with the size noted. Verify: the recording goes to dMapper's session for its threshold work; the warning start and end arrive on the phone within 1 s of their decision times.
- [ ] 7.3 Turning blurs the reading (found 2026-12-26). A window holds 1 s of points in the frame of the moving scanner. Test: each point rotated to the window's middle with the gyro of `imuNNNN.csv`, then the same computation, on the three recordings of 2026-12 (884 windows).
  - Standing nearly still (below 5 deg/s) nothing changes: `l_min` median ratio 1.02.
  - At 15 to 30 deg/s, normal for walking, the deskewed windows have 2.1 to 2.6 times as many flat pieces, and `l_min` is 0.36 to 0.49 of the recorded reading. So the shipped reading sees more structure along a passage than there is, and can miss or delay a warning.
  - No event changes in these recordings, but 49 of 106 and 59 of 117 windows of the two car park recordings change sides of a threshold (50 or 100).
  - Not shipped: the thresholds 50 / 100 were calibrated by dMapper on blurred windows, so deskewing alone would warn more often, by an unknown amount. Shipping it would also end the exact match with dMapper's reference.
  - **On the roadmap for later (user, 2026-12-26), not started.** Needed first: the `imu*.csv` of recordings 9, 3 and 4 in `~/dmapper_reference/` (only their LAZ files are there). Then: deskew those recordings, set the thresholds again against their known blind stretches, compare hits and false warnings with the shipped rule, and ask the user before changing it.

## 8. Docs

- [x] 8.1 `docs/recording-format.md` (format 5, both files, an open stretch at a crash), `docs/phone-protocol.md` (kinds, `passage`, `blind_passage`, the exception to "no cleared event"), `docs/architecture.md`, `docs/manual.html`, `docs/livox_mid360s.md` (settings), `CLAUDE.md`. Verify: the codec doc test passes, and the architecture review finds the docs in step.

  **2026-12-26:** the documents are in place and passed the architecture reviews.

## Workflow follow-up

- Architecture review (PASS) before the push; then confirm the contract to the phone app agent and the file format to dMapper's session.
