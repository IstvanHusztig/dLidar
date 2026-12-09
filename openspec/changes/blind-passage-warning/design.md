# Design

## Context

- `RecordSession` (`src/application/capture/record_session.h`) runs a recording on two threads.
  - The capture thread polls the sensor, and `ChunkAssembler` produces `SensorChunk`s. Their points are already mounted and filtered, with times relative to the recording's zero: the LAZ's points and times.
  - The writer thread hands the chunks to `RecordingStorage`.
- `DeviceEvents` / `EventHub` fan warnings out: the console synchronously, the phone asynchronously through a bounded queue.
  - A phone warning is `{kind, text}` (`DeviceWarning`).
  - `status.get` keeps the 16 newest warnings of the current recording.
  - `docs/phone-protocol.md` says warnings have no "cleared" event.
- The recording format may only add data. Format 4 is current; the points temp magic `dLptsv4` tells recovery which format to write.
- dMapper's reference is `tools/blind_passage.py` (dMapper commit 33a97e7b); its frozen settings and per-window outputs for recording 9, Livox 3 and Livox 4 follow after dMapper's calibration. It reads the LAZ, so its input is the LAZ's points: mounted, filtered, quantized to 0.1 mm.
- The Pi 5 has 4 Cortex-A76 cores. A recording uses about 2 threads (capture, writer), plus the SDK's and the phone's.

## Goals / Non-Goals

**Goals:**
- One reading per second, live, with the reference's math, so the same LAZ gives the same windows and events offline and live, apart from dropped windows.
- The app learns of a start and an end within about one window plus the persistence time.
- Zero effect on the recording's bytes and timing.

**Non-Goals:**
- Calibrating the thresholds (dMapper's session does that; dLidar takes the values as settings).
- Anything the app does with a warning: that is the app's decision.
- An LED pattern or a buzzer for blind passages.
- Rerunning the detector during recovery of an interrupted recording.
- Using the events for anything in the capture itself.

## Decisions

1. **Pure detector in the domain** (`src/domain/passage/`): `PassageWindow` and `ComputeReading(points, settings)` (voxel centroids → neighbours within `radius` from a hash grid with cell size `radius` → covariance per centroid → pieces → `S` → eigen), and `PassageTracker` (hysteresis plus persistence over the readings; it gives start and end events with their times). The 3×3 symmetric eigenproblems use cyclic Jacobi in `double`: accurate to rounding, with no new dependency. The alternative, Eigen or LAPACK, is a new dependency for one 3×3 solver. Both parts are testable without threads, the live path and the replay tool share them, and the architecture check keeps them free of the SDK and LASzip.

2. **Monitor thread in the application** (`src/application/capture/passage_monitor.h`). The capture thread passes each chunk's points (x, y, z, t), copied into a buffer the monitor owns, before the chunk is queued for the writer.
   - The monitor collects points into windows by `floor(t)`, and computes a window once a later window's point arrives.
   - At most one finished window waits while the monitor computes. When a second window finishes meanwhile, the waiting one is replaced and logged as dropped, so the newest window wins and the warning stays current.
   - The handoff is a mutex plus a swap of preallocated buffers: the capture thread never waits for the computation.
   - Rejected: reading the chunks on the writer thread, which would delay storage; and computing inline on the capture thread, which would delay `Poll()`.

3. **Live input is the unquantized points**; the replay tool's input is the LAZ (0.1 mm). The difference is at most 0.05 mm, which can move a point into another voxel in rare cases. The row-for-row test against dMapper's reference runs on the replay tool, where the input is identical. The live path is tested against the replay for the same recording, within a tolerance.

4. **Events go to the phone as warnings.**
   - `DeviceWarning` gets an optional `passage` (`PassageEvent`: `t`, `decided_t`, `axis`, `reading`, `value`, `l_min`, `ratio`, `duration`, `note`). The new `WarningKind`s are `BlindPassage` and `BlindPassageEnd`.
   - The codec writes `passage` into the `warning` data.
   - `PhoneServer` keeps the open stretch for `status.get` (`blind_passage`) and does not put blind-passage kinds into its 16-warning list, so they never push out the reason for an error.
   - The protocol text "no cleared event" gets the exception `blind_passage_end`.
   - The monitor thread publishes through the `EventHub`, which already takes publishes from two threads (capture and writer).
   - Console text:
     - start: `WARNING: blind passage along (x, y, z) since T s`;
     - end: `blind passage ended after D s`, with no `WARNING:` prefix, so the journal's level filter shows only starts as warnings.

5. **Delivery to the phone is never dropped.** The phone `Mailbox` drops the oldest events when 256 are waiting. The per-client queues in `PhoneServer` count drops (`dropped`). Both keep `blind_passage` and `blind_passage_end` like they keep the latest state: when a drop is needed, another event goes instead. These kinds are at most a few per minute, so they cannot fill a queue. Over Bluetooth the event is a TX notification, so it reaches the app as soon as the link sends it. Whether the app wakes in the background is the app's matter, and the contract says so. The latency target (decision + 1 s) is checked in the board test with the phone connected.
   - For app tests without a tunnel, the protocol doc gives the recipe `on = 1000000000`, `off = 2000000000`: every read window is then blind, so a start comes `persist` seconds into any recording and the end at its stop. No debug command is added. The app agent gets the contract (kinds, `passage`, `status.get`, the recipe) as soon as `docs/phone-protocol.md` is updated.

6. **Files through their own small port.** A `PassageLog` port has `AppendWindow` and `AppendEvent`. `RecordingStorage::OpenPassageLog()` creates it once the recording's files are open, and the monitor thread owns it. Rejected: running it through the writer thread's chunk queue; that couples to the storage path and makes the detector's rows wait behind slow chunk writes.
   - The adapter `FilePassageLog` writes `eventsNNNN.tsv` and `passageNNNN.tsv` with one `write()` per whole row, no fsync per row (the same practice as the IMU CSV).
   - Both files are created with their headers when the recording opens, also with the detector disabled, so format 5 always has them.
   - Numbers are written with fixed precision (`%.6f` for times, `%.9g` for eigenvalues), so offline and live rows compare as text.

7. **Format 5.** `kRecordingFormatVersion` = 5. The points temp magic becomes `dLptsv5`; v4, v3 and v2 stay readable, the same pattern as format 4. `timingNNNN.json` gets a `blind_passage` object with the settings and `enabled`. During recovery the passage files are left as written; an open stretch without an end row means "open until the recording end". `docs/recording-format.md` states this for dMapper.

8. **Settings:** `[blind_passage]` in `src/app/settings.h`, validated (`off > on`, positive sizes, `min_range < max_range`, `persist >= 1`), into `SessionConfig::passage`.
   - `enabled` defaults to true.
   - Until dMapper's frozen values arrived (2026-12-09, af54017c: the same window values, plus `on` 50, `off` 100, `persist` 5 and the 30 s `limit`, now the shipped defaults), the numbers were its drafts: `voxel = 0.10`, `radius = 0.30`, `min_neighbours = 8`, `flatness_max = 0.05`, `min_pieces = 50`, `min_range = 0.5`, `max_range = 20`, `persist = 3`, `reading = "l_min"`. `on` and `off` stayed unset in the defaults: with no thresholds the scanner logged readings and sent no events. The frozen values replaced the drafts (commits 4394784 and 7edf871).

9. **Replay paths stay deterministic.** `bin/replay_capture`, which `tools/golden_replay.sh` uses, disables the detector unless `--blind-passage` is given, so golden runs never contain machine-dependent timing columns. `bin/blind_passage_replay` (`src/app/`, on the same domain code) reads a LAZ through a new `laz_reader.cpp` in the storage adapter. It is the only other LASzip user next to `laz_encoder.cpp`.

## Risks / Trade-offs

- [The cost is too high on the Pi at 200k points/s] → A first estimate is 10k–30k centroids and about 30 neighbours each per window, so tens of milliseconds. It is measured with `blind_passage_replay` on the dev board and live (the `ms` column). If it is too slow, dropped windows show it, and `voxel`/`max_range` are the knobs. The recording is safe in any case.
- [Floating-point order differs from numpy] → Centroid sums and eigenvalues may differ in the last bits. The comparison uses tolerances: counts equal, eigenvalues within 1e-6 relative, axes within 1e-6. A threshold crossing exactly at a reading is reported as such, not treated as a failure.
- [False warnings with the draft thresholds] → Until 2026-12-09 no thresholds shipped; the frozen rule (on 50, off 100, persist 5, limit 30) is shipped since. dMapper measured 1 to 3 extra advisories per 4–6 min walk, mostly on stairs going down; the user accepted that.
- [A monitor exception] → It is caught in the monitor thread, which logs `ERROR: blind passage detector stopped: …` to the console and journal and stays off for the rest of that recording. The phone gets no warning for it, because the recording itself is fine.
- [The CPU load shifts timing in the capture] → The monitor thread runs at normal priority with no core pinning. The capture's own watchdogs (backlog, silent sensor) would show starvation, and the board test checks `storage_slow` stays absent.
