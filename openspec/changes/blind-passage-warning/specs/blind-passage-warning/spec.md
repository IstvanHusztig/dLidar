# Spec Delta

## Purpose

Warn the surveyor while still on site when the scanner walks a passage where no surface faces along it, so the stretch can be fixed then (an object placed across it, a second pass). Record when this happened so dMapper can find those stretches later.

## ADDED Requirements

### Requirement: Readings per second of recording
While a recording runs and `[blind_passage] enabled` is true, the scanner SHALL compute one reading per 1 s window of recording time (window `floor(t / 1 s)`, `t` as the LAZ point times). The reading SHALL use that window's points, as written to the LAZ (mounted frame, after the point filter), and follow dMapper's definition (`tools/blind_passage.py`):
- keep points with `min_range <= |p| <= max_range`;
- thin them to one centroid per voxel cube;
- for each centroid, take the centroids within `radius`, itself included. If there are at least `min_neighbours` and the smallest eigenvalue of their covariance divided by the sum is at most `flatness_max`, the centroid is a piece, and its normal is that smallest eigenvector;
- build `S = Σ n nᵀ` over the pieces, each counted once, with eigenvalues `l_min <= l_mid <= l_max`;
- the weak axis is the eigenvector of `l_min`, signed so that its largest component is positive.

A window with fewer than `min_pieces` pieces SHALL have no reading.

#### Scenario: Straight tube
- **WHEN** the points of a window lie on a long straight cylinder along X with nothing across it
- **THEN** that window's weak axis is within a few degrees of `(1, 0, 0)` and its `l_min` and ratio `l_min / l_max` are near 0

#### Scenario: Too few surfaces
- **WHEN** a window has fewer than `min_pieces` pieces
- **THEN** it has no reading and is logged as unread

### Requirement: Start and end of a blind passage
The scanner SHALL decide on the chosen reading, `[blind_passage] reading`: `l_min` or `ratio` (`l_min / l_max`).
- A blind passage SHALL start when every read window over `persist` seconds is below `on`.
- It SHALL end when every read window over `persist` seconds is at or above `off`, where `off` > `on`.
- Unread windows SHALL neither start, end nor interrupt a run.
- The event's time SHALL be the start of the first window of the persisting run. Its decision time SHALL be the end of the window that completed the persistence.
- An end SHALL carry the duration from the start's time to the end's time.
- A stretch still open when the recording stops SHALL be ended at the last window, with the note `recording_end`.

#### Scenario: Persisting low reading
- **WHEN** `persist` is 3 s and the readings of windows 10–12 are below `on` after window 9 was above it
- **THEN** a start is reported with time 10 s and decision time 13 s

#### Scenario: Short dip
- **WHEN** only windows 10 and 11 are below `on` and window 12 is above it
- **THEN** no start is reported

#### Scenario: Open at the stop
- **WHEN** the recording stops during a blind passage
- **THEN** an end is reported for the last window, with the note `recording_end` and its duration

### Requirement: Event values are means over the deciding windows
A start SHALL carry the mean of the deciding reading and the mean weak axis (the eigenvector of the largest eigenvalue of the sum of `a aᵀ`, largest component positive) over the deciding run's windows; an end over the stretch's read windows before its recovering run, or over the whole stretch when it ended by the limit or at the recording end.

#### Scenario: Start mean
- **WHEN** a start is decided by windows reading 2, 4 and 9
- **THEN** its value is 5

### Requirement: A blind passage is shown for at most `limit`
With `limit` > 0, a stretch SHALL end at the end of the first read window at which `limit` seconds have passed since its decision, with the note `limit`, and time and decision time both that window's end. Then no stretch SHALL start until every read window over `persist` seconds is at or above `off`, which re-arms the rule without an event.

#### Scenario: The limit
- **WHEN** `limit` is 30 s and a stretch decided at 42 s stays below `off`
- **THEN** it ends at 72 s with the note `limit`, and no new stretch starts until the reading has been at or above `off` for `persist` seconds

### Requirement: Readings equal dMapper's from the LAZ
The readings SHALL be computed from the coordinates as the LAZ stores them (0.1 mm grid), so the live detector, the replay and dMapper's `tools/blind_passage.py` give the same windows and events.

#### Scenario: dMapper's reference
- **WHEN** `blind_passage_replay` runs on dMapper's recordings 9, 3 and 4 with `on` 50, `off` 100, `persist` 5 and `limit` 30
- **THEN** `tools/compare_passage.py` finds every window's counts equal, its readings within 1e-6, and every event's times, note and means equal to dMapper's


### Requirement: The recording is never affected
The detector SHALL NOT block, delay or change the recording:
- When it is still busy with an earlier window, it SHALL skip windows and log them as dropped.
- The LAZ, the IMU CSV, `packetsNNNN.bin` and `packetstateNNNN.tsv` SHALL be byte-identical to a build without the detector, except for the recording format number.
- A failure of the detector SHALL end only the detector, with an error line in the log, never the recording.

#### Scenario: Slow detector
- **WHEN** a window takes longer than 1 s to compute
- **THEN** the windows that arrive meanwhile are logged as dropped and the recording keeps all its points

#### Scenario: Golden replay
- **WHEN** a packet log is replayed through this build and through the build before it
- **THEN** the LAZ points and the IMU CSV are identical

### Requirement: Warning events to the phone
The scanner SHALL report a start as the `warning` event with kind `blind_passage`, and an end with kind `blind_passage_end`. Both SHALL carry `text` (short, complete, readable) and `passage` with:
- `t` and `decided_t` (seconds on the recording's time), and `since`: the stretch's start time (on a start equal to `t`, on an end the start event's `t`), which pairs an end with its start;
- `axis` (`[x, y, z]`, unit vector in the LAZ frame);
- `reading` (the deciding reading: `l_min` or `ratio`, no other values), `value` (its mean over the deciding windows, as the event values requirement says);
- `l_min` and `ratio` (of the decision window);
- on an end also `duration` and, if any, `note`: `limit` (shown for `limit` seconds), `recording_end` (the recording stopped during the stretch) or `detector_stopped` (the detector failed during the stretch), no other values.

`status.get` SHALL return `blind_passage`: the open stretch's `passage` object, or `null`. It SHALL also return `blind_passage_monitor`: `true` while the scanner can report blind passages (detector enabled with thresholds, and not stopped by a failure during the current recording), otherwise `false`. `status.get` and every `progress` event SHALL carry `rec_t`: the recording time (seconds, same clock as `t`) of the newest point written, or `null` when no recording has points yet. Blind-passage warnings SHALL NOT take places in `status.get`'s `warnings` list, so they never push out the reason for an error.

#### Scenario: Phone notified
- **WHEN** a blind passage starts while a phone is connected
- **THEN** the phone receives `{"event":"warning",…,"data":{"kind":"blind_passage","text":…,"passage":{…}}}`

#### Scenario: Reconnect during a blind passage
- **WHEN** a phone connects during an open blind passage and sends `status.get`
- **THEN** `blind_passage` holds that stretch's values, and `warnings` does not contain it

#### Scenario: Older app
- **WHEN** an app that does not know the new kinds receives `blind_passage`
- **THEN** it can show the `text` as a generic warning (the protocol's evolution rules)

### Requirement: The phone app is notified
Every connected phone client SHALL receive the `blind_passage` warning within 1 s of the start's decision time, and `blind_passage_end` within 1 s of the end's decision time, over the socket and over Bluetooth (TX notification) alike. The scanner SHALL NOT drop these two kinds from a client's event queue, even when it drops other events. The data SHALL carry the kind (start or end), the axis, the values and, on an end, the duration, so the app needs no further request. How the app reacts is not part of this contract.

#### Scenario: Phone notified over Bluetooth
- **WHEN** a blind passage starts while the phone is connected over Bluetooth
- **THEN** the phone receives `blind_passage` within 1 s of the decision

#### Scenario: Busy event queue
- **WHEN** a client's event queue is full and other events are being dropped
- **THEN** the `blind_passage` and `blind_passage_end` warnings still reach that client, in order

#### Scenario: Phone was disconnected
- **WHEN** the phone reconnects during an open blind passage
- **THEN** `status.get` gives `blind_passage` with that stretch, so the app learns of it

### Requirement: Triggering a warning for app tests
The settings SHALL allow a blind-passage warning to be provoked on purpose, without code changes. With `on` set above any reading the detector can produce, every read window counts as blind, so a recording reports `blind_passage` after `persist` seconds. The protocol documentation SHALL give this recipe for app developers.

#### Scenario: App developer test
- **WHEN** the developer sets `on = 1000000000` and `off = 2000000000` and starts a recording with the sensor seeing any surfaces
- **THEN** the phone receives `blind_passage` about `persist` seconds after the start, and `blind_passage_end` with the note `recording_end` when the recording stops

#### Scenario: Not monitoring
- **WHEN** the settings give no `on` and `off`, and a phone sends `status.get`
- **THEN** `blind_passage_monitor` is `false`, so the app can tell this from "no blind passage"

#### Scenario: Detector fails during a stretch
- **WHEN** the detector fails while a blind passage is open
- **THEN** the phone receives `blind_passage_end` with `note` `detector_stopped`, and `blind_passage_monitor` turns `false` until the next recording

### Requirement: Recording files of format 5
A recording SHALL be format 5 and SHALL contain, in its scan folder:
- `eventsNNNN.tsv`: a header row, then one row per start and end, with the fields of the `passage` object;
- `passageNNNN.tsv`: a header row, then one row per window, with the window, its point, voxel and piece counts, `l_min`, `l_mid`, `l_max`, the ratio, the weak axis, the state, whether it was unread or dropped, and the milliseconds it took.

Each row SHALL be written whole and flushed when it is made, so the files survive a kill or power loss. With the detector disabled, both files SHALL hold only their header. `timingNNNN.json` SHALL name the detector's settings. Neither file SHALL use the extensions `.csv`, `.las` or `.laz`. Every field of formats 1–4 and the IMU CSV SHALL stay unchanged.

#### Scenario: Recording with a blind passage
- **WHEN** a recording has one blind passage
- **THEN** `eventsNNNN.tsv` holds a start row and an end row with the times and axis that were sent to the phone

#### Scenario: Older recording
- **WHEN** a format 4 recording is read
- **THEN** it has no events file, which means no detector ran, not that no blind passage occurred

### Requirement: Settings
`[blind_passage]` in the settings file SHALL accept:
- `enabled`;
- `reading` (`l_min` or `ratio`);
- `voxel`, `radius`, `min_neighbours`, `flatness_max`, `min_pieces`, `min_range`, `max_range`;
- `on`, `off`, `persist`, `limit`.

An unknown key or a bad value (for example `off <= on`, or a range or size that is not positive) SHALL stop the start with the line number, as for every setting. `on` and `off` SHALL be given together or not at all; without them the device's defaults SHALL apply: dMapper's frozen rule, `on` 50, `off` 100, `persist` 5, `limit` 30.

#### Scenario: Defaults
- **WHEN** `[blind_passage]` gives no `on` and `off`
- **THEN** a passage starts when `l_min` stays below 50 for 5 s and ends when it stays at or above 100 for 5 s

#### Scenario: Bad thresholds
- **WHEN** the settings give `on = 0.2` and `off = 0.1`
- **THEN** dLidar does not start and names the line

### Requirement: Offline replay of a recording
`bin/blind_passage_replay` SHALL run the same detector over a recording's LAZ with given settings. It SHALL write `passageNNNN.tsv` and `eventsNNNN.tsv` as a live recording would, except that it drops no windows. It SHALL print the time each window took.

#### Scenario: Matching dMapper's reference
- **WHEN** the replay runs on the reference recordings with dMapper's frozen settings
- **THEN** its windows and events match dMapper's reference output row for row, within the stated tolerances
