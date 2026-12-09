# Proposal: blind-passage-warning

## Why

dMapper loses its position along a passage when no surface faces along the walking direction (a smooth tunnel, a straight corridor). A stretch walked only once cannot be repaired afterwards. The surveyor can fix it on site, by placing an object across the passage or by walking the stretch back, but only if the scanner warns while they are still there. dMapper's session has defined the measurement (`tools/blind_passage.py` in dMapper, commit 33a97e7b).

## What Changes

- A **blind-passage detector** runs during every recording on its own thread. Once per second of recording time it measures how well the surfaces in range constrain each direction:
  - it thins the mounted, filtered points into voxels;
  - it finds the flat pieces among them and their normals;
  - it builds the 3×3 scatter of those normals.

  When the weakest direction stays weak for a few seconds, a blind passage starts; when it stays strong again, the passage ends (hysteresis plus persistence).
- The detector **never affects the recording**. When it falls behind it skips a window, and it never blocks or changes the LAZ, the IMU CSV or any other recording file.
- **The scanner issues a warning and notifies the phone app.** A connected phone receives a `warning` event the moment a blind passage is decided, and another when it ends. How the app reacts is the app's decision. These warnings are never dropped from the phone's event queue. A phone that was disconnected, or missed events, learns of a stretch that is still open from `status.get`. The app agent gets the contract and a way to trigger a warning on purpose for testing.
- **Phone protocol details:** a blind passage is reported through the existing `warning` event, with two new kinds, `blind_passage` (start) and `blind_passage_end`. Both carry the values: event time, weak axis, readings, and the duration on the end. `status.get` reports a stretch that is still open, so a phone that reconnects learns of it. dLidar sends a short readable `text` as for every warning.
- **Recording format 5** (additive). Two new files in the scan folder, written while recording:
  - `eventsNNNN.tsv`: one row per blind-passage start and end;
  - `passageNNNN.tsv`: one row per 1 s window, with the readings, the counts and the time the window took.

  `timingNNNN.json` names the detector settings. The LAZ, the IMU CSV and every format 1–4 field stay as they are; only the format number changes. Both new files are `.tsv`, never `.csv`/`.las`/`.laz`, because dMapper reads those.
- **Settings:** `[blind_passage]` in `dlidar.toml`:
  - `enabled`;
  - which reading decides (`reading`: `l_min` or `ratio`; this is still open in dMapper's calibration);
  - voxel size, neighbourhood radius, minimum neighbours, flatness limit, minimum pieces, range limits;
  - start and end thresholds, persistence.

  Defaults are dMapper's frozen rule (2026-12-09, af54017c: on 50, off 100, persist 5, limit 30), replacing its drafts.
- **Offline replay tool:** `bin/blind_passage_replay lidarNNNN.laz` runs the same detector over a recorded LAZ and writes the same `passageNNNN.tsv` / `eventsNNNN.tsv`. It is used to match dMapper's reference row for row and to measure the cost on the Pi.

Nothing is **BREAKING**. Phone protocol v1 gains two warning kinds, one `status.get` field and optional fields in `warning` data. Clients ignore unknown kinds and fields, as the protocol's evolution rules require.

## Capabilities

### New Capabilities
- `blind-passage-warning`: detecting blind passages during a recording, the start and end events, their recording files (format 5) and their delivery to the phone.

### Modified Capabilities
None in `openspec/specs/`. The phone API's `warning` event and `status.get` are specified in the change `phone-link-core` (not yet archived); this change adds to them through its own capability and updates `docs/phone-protocol.md`.

## Impact

- **dMapper:** two new `.tsv` files in each scan folder, which dMapper ignores, since it reads only `.csv`/`.las`/`.laz`. The LAZ and the IMU CSV are unchanged except for the format number in the LAZ header (`system_identifier`) and in `timingNNNN.json`. The event times use the same zero as the LAZ point times and the IMU CSV, and the axes are the LAZ frame, so dMapper can read `eventsNNNN.tsv` later.
- **Phone app:** new warning kinds `blind_passage` / `blind_passage_end`, a `passage` object in their `data`, and `blind_passage` in `status.get`. The app agent gets the contract (`docs/phone-protocol.md`).
- **Code:**
  - domain: the pure detector, including a 3×3 symmetric eigen solver and a voxel hash;
  - application: the monitor thread, the recording's event path and a storage port method for the two files;
  - storage adapter: the TSV writers, format 5 and the points temp magic `dLptsv5`;
  - phone codec and server;
  - settings and `main.cpp`;
  - the new replay tool.
- **CPU:** one more thread during recording, on one of the Pi 5's 4 cores. Its cost is measured on the dev board (see the tasks).
- **Docs:** `docs/recording-format.md`, `docs/phone-protocol.md`, `docs/architecture.md`, `docs/manual.html`, `docs/livox_mid360s.md` (settings) and `CLAUDE.md`.
