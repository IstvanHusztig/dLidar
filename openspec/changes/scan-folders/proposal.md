# Proposal

## Why

All recordings land side by side in `~/PointCloudDump/` (`imu0001.csv`, `lidar0001.laz`, `imu0002.csv`, …), so the operator has to pick files by number, and dMapper, which reads every `.csv`/`.las`/`.laz` in the folder it is given, cannot be pointed at one scan without copying files first. With several scanners in use, a copied file also does not say which scanner made it. One folder per scan, named after the scanner, fixes both.

## What Changes

- Every recording goes into its own new subfolder of `~/PointCloudDump/`, created when the recording's files are created (once the sensor has started; a failed start still creates nothing): `<station>-scan-<nr>`, for example `dLidar-scan-0007/`.
- `<station>` is the scanner's name: the existing `[phone] name` setting, the name the scanner advertises over Bluetooth (default `"dLidar"`, already in the shipped `dlidar.toml`). No new key; characters that are unsafe in a folder name are replaced by `_`.
- `<nr>` is a 4-digit number, one above the highest number used so far in `~/PointCloudDump/` by any `*-scan-<nr>` folder (whatever station name it carries) or by any flat recording file of older builds, so numbers never repeat, even after a rename.
- Inside the folder the files keep their names, with NNNN = `<nr>`: `dLidar-scan-0007/lidar0007.laz`, `imu0007.csv`, `timing0007.json`, `packets0007.bin`, `packetstate0007.tsv` (and `points_temp0007.bin` while recording). File contents do not change.
- Recovery after a kill or power loss finishes a leftover `points_tempNNNN.bin` inside its scan folder, in place (the folder already separates it from the next recording). Leftovers of older builds directly in `~/PointCloudDump/` are still finished into `recovered_<time>/` as today. `--finalize` covers both.
- The status `location` (phone `status.get`/`state` event, console "Recording is in …") names the scan folder of the current or last recording, and `~/PointCloudDump/` before the first one.
- Replay tools (`replay_capture`, golden replay) keep the flat layout, so `tools/golden_replay.sh` comparisons against older revisions still work.
- **BREAKING (layout only):** scripts or users that expect the files directly in `~/PointCloudDump/` must look one level down. Existing flat recordings stay where they are.

## Capabilities

### New Capabilities
- `recording-layout`: where a recording's files are placed on disk: the per-scan folder, its name and number, recovery of leftovers, and the location reported to the output channels.

### Modified Capabilities
- `phone-ble`: the "Advertised name setting" requirement now also states that `[phone] name` names the scan folders.

## Impact

- Code: `src/adapters/storage/` (`recording_files.h`: folder name and numbering; `file_recording_storage.h` / `recording_writer.h`: open in a new scan folder; `recovery.cpp`: leftovers inside scan folders), `src/app/main.cpp` (passes the station name), `src/application/capture/record_session.h` (refreshes `location` after the storage opens). The domain and the ports keep their shape.
- Settings: none new; `[phone] name` gets a second use (docs and the `dlidar.toml` comment).
- Phone protocol: `location` now usually ends in the scan folder; the field and its type are unchanged (`docs/phone-protocol.md`).
- dMapper: file names, contents, units, axes and timestamps are unchanged (no recording format bump). dMapper is pointed at one scan folder, which holds exactly one LAZ/CSV pair; pointing it at `~/PointCloudDump/` itself no longer finds new recordings (it does not search subfolders).
- Docs: `docs/recording-format.md`, `docs/manual.html`, `docs/architecture.md`, `docs/phone-protocol.md`, `CLAUDE.md`, the `dlidar.toml` comment.
- Tests: `tests/adapters/storage/test_datawriter.cpp` (folder creation, numbering across names and legacy files, recovery in a scan folder), settings test for the name's second use, record-session test for the refreshed location. Golden replay stays byte-identical (flat mode).
