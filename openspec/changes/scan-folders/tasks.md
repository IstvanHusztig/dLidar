# Tasks

## 1. Scan folder naming and numbering

- [x] 1.1 Add `ScanFolderName(station, nr)`, `ParseScanNumber(name)` and `NextScanNumber(dir)` to `src/adapters/storage/recording_files.h` (design decision 3); verify with new cases in `tests/adapters/storage/test_datawriter.cpp`: the default name gives `dLidar-scan-0007`, `"Cave/Unit 2"` gives `Cave_Unit_2-scan-0012`, a leading `.` is replaced, numbering continues after flat `lidar0004.laz` (→ 5), after `dLidar-scan-0009` with a renamed station (→ 10), `recovered_*` folders are ignored, and an empty directory gives 1
- [x] 1.2 Add `ContinuousDataWriter::Open(dir, session)` (the existing `Open(dir)` keeps calling it with `NextSessionIndex(dir)`); verify that the existing datawriter tests pass unchanged and that a new test writes `imu0007.csv` with session 7

## 2. Storage in scan folders

- [x] 2.1 Give `FileRecordingStorage` an optional station name: `Open()` creates `<station>-scan-<nr>` (retries on `EEXIST`) and writes there; the disk-space checks still use the base directory; `Location()` gives the base before the first `Open()` and the scan folder from then on (decisions 1, 5); verify with a test that two `Open`/`Close` cycles make `dLidar-scan-0001/` and `-0002/` holding `lidar0001.laz`/`imu0001.csv` and `lidar0002.laz`/`imu0002.csv`, and that a storage without a station still writes flat
- [x] 2.2 Recovery: `RecoverLeftovers` also finishes leftovers inside scan folders in place, for `move_aside` true and false, after the flat recovery (decision 4); verify with a test that a `points_temp0003.bin` + `imu0003.csv` in `dLidar-scan-0003/` becomes `lidar0003.laz` in that folder with no `recovered_*` folder, that a flat leftover still goes to `recovered_<time>/`, and that the next `Open()` takes number 4
- [x] 2.3 Update `docs/recording-format.md` (layout section: the folder, the numbering, the unchanged file names; effect on dMapper: point it at a scan folder; no format version bump) and the storage part of `docs/architecture.md`; verify that the documented examples match the test's file names

## 3. Location in the recording use case

- [x] 3.1 `RecordSession::Run`: open the storage on the Run thread before the writer thread starts and before publishing Recording, then set `status_.location = storage_.Location()`; a failed open keeps today's StorageFailed → Error path (decision 5). Verify in `tests/application/test_record_session.cpp` with `MemoryStorage` returning a new location from `Open()`: the Recording, Finalizing and Idle events carry it, and the existing storage-failure scenario still ends in Error with no Recording state
- [x] 3.2 Update `docs/phone-protocol.md` (`location`: the scan folder of the current or last recording, the output directory before the first) and its examples; verify that the examples use a `…/PointCloudDump/dLidar-scan-NNNN/` path from Recording on

## 4. Composition root and settings docs

- [x] 4.1 `src/app/main.cpp`: pass `settings.phone.name` to `FileRecordingStorage`; verify with `./bin/dLidar --finalize` on a directory holding a scan-folder leftover (copied from a test fixture), which finishes it in place and exits 0
- [x] 4.2 Update the `[phone] name` comment in `dlidar.toml`, the settings and files sections of `docs/manual.html` (scan folders, recovery in place, older flat leftovers into `recovered_<time>/`) and `CLAUDE.md` (Runtime Assumptions: output layout); add the "name used without Bluetooth" case to `tests/app/test_settings.cpp` if the settings code changes; verify that `ctest --test-dir build --output-on-failure` passes, including `architecture`

## 5. Integration checks

- [x] 5.1 `tools/golden_replay.sh` against the branch base: every recording file and the console log are byte-identical (replay stays flat)
- [x] 5.2 On the dev board with the Mid-360S (`sudo systemctl stop dlidar` first): `./bin/dLidar --once`, stop after ~20 s; verify that `~/PointCloudDump/<name>-scan-<nr>/` holds `lidar<nr>.laz` and `imu<nr>.csv`, that the console names that folder, and that `tools/phone_client.py status.get` reports it as `location`
- [x] 5.3 Kill test: `kill -9` during a `--once` recording, start again; verify that the leftover is finished inside its scan folder and the new recording takes the next number

## Workflow follow-up

- Run the architecture-reviewer agent before pushing or merging.
- Archive the change after review (`/opsx:archive`), which syncs `recording-layout` and the `phone-ble` delta into `openspec/specs/`.
