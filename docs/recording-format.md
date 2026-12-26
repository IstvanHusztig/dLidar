# dLidar recording format

What a dLidar recording contains, field by field, for each supported sensor: the Unitree L2 and the Livox Mid-360S. Where the sensors differ, the tables have a column per sensor. The Mid-360S values are produced by its adapter (`src/adapters/livox_mid360s/`); see `docs/livox_mid360s.md`. It is written for the dMapper side (odometry, mapping and the planned intensity normalization). Source references are `file:line` in this repo.

**Effect on dMapper:** every format so far only adds data. The files dMapper reads (`lidarNNNN.laz`, `imuNNNN.csv`) keep their names, standard LAS fields, units, axes, time base and CSV text; format 3 adds only header identification and `timingNNNN.json` keys, format 4 only Mid-360S diagnostics (a `timingNNNN.json` key and `packetstateNNNN.tsv` columns), format 5 two `.tsv` files about blind passages (which dMapper does not read) and a `timingNNNN.json` key. A Mid-360S recording has the same files, units, axes and timestamp rules as an L2 recording.

**Recording format versions** (`kRecordingFormatVersion`, `src/domain/recording/recording_info.h`):

| Version | What changed |
|---|---|
| 1 | Everything before the LAZ extra bytes. It is not written anywhere: a file with no `recording_format_version` key is format 1. |
| 2 | LAZ extra bytes (`range`, `raw_range`, `sample_index`, `packet_seq`, `alpha`, `theta`), `packetstateNNNN.tsv`, the sensor and software versions in `timingNNNN.json`, the format in the LAZ `generating_software`, and a header on `points_tempNNNN.bin`. **Additions only:** every format 1 field keeps its value, type and position. |
| 3 | The sensor that made the recording: `sensor_model` (and, when known, `imu_position_m`) in `timingNNNN.json`, the LAZ `system_identifier`, extra-byte descriptions from the sensor (names, types and layout unchanged), and the sensor id in the `points_tempNNNN.bin` header. **Additions only:** for the same L2 packets, every LAZ point record (standard fields and extra bytes), the IMU CSV and the packet log are identical to format 2. |
| 4 | The Mid-360S confidence diagnostics: `point_confidence_filter` in `timingNNNN.json` and nine columns appended to the Mid-360S `packetstateNNNN.tsv` (below); the points temp magic `dLptsv4\n` (same layout as format 3). **Additions only:** for the same L2 packets, every file is identical to format 3 except the version number in `timingNNNN.json` and the LAZ `generating_software` (checked with `tools/golden_replay.sh 12a41e6` and `tools/verify_recording_format.py`). |
| 5 | Blind passages (openspec `blind-passage-warning`): `eventsNNNN.tsv` and `passageNNNN.tsv` (below), `blind_passage` in `timingNNNN.json`; the points temp magic `dLptsv5\n` (same layout as format 3). **Additions only:** with the detector off (as `bin/replay_capture` runs by default), every file is identical to format 4 except the version number and the new `blind_passage` key in `timingNNNN.json` and the format digit in the LAZ `generating_software` (byte 83), and the two new files hold only their header (checked with `tools/golden_replay.sh 723b327` and `tools/verify_recording_format.py`). The detector only reads the points: the LAZ, the IMU CSV and every other file are the same with it on. |
| 6 | Every warning and error of the recording (openspec `scans-summary`): `eventsNNNN.tsv` gets a row for each, and two columns `level` and `text` appended to every row (below); the new `summaryNNNN.json` (below); the points temp magic `dLptsv6\n` (same layout as format 3). **Additions only:** every file is identical to format 5 except the version number in `timingNNNN.json`, the format digit in the LAZ `generating_software` (byte 83) and the header line of `eventsNNNN.tsv` (checked with `tools/golden_replay.sh 1b045e9` and `tools/verify_recording_format.py`). Within format 6, recordings whose `timingNNNN.json` has `blind_passage.limit_s` (since commit 4394784, 2026-12-09) carry dMapper's means as an event's `value` and axis and may end a passage by the limit; older ones carry the decision window's values and have no limit. |

Each sensor adapter describes its recordings with a `RecordingProfile` (`src/domain/recording/recording_profile.h`): sensor id, `sensor_model`, LAS system identifier, extra-byte descriptions and packetstate header. The L2's is `l2::kRecordingProfile` (`src/adapters/unitree_l2/l2_packet_state.h`), sensor id 1.

## Files of a recording

Each recording of the device is in its own folder `/home/$USER/PointCloudDump/<station>-scan-<nr>/`, for example `dLidar-scan-0007/`:

- `<station>` is the scanner's station name, the `[phone] name` setting (the name it advertises over Bluetooth, default `dLidar`). Every character other than a letter, a digit, `-`, `_` or `.` becomes `_`, and so does a leading `.` (`"Cave/Unit 2"` gives `Cave_Unit_2-scan-0012`).
- `<nr>` is the scan number, at least 4 digits: one above the highest number used in `PointCloudDump/` by any `*-scan-<nr>` folder (whatever its station name) or by a flat recording file of an older build, so renaming the station does not restart the numbering (`NextScanNumber`, `ScanFolderName`, `src/adapters/storage/recording_files.h`). Only folders of that pattern count: when the highest-numbered scan is renamed to another name or deleted (the phone's `scans.rename` / `scans.delete`), its number is free again and the next scan may take it, so two folders can hold a `lidar0007.laz`. Folder names never repeat.
- The folder is created with the files, once the sensor has started; a failed start leaves no folder.

The files in the folder share the session number NNNN = `<nr>`, so a file copied out of its folder still names its scan. Recordings of builds before the scan folders are directly in `PointCloudDump/`, numbered by the next free number (`NextSessionIndex`); they stay there. The replay tools (`replay_capture`, `tools/golden_replay.sh`) still write flat. The layout is not part of the recording format: the format version did not change with it.

| File | Since | Content |
|---|---|---|
| `lidarNNNN.laz` | 1 | Point cloud (see below). |
| `imuNNNN.csv` | 1 | IMU samples. **Unchanged in formats 2 to 6.** |
| `timingNNNN.json` | 1 | How the times were made, plus the recording keys (formats 2 to 6). |
| `packetsNNNN.bin` | 1 | Arrival time and sensor stamp of every packet (diagnostics, `bin/replay_packets`). Unchanged. |
| `packetstateNNNN.tsv` | 2 | One row per point packet with the sensor's own diagnostics columns (L2: state, calibration and angle parameters; Mid-360S: see below). |
| `eventsNNNN.tsv` | 5 | Blind passages: one row per start and end (see below); from format 6 every warning and error of the recording. |
| `passageNNNN.tsv` | 5 | The blind-passage detector: one row per second of recording time (see below). |
| `summaryNNNN.json` | 6 | The scan's summary and its warnings and errors, written when it is saved (see below). |
| `points_tempNNNN.bin` | 1 | Exists only while recording and saving; the crash-recovery source of the LAZ. Deleted once the LAZ is stored on the card, so a folder with a LAZ and without this file holds a finished recording (`docs/recordings-download.md`). |

dMapper reads every `.csv`, `.las` and `.laz` in the folder it is given, so a recording has no other file with those extensions; point it at one scan folder (it holds exactly one LAZ/CSV pair). dMapper does not search subfolders, so `PointCloudDump/` itself has no new recordings for it. A recording interrupted by a kill, crash or power loss is finalized on the next start (or with `--finalize`) inside its scan folder; one of an older build directly in `PointCloudDump/` goes into `recovered_<time>/` with all its files (in place with `--finalize`).

## `lidarNNNN.laz`

LAS 1.2, point format 1, written through the LASzip DLL API (`WriteLazChunk`, `src/adapters/storage/laz_encoder.cpp`).

### Header

| Field | Value | Since |
|---|---|---|
| version / point format | 1.2 / 1 (`laz_encoder.cpp`) | 1 |
| point record length | 28 in format 1; **48** in format 2 (28 + 20 extra bytes) | 2 |
| scale x/y/z | 0.0001 (`laz_encoder.cpp`) | 1 |
| offset x/y/z | 0 (the LASzip default) | 1 |
| `number_of_point_records` (legacy 32-bit) | the point count | 1 |
| `number_of_points_by_return[0]` | the point count (every point has `return_number` 0, which doesn't match) | 1 |
| `global_encoding` | 1. This claims adjusted standard GPS time, but `gps_time` is not GPS time; see below. | 1 |
| `file_source_ID` | 4711 | 1 |
| `generating_software` | format 1: `LASzip DLL 3.4 r4 (231020)`; from format 2: **`dLidar recording format N`** with the format the recording was made in (`laz_encoder.cpp`) | 2 |
| `system_identifier` | format 3: the sensor's `RecordingProfile::las_system_identifier`, **`Unitree L2`** or **`Livox Mid-360S`**; empty before | 3 |
| VLRs | format 2: the standard Extra Bytes VLR (LASF_Spec, record 4), plus LASzip's own | 2 |

### Standard point fields (same in formats 1, 2 and 3)

| Field | Value | Source |
|---|---|---|
| X, Y, Z | The sensor frame remapped by the configured mount (`mount` in the settings; +X front, +Y left, +Z up. Defaults: Mid-360S `"+Z +X +Y"`: x = orig_z, y = orig_x, z = orig_y; L2 `"+Z +Y -X"`: x = orig_z, y = orig_y, z = −orig_x). No other rotation and no lever arm. L2: its calibrated point model. Mid-360S: its Cartesian mm values / 1000. | `l2::ParsePoints`, Mid-360S `ParsePoints`, `CaptureTiming` |
| `intensity` | The raw 0–255 byte as sent (`intensities[j]`), not scaled. It goes byte → float → U16. | `l2::ParsePoints`, `laz_encoder.cpp` |
| `gps_time` | Seconds since the zero, which is the sensor stamp of the first point packet with points: `(stamp − zero)/1e9 + j·time_increment`. The packet stamp is the time of its first point. Mid-360S: the step is `time_interval·100 ns/(dot_num−1)`. The IMU `timestamp` column uses the same clock and zero, in ns. | `l2::ParsePoints`, Mid-360S `ParsePoints`, `laz_encoder.cpp` |
| `user_data` | Always 1 (the hard-coded `ring`). It carries no information. | `l2::ParsePoints`, `laz_encoder.cpp` |
| classification, point_source_ID, return_number, number_of_returns, scan_angle_rank, flags | Never set: always 0. | — |

Which points are written:
- **L2:** a point is dropped if `ranges[j]` is 0, if it is outside the packet's `range_min`/`range_max`, if the range is below 0.1 m or above 100 m, or if the intensity is below 5 (`l2::kDefaultFilter`, applied in `l2::ParsePoints` and again by `CaptureTiming`).
- **Mid-360S:** a point is dropped if its range is below 0.1 m (the blind zone) or above 100 m; no intensity floor. With `drop_low_confidence = true` also the points the `confidence_policy` rejects by their tag: `legacy` (the default for settings without a policy) low glued objects or rain/fog/dust; `low` (the shipped `dlidar.toml`) low in any of the three fields; `strict` also medium in any field. The policy used is `point_confidence_filter` in `timingNNNN.json` (from format 4).

### Extra bytes (from format 2)

These are stored in the record after the 28 standard bytes, in this order, and are described by the standard Extra Bytes VLR (`kLazExtraAttributes` and `PackLazExtraBytes`, `src/adapters/storage/laz_encoder.cpp`). Readers that don't use extra bytes see the format 1 fields unchanged. laspy 2.7 lists them by name and type (verified). Other readers of the standard VLR (PDAL, LAStools, CloudCompare) should do the same, but that was not tested.

| Name | Type | Byte | Unit | Meaning | Set at |
|---|---|---|---|---|---|
| `range` | float32 | 0 | m | The corrected range used for xyz: `range_scale * (ranges[j] + range_bias)`, as a float32 computed exactly as in the parser. | `l2::ParsePoints` |
| `raw_range` | uint16 | 4 | mm | `ranges[j]` as sent by the L2. | `:337` |
| `sample_index` | uint16 | 6 | — | `j`, the index of the point in its packet (0..`point_num`−1, 0..299 on the L2). Filtered points leave gaps, but the remaining points keep their own `j`. | `:338` |
| `packet_seq` | uint32 | 8 | — | The packet's `info.seq`. On the L2 it wraps at 1024 (measured). Use it with `packetstateNNNN.tsv`. | `:336` |
| `alpha` | float32 | 12 | rad | The alpha angle used for the point: `angle_min + alpha_angle_bias`, plus `angle_increment` once per sample, accumulated in float32 exactly as in the parser. | `:258, 334` |
| `theta` | float32 | 16 | rad | The theta angle used for the point: `com_horizontal_angle_start + theta_angle_bias`, plus `com_horizontal_angle_step` per sample, accumulated in float32 as in the parser. Not wrapped to [0, 2π). | `:260, 335` |

Their meaning on the **Mid-360S** (same names, types and bytes; descriptions from its `RecordingProfile`):

| Name | Unit | Meaning on the Mid-360S |
|---|---|---|
| `range` | m | Distance of the point from the sensor origin, `|xyz|` in the sensor frame, from the Cartesian mm values. |
| `raw_range` | mm | The same distance rounded to mm, saturated at 65535. |
| `sample_index` | — | `i`, the index of the point in its packet (0..95). |
| `packet_seq` | — | `frame_cnt << 16 | udp_cnt` of the packet, as sent. `udp_cnt` restarts every frame. |
| `alpha` | rad | Azimuth in the sensor frame, `atan2(y, x)`. |
| `theta` | rad | Elevation in the sensor frame, `atan2(z, hypot(x, y))`. |

- **Scale/offset:** LASzip's `laszip_add_attribute` always sets the scale and offset option bits. dLidar passes scale 1 and offset 0 for every attribute, so the values are the stored numbers in the units above. Readers that honour scale (laspy) return the integer attributes as floats of the same value.
- **Beam direction in the sensor frame (L2):** `orig = (cosθ·A − sinθ·B, sinθ·A + cosθ·B, C + a_axis_dist)` with `A = (−cosβ sinξ + sinβ cosξ sinα)·r + b_axis_dist`, `B = cosα cosξ·r`, `C = (sinβ sinξ + cosβ cosξ sinα)·r`. Here α = `alpha`, θ = `theta`, r = `range`, and β, ξ, a, b come from the point's packet row in `packetstateNNNN.tsv` (`l2::ParsePoints`). The vertical mount remap above then turns `orig` into X/Y/Z. `|xyz|` differs from `range` by at most `hypot(a_axis_dist, b_axis_dist)`.
- **Matching a point to its packet row:** points are written packet by packet in arrival order. A new packet starts where `packet_seq` changes or `sample_index` does not increase. `gps_time = stamp_ns/1e9 + sample_index·time_increment` holds exactly with that row's `stamp_ns` and `time_increment`.
- **Size:** the extra bytes compress much less than the standard fields. A replay of 190 s grew from 46 MB (format 1) to 109 MB (format 2).

## `packetstateNNNN.tsv` (from format 2)

The columns are the sensor's own (its `RecordingProfile::packet_state_header`). The Mid-360S's are listed in `docs/livox_mid360s.md`; read the columns by their header names.

**Mid-360S columns appended in format 4**, after its nine format 3 columns, in this order: `rejected_confidence`, `low_glue`, `low_dust`, `low_other`, `medium_glue`, `medium_dust`, `medium_other`, `header_reserved_hex`, `tags_hex`. `low_confidence` keeps its format 3 meaning (low glued objects or rain/fog/dust). The category counts can overlap; `rejected_confidence` is the union the active policy rejected, counted **before** the range and intensity filter, not the total of discarded points. Counts and tags describe the unfiltered Cartesian-high packet; other point types have zero counts and `tags_hex` `-` (as an empty packet). `tags_hex` has two lowercase hex digits per sample, indexed by `sample_index`; pair `packet_seq` with the stamp where counters wrap. `header_reserved_hex` keeps all twelve reserved header bytes (24 hex digits). These columns add about 0.4 MB/s to the TSV at the Mid-360S point rate. With filtering on, the LAZ has fewer points; the coordinates of rejected points cannot be recovered from the tags, so record with filtering off for a baseline.

The L2's:

Tab-separated, one header line, then one row per point packet received while recording, in arrival order. Packets that contributed no point are included. The rows are built by `MakePointPacketState` / `AppendPacketStateRow` (`src/adapters/unitree_l2/l2_packet_state.h`) for every point packet `UnitreeL2Sensor::Poll` returns, taken at each chunk with the recording zero. Floats are printed with 9 significant digits, which gives back the received float32 exactly. Integers are exact. A partial last row from a crash is cut off by recovery (`src/adapters/storage/recovery.cpp`).

Units and meanings come from the vendor's protocol header (`src/adapters/unitree_l2/vendor/unitree_lidar_protocol.h`). Where Unitree documents no unit, the column says "undocumented".

| Column | Unit | Meaning |
|---|---|---|
| `stamp_ns` | ns | The packet stamp minus the recording zero, on the same clock and zero as LAZ `gps_time` (×1e9) and the IMU `timestamp`. It is the time of the packet's first point (`j = 0`). |
| `l2_stamp_ns` | ns | The packet stamp as sent (`info.stamp`), absolute L2 clock. `stamp_ns = l2_stamp_ns − zero_l2_ns` (`timingNNNN.json`). |
| `seq` | — | `info.seq` (= LAZ `packet_seq`). It wraps at 1024 on the L2. A step of n > 1 (mod 1024) means n−1 lost point packets. |
| `point_num` | — | Points in the packet (300 on the L2). |
| `time_increment` | s | Time between consecutive points. |
| `scan_period` | s | As sent. |
| `range_min`, `range_max` | m | The packet's valid range limits (points outside are dropped). |
| `apd_temperature` | undocumented (°C likely) | `LidarInsideState`. |
| `apd_voltage` | undocumented (V likely) | `LidarInsideState`. |
| `laser_voltage` | undocumented (V likely) | `LidarInsideState`. |
| `imu_temperature` | undocumented (°C likely) | `LidarInsideState`. |
| `dirty_index` | undocumented | `LidarInsideState`. The SDK's "dirty percentage" is derived from it. |
| `packet_lost_up`, `packet_lost_down` | undocumented | `LidarInsideState`. |
| `sys_rotation_period`, `com_rotation_period` | undocumented (integer) | `LidarInsideState`: "up" and "down" motor rotation periods. |
| `range_scale` | 1 | Calibration: range [m] = `range_scale · (raw + range_bias)`. |
| `range_bias` | mm | Calibration. |
| `a_axis_dist`, `b_axis_dist` | m | Calibration: axis offsets of the sensor model. |
| `theta_angle_bias`, `alpha_angle_bias` | rad | Calibration: added to the scan angles. |
| `beta_angle`, `xi_angle` | rad | Calibration: mirror/axis tilt angles of the sensor model. |
| `angle_min`, `angle_increment` | rad | Alpha of the first sample and its per-sample step. |
| `com_horizontal_angle_start`, `com_horizontal_angle_step` | rad | Theta of the first sample and its per-sample step. |

The unit labels "likely" are guesses from the field names. The values are as sent.

## `timingNNNN.json`

All format 1 keys are unchanged (including its own `"format_version": 1`, the version of the timing report). Keys with `l2` in their name (`zero_l2_ns`, `imu_period_ns_l2`, `map_l2_per_host_ppm`) mean the sensor's own clock, whichever sensor recorded; the names are kept for older tools. Formats 2 and 3 add these keys at the top (`AddRecordingInfo`, `src/domain/recording/recording_info.h`; the versions are queried by the sensor at start-up, e.g. `LiveL2Source::Prepare`):

| Key | Since | Value |
|---|---|---|
| `recording_format_version` | 2 | The format: 2, 3, 4 or 5 |
| `blind_passage` | 5 | The blind-passage detector's settings: `{"enabled", "reading", "voxel_m", "radius_m", "min_neighbours", "flatness_max", "min_pieces", "min_range_m", "max_range_m", "thresholds" ({"on", "off"} or null: readings only), "persist_s", "limit_s" (added after format 6 without a new version: readers ignore keys they do not know), "window_s"}` (`PassageSettingsJson`, `src/domain/passage/blind_passage.h`). |
| `point_confidence_filter` | 4 | Mid-360S only: the confidence policy used, `off`, `legacy`, `low` or `strict`. |
| `sensor_model` | 3 | `"unitree_l2"` or `"livox_mid360s"`. |
| `imu_position_m` | 3 | Only if the sensor knows it (the Mid-360S does, the L2 does not): `[x, y, z]`, the IMU's position relative to the LiDAR origin in m, in the output frame (after the mount), 5 decimals. |
| `lidar_firmware_version` | 2 | From `getVersionOfLidarFirmware`, polled for up to 3 s before recording. `"unknown"` if the L2 sent no version packet in that time. |
| `lidar_hardware_version` | 2 | From `getVersionOfLidarHardware` (up to 1 s), or `"unknown"`. |
| `sdk_version` | 2 | From `getVersionOfSDK` (falls back to `unitree_lidar_sdk_VERSION`, 2.0.4). |
| `work_mode` | 2 | L2: the value sent with `setLidarWorkMode` (`work_mode` in the settings, default 0). −1 if the sensor has none. |

Two format 1 keys are part of the contract with programs that download recordings (`docs/recordings-download.md`), so they keep their names, types and meaning:

| Key | Value |
|---|---|
| `epoch_offset_ns` | Integer, ns: `timestampUnix − timestamp` of the IMU CSV, that is the Unix time of the recording's zero by the Pi's clock. It identifies the recording. |
| `span_s` | The recording's length in s. |

## `eventsNNNN.tsv` and `passageNNNN.tsv` (from format 5)

The blind-passage detector (openspec `blind-passage-warning`, after dMapper's reference `tools/blind_passage.py`): in a smooth tunnel or a straight corridor no surface faces along the passage, and odometry cannot hold its position along it. During the recording, per 1 s window of recording time (`floor(t)`, `t` the LAZ `gps_time`), it takes that window's points as written to the LAZ (mounted frame, after the point filter, coordinates on the LAZ's 0.1 mm grid as a reader gets them back: `LazCoordinate`), keeps those with `min_range <= |p| <= max_range`, thins them to one centroid per `voxel` cube, makes a centroid a flat piece when the centroids within `radius` (itself included) are at least `min_neighbours` and the smallest eigenvalue of their covariance is at most `flatness_max` of the sum, and sums `S = Σ n nᵀ` over the pieces' normals. Its eigenvalues `l_min <= l_mid <= l_max` say how well the surfaces constrain each direction; the eigenvector of `l_min` (largest component made positive) is the weak axis, in a blind passage its direction. A window with fewer than `min_pieces` pieces has no reading. A blind passage starts when the deciding reading (`l_min` or `ratio` = `l_min / l_max`) stays below `on` for `persist` read windows, and ends when it stays at or above `off` for `persist` read windows; unread or dropped windows neither start, end nor interrupt a run. The settings are in `timingNNNN.json` (`blind_passage`).

The detector runs on its own thread and never changes what is recorded: when it is still busy with a window, the next one waits; a newer one replaces the waiting one, which is logged as `dropped`. Both files are tab-separated with a header line, created with the recording (header only when the detector is off or finds nothing and, from format 6, no other warning is raised). Each row is written whole when it is made, so a kill or power loss leaves whole rows; a recovered recording keeps them as they are, and a start without an end means "open until the recording stopped". dMapper reads neither (only `.csv`/`.las`/`.laz`).

**`eventsNNNN.tsv`**, one row per start and end:

| Column | Unit | Meaning |
|---|---|---|
| `kind` | — | `start` or `end` |
| `t` | s | Recording time (the LAZ `gps_time` clock): the start of the first window of the persisting run (6 decimals) |
| `decided_t` | s | When it was decided: the end of the window that completed the persistence |
| `since` | s | The stretch's start: `t` on a start, the start's `t` on an end |
| `axis_x`, `axis_y`, `axis_z` | — | The mean weak axis over the windows `value` averages (the passage's direction; the eigenvector of the largest eigenvalue of `Σ a aᵀ`, largest component positive), unit vector in the LAZ frame |
| `reading` | — | `l_min` or `ratio` |
| `value` | per reading | The deciding reading's mean (9 significant digits): on a start over the deciding run's windows, on an end over the stretch's windows before the recovered run (an end by `limit`, at the recording end or by a detector failure: the whole stretch) |
| `l_min`, `ratio` | — | Both readings of the decision window |
| `duration` | s | End rows: `t − since`; empty on a start |
| `note` | — | End rows that ended without the surfaces coming back: `limit` (open for `limit` s since its decision; `t` = `decided_t` = the end of the window that reached it; then no start until the reading is at or above `off` for `persist` windows), `recording_end` (the recording stopped first; `t` = the end of the last window) or `detector_stopped` (the detector failed); else empty |
| `level` | — | From format 6: `warning` or `error` (`Level`, `src/application/ports/device_events.h`; start and end rows: `warning`) |
| `text` | — | From format 6: the warning's text as the phone and the log get it, tabs and line breaks made spaces, at most 1024 bytes (cut on a UTF-8 boundary) |

From format 6 the file also has a row for every other warning and error raised while the recording's files exist, in the order raised, from any of the recording's threads (`RecordedEvents`, `FileEventLog`): `kind` is the warning's name as the phone protocol spells it (`lens_dirty`, `storage_slow`, `storage_low_space`, `storage_failed`, `sensor_silent`, `recording_failed`, `blind_passage_failed`, `sensor_fault` and `sensor_warning` (openspec `livox-diagnostics`: the sensor reports a fault, level `error`, or a warning, level `warning`, of its own; new kinds, not a new format, so the version stays 6 and readers skip kinds they do not know)), `t` the recording time when it was raised (the newest point's time, 6 decimals; empty before the first point), the passage columns empty, then `level` and `text`. Warnings before the files exist (the sensor did not start, the files could not be opened) have no file. A row the disk does not take is lost; the recording goes on.

These are the values the phone gets in its `blind_passage` / `blind_passage_end` warnings (`docs/phone-protocol.md`).

**`passageNNNN.tsv`**, one row per window with points, in window order:

| Column | Unit | Meaning |
|---|---|---|
| `window`, `t` | —, s | `floor(t)` of its points, and its start time |
| `points` | — | Points of the window |
| `in_range`, `voxels`, `pieces` | — | Points within the range limits, voxel centroids, flat pieces; empty for a dropped window |
| `status` | — | `read`, `unread` (fewer than `min_pieces` pieces) or `dropped` (skipped while the detector was busy) |
| `l_min`, `l_mid`, `l_max` | (voxel-dependent, about pieces) | Eigenvalues of `S` (9 significant digits); empty unless `read` |
| `ratio` | — | `l_min / l_max`; empty unless `read` |
| `axis_x`, `axis_y`, `axis_z` | — | The weak axis; empty unless `read` |
| `blind` | — | 1 inside a blind passage after this window, else 0 |
| `ms` | ms | The time the window took to compute; empty for a dropped window |

`bin/blind_passage_replay lidarNNNN.laz out_dir` writes the same two files from a LAZ, without dropping windows (its input is the LAZ's 0.1 mm coordinates, as the live detector's). `tools/compare_passage.py passageNNNN.tsv eventsNNNN.tsv windows.csv events.csv` compares them with dMapper's `tools/blind_passage.py` output (reference in `openspec/changes/blind-passage-warning/reference/`, dMapper af54017c): its three recordings match in every window and event.

## `summaryNNNN.json` (from format 6)

The scan's summary (openspec `scans-summary`), written when the recording is saved, after its last warning, also when it ended in Error; for a recording interrupted by a kill, crash or power loss, by the start-up recovery once it is finished. It is derived from `timingNNNN.json` and `eventsNNNN.tsv` (`BuildScanSummary`, `src/adapters/storage/summary_file.cpp`) and written under a temporary name, fsynced and renamed, so it is whole or absent. The phone's `scans.summary` answers from it (`docs/phone-protocol.md`), with the same field names:

```
{
  "recording_format_version": 6,
  "summary": {"imu_mode": "sensor", "decision": "…", "imu_in": 6934, "imu_out": 6934, "lost_samples": 0},
  "events_recorded": true,
  "events": [
    {"t": 12, "level": "warning", "kind": "lens_dirty", "text": "WARNING: lens dirty percentage = 7.5 % …"},
    {"t": 30, "level": "warning", "kind": "blind_passage", "text": "WARNING: blind passage along …", "passage": {"t": 30, "decided_t": 33, "since": 30, "axis": [0.98, 0.1, 0.05], "reading": "l_min", "value": 3.25, "l_min": 3.25, "ratio": 0.004, "duration": 11, "note": "recording_end"}}
  ]
}
```

`summary` holds `imu_time_source` (as `imu_mode`; `undecided` possible), `decision`, `imu_samples_in`, `imu_samples_out` and `lost_samples` of the timing file, or `null` without one. `events` is the events file read in order, a blind passage's start and end joined into one entry at the start (`duration` `null` without an end). `t` is `null` before the first point. Numbers are written with the shortest text that reads back exactly. dMapper does not read it (`.json`).

## `imuNNNN.csv` (unchanged)

Space-separated, with the header `gyroX gyroY gyroZ accX accY accZ imuId timestamp timestampUnix`. Gyro in rad/s and acceleration in g, with the same axis remap as the points. `imuId` is 0. `timestamp` is ns on the sensor's clock with the same zero as the LAZ `gps_time`. `timestampUnix = timestamp + a constant per recording`. Each row is one IMU sample with its own sensor stamp (L2 about 890 Hz, Mid-360S 200 Hz); nothing is resampled. See `docs/imu_lidar_time_alignment.md`.

## `points_tempNNNN.bin` (crash recovery)

- **Formats 4, 5 and 6:** as format 3 with the magic `dLptsv4\n` / `dLptsv5\n` / `dLptsv6\n` (`kPointsTempMagicV4` / `kPointsTempMagicV5` / `kPointsTempMagic`).
- **Format 3:** a 16-byte header: the magic `dLptsv3\n`, the record size as uint32 (48), and the sensor id as uint32 (`kPointsTempMagicV3`, `WritePointsTempHeader`, `src/adapters/storage/recording_files.h`). Then raw 48-byte `PointRecord` records (`src/domain/recording/point_record.h`).
- **Format 2:** the same with the magic `dLptsv2\n` and 4 zero bytes in place of the sensor id.
- **Format 1** (older builds): no header, raw 32-byte records (`PointDLidarV1`).

`DetectPointsTempLayout` (`src/adapters/storage/recording_files.h`) recognises all six. Recovery finishes each leftover as the sensor that recorded it: the profile with the header's sensor id (formats 1 and 2: the L2), whichever sensor the settings choose now; a sensor id the build does not know keeps the temp file. Each becomes a LAZ of the format it was recorded in (format 1: no extra bytes, LASzip `generating_software`; format 2: no `system_identifier`). A trailing partial record is ignored.

## Checking a format 3 recording against format 2

Replaying the first 60 s of `packets0001.bin` through `e94a925` (format 2) and format 3 with `tools/golden_replay.sh e94a925`:

- `imu0001.csv`, `packets0001.bin`, `packetstate0001.tsv` and the console log were byte-identical.
- `lidar0001.laz` differed in 11 header bytes only: `system_identifier` (`Unitree L2`) and the `2` → `3` of `generating_software`. Every point record, standard fields and extra bytes, was byte-identical.
- `timing0001.json` differed only in `recording_format_version` (2 → 3) and the new `sensor_model` line.

`tools/verify_recording_format.py base/rec new/rec` (with `~/venv-laspy`) passed every check, including every extra byte identical point for point (3 811 166 points).

## Checking a format 2 recording against format 1

The change was verified by replaying the same packets through the previous code (commit `d68191b`) and the new code. The replay used the real packet sequence of recording 0001 (L2 stamps, seq, host arrival times, `time_increment`) with synthetic packet contents, because the sensor was not available. The results:

- Point count, header bounds, X/Y/Z, `gps_time`, `intensity`, `user_data` and all other standard fields were identical point for point (11 286 510 points).
- `imuNNNN.csv` and `packetsNNNN.bin` were byte-identical.
- Every old `timingNNNN.json` key had the same value.
- The only new file was `packetstateNNNN.tsv`.
- On the extra bytes and the sidecar: `|xyz| − range` stayed within the axis offsets, `sample_index` was within 0..299, and `range` equalled `range_scale·(raw_range+range_bias)` exactly. `packet_seq` and `gps_time` matched the sidecar row of every point. The sidecar had one row per point packet of `packetsNNNN.bin`, and its seq gaps matched the packet log.

To repeat the format 1 check, run `tools/compare_recording_formats.sh [OLD_REV] [PACKETS_BIN] [SECONDS] [OUT_DIR]`. It builds the frozen `tools/replay_capture_format1.cpp` against `OLD_REV`'s `include/` and uses the working tree's `bin/replay_capture`, replays the packet log through both, and runs `tools/verify_recording_format.py OLD_DIR NEW_DIR`, which needs `laspy[lazrs]` and numpy. `bin/replay_capture` alone writes one replayed recording. For later format changes, compare the working tree with a revision of the current layout: `tools/golden_replay.sh REV PACKETS SECONDS OUT_DIR`, then `tools/verify_recording_format.py OUT_DIR/base/rec OUT_DIR/new/rec`.

## Empty point cloud

A recording with no retained points (every point filtered, for example) writes a LAZ with zero points and zero coordinate bounds; the IMU CSV and the diagnostics files are finished as usual.
