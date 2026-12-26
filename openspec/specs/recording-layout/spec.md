# recording-layout Specification

## Purpose
Defines where a recording's files are placed on disk: one folder per scan, named after the scanner and numbered, so a single scan can be found, copied and given to dMapper on its own.

## Requirements

### Requirement: One folder per recording
Each recording SHALL be written into a new folder directly inside the output directory (`~/PointCloudDump/`). The folder SHALL be created only when the recording's files are created, so a failed sensor start or a stop during the start-up SHALL leave no folder behind. A folder of an earlier recording SHALL never be reused.

#### Scenario: Two recordings in a row
- **WHEN** two recordings are made one after the other
- **THEN** each has its own folder, and the second recording does not touch the first one's folder

#### Scenario: Sensor does not start
- **WHEN** a start is requested and the sensor fails to start
- **THEN** no new folder exists in the output directory

### Requirement: Folder name
The folder SHALL be named `<station>-scan-<nr>`, where `<station>` is the `[phone] name` setting with every character other than a letter, a digit, `-`, `_` or `.` replaced by `_` (a leading `.` too), and `<nr>` is the scan number with at least 4 digits, zero-padded.

#### Scenario: Default name
- **WHEN** `[phone] name` is not set and the scan number is 7
- **THEN** the folder is `dLidar-scan-0007`

#### Scenario: Name with unsafe characters
- **WHEN** `[phone] name = "Cave/Unit 2"` and the scan number is 12
- **THEN** the folder is `Cave_Unit_2-scan-0012`

### Requirement: Scan number
The scan number SHALL be one above the highest number already used in the output directory by any folder named `<anything>-scan-<digits>` or by any recording file of the flat layout of older builds (`imuNNNN.csv`, `lidarNNNN.laz`, …); 1 if there is none. A rename of the station SHALL NOT restart the numbering.

#### Scenario: Continue after older flat recordings
- **WHEN** the output directory holds `lidar0004.laz` and `imu0004.csv` from an older build and no scan folder
- **THEN** the next recording goes into `<station>-scan-0005`

#### Scenario: Station renamed
- **WHEN** the output directory holds `dLidar-scan-0009` and `[phone] name` is changed to `Unit2`
- **THEN** the next recording goes into `Unit2-scan-0010`

### Requirement: Files inside the folder
The files of a recording SHALL keep their names and contents, with their 4-digit number equal to the scan number (`lidar<nr>.laz`, `imu<nr>.csv`, `timing<nr>.json`, `packets<nr>.bin`, `packetstate<nr>.tsv`, and `points_temp<nr>.bin` while recording). The folder SHALL hold no other `.csv`, `.las` or `.laz` file.

#### Scenario: Finished recording
- **WHEN** recording 7 of station `dLidar` is saved
- **THEN** `dLidar-scan-0007/` contains `lidar0007.laz`, `imu0007.csv`, `timing0007.json` and `packets0007.bin` (and the packetstate file for sensors that write one), and no `points_temp0007.bin`

### Requirement: Recovery of interrupted recordings
On start, and with `--finalize`, every leftover points temp file inside a scan folder SHALL be finished in that folder, in place. Leftovers directly in the output directory (older builds) SHALL be handled as before: into `recovered_<time>/` on start, in place with `--finalize`. A recovered scan's number SHALL stay used.

#### Scenario: Power loss during a recording
- **WHEN** power is lost while recording into `dLidar-scan-0007/` and dLidar starts again
- **THEN** `dLidar-scan-0007/` is finished (LAZ written, temp file removed) before any new recording, and the next recording goes into `dLidar-scan-0008/`

#### Scenario: Leftover of an older build
- **WHEN** `points_temp0003.bin` lies directly in the output directory at start
- **THEN** it is finished into `recovered_<time>/` as before

### Requirement: Reported location
The location reported to the output channels (console, phone `location`) SHALL be the absolute path of the folder of the current recording from the moment its files are created, and of the last recording afterwards; before the first recording since start it SHALL be the output directory.

#### Scenario: Location during and after a recording
- **WHEN** a recording into `dLidar-scan-0007/` reaches Recording, and later Idle
- **THEN** both state reports carry the absolute path of `dLidar-scan-0007/`

#### Scenario: Location after start-up
- **WHEN** dLidar has started and no recording has been made yet
- **THEN** the location is the output directory
