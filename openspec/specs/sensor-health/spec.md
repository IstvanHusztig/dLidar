# sensor-health Specification

## Purpose
How a sensor's self-reported faults reach the user: in the journal, in the start and silence errors, and as a `sensor_fault` warning that the phone receives and the scan keeps.

## Requirements

### Requirement: The Mid-360S status is read
While dLidar is connected to a Mid-360S, it SHALL read the status the sensor sends on its own: the work state, the fault (HMS) codes, the diagnostic status and the core temperature.

#### Scenario: Status while not streaming
- **WHEN** the sensor sends its status but no point or IMU data
- **THEN** dLidar still has its latest work state and codes

### Requirement: Status changes are logged with Livox's meanings
dLidar SHALL write one journal line when the sensor's work state or set of non-zero fault codes changes, and once for the first status after a connection. The line SHALL give each non-zero code's abnormal ID (hex) and level (info, warning, error, fatal), with Livox's meaning and remedy for codes in Livox's published Mid-360 HMS table.

#### Scenario: Fault after a battery drop
- **WHEN** the sensor reports work state error and the codes `0x01160004`, `0x02160003`, `0x02100003`, `0x04010002`
- **THEN** the journal gets one `ERROR:` line naming the state "error", "fatal 0x0116 abnormal external voltage" with its remedy, the two scan-module error codes with theirs, and "warning 0x0401"

#### Scenario: Unchanged status
- **WHEN** the sensor sends the same work state and codes again
- **THEN** no journal line is written

#### Scenario: Fault cleared
- **WHEN** the sensor's codes go from containing a fatal code to none, and its work state is no longer error
- **THEN** the journal gets one line without a prefix saying that the sensor reports no fault

#### Scenario: Unknown code
- **WHEN** the sensor reports a code that is not in the table
- **THEN** the line gives its abnormal ID and level, and says that it is not in Livox's table

### Requirement: Status lines carry the level of what is new or serious
A status line SHALL start with `ERROR:` while the sensor holds a fatal or error code or is in the error work state, with `WARNING:` when a warning code is new in it, and have no prefix otherwise.

#### Scenario: A held warning code
- **WHEN** the sensor keeps the warning `0x04010002` (it does until its next power-up) and its state goes from idle to sampling during a recording's start
- **THEN** the first line holding the code starts with `WARNING:`, and the later state-change lines have no prefix

### Requirement: A failed start names the sensor's fault
When a recording cannot start because the sensor does not stream, the error SHALL name the fault the sensor reports, if it reports one. If no status arrived during the start, dLidar SHALL ask the sensor for it once, waiting at most 2 s.

#### Scenario: Start with a voltage fault
- **WHEN** a recording is started while the sensor reports the fatal code `0x01160004`
- **THEN** the phone receives a `sensor_fault` warning naming the code, then the `sensor_failed` warning, whose text ends with the sensor's fault; the device goes to error, and no file is written

#### Scenario: Start without a fault
- **WHEN** the start fails and the sensor reports no fault, or does not answer
- **THEN** the errors are those of today, with no `sensor_fault` warning

### Requirement: A fault during a recording is a warning
During a recording, dLidar SHALL check the sensor's fault reading at least once a second of host time. Each time a new fault appears (a fatal or error code not reported before, or the error work state), it SHALL raise one `sensor_fault` warning, level `error`, whose text is the fault description. Warning and info codes SHALL NOT raise it, and it SHALL NOT stop the recording.

#### Scenario: Fault while recording
- **WHEN** the sensor reports a new error code during a recording and keeps sending points
- **THEN** a `sensor_fault` warning is raised with the recording time, it appears in `status.get`'s `warnings`, in `eventsNNNN.tsv` with level `error`, and in `summaryNNNN.json`, and the recording goes on

#### Scenario: Same fault repeated
- **WHEN** the sensor keeps reporting the same fault for minutes
- **THEN** exactly one `sensor_fault` warning is raised for it

#### Scenario: Link warning only
- **WHEN** the only code is the warning `0x04010002`
- **THEN** there is a journal line, and no `sensor_fault` warning

### Requirement: A sensor fault is delivered and kept
The `sensor_fault` warning SHALL reach every output channel, SHALL never be dropped from a phone's event queue, and SHALL be recorded in the scan's events file and summary file like every other warning. When the silence watchdog stops a recording, its error SHALL end with the sensor's fault, if it reports one.

#### Scenario: Busy phone queue
- **WHEN** a phone's event queue is full while a `sensor_fault` warning is raised
- **THEN** the phone still receives the `sensor_fault` warning

#### Scenario: Sensor stops after a fault
- **WHEN** the sensor reports a fatal code and then sends no points for 10 s
- **THEN** the `sensor_silent` error ends with the sensor's fault, and the recording is saved as today

### Requirement: A sensor warning reaches the phone
During a recording, and at a failed start, dLidar SHALL raise a `sensor_warning` warning, level `warning`, once for each warning code the sensor newly reports, unless a `sensor_fault` is raised for the same report. Its text SHALL be the status description. The Mid-360S's 0x0401 ("link was down, now recovered") and info codes SHALL NOT raise it. It SHALL NOT stop the recording, and SHALL be recorded in the scan's events and summary files like every other warning.

#### Scenario: Dirty window
- **WHEN** the Mid-360S reports the warning code `0x01040002` during a recording
- **THEN** one `sensor_warning` warning is raised naming "window dirty" and its remedy, with level `warning` in the events file, and the recording goes on

#### Scenario: Held link warning
- **WHEN** the only code is `0x04010002`, held through the whole recording
- **THEN** no `sensor_warning` is raised

### Requirement: A failed start names its cause
When the sensor does not start, the `sensor_failed` text SHALL name the cause the sensor gives, followed by the sensor's fault if it reports one. A sensor that gives no cause keeps the text "ERROR: the sensor did not start.". For the Mid-360S, a host address missing from every network interface SHALL be named as a network problem (cable or link), not only as an SDK failure.

#### Scenario: Cable out at the start
- **WHEN** a recording is started while the sensor's Ethernet cable is unplugged
- **THEN** the `sensor_failed` text says that the Pi has no address on the sensor's network and to check the cable, and no file is written

#### Scenario: Sensor not found
- **WHEN** no Mid-360S answers within 10 s
- **THEN** the `sensor_failed` text says that no Mid-360S was found within 10 s

### Requirement: Diagnostics never change a recording
Reading, logging and reporting the sensor's status SHALL NOT change any byte of the LAZ point cloud, the IMU CSV, the timing file, the packet log or the packet state file. Apart from `sensor_fault` rows, it SHALL NOT change the events file or the summary file either. The recording format version SHALL stay unchanged. A failure to read or parse the status SHALL only lose the diagnostics, never the recording.

#### Scenario: Replay
- **WHEN** a packet log is replayed (no status messages)
- **THEN** every output file is byte-identical to the build before this change

#### Scenario: Malformed status
- **WHEN** the status the sensor sends cannot be parsed
- **THEN** it is ignored, and the recording is unaffected
