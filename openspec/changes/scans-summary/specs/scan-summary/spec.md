# Spec Delta

## Purpose

What a recording keeps about the warnings and errors raised while it ran, and how a remote client (the phone) reads any scan's summary and those events.

## ADDED Requirements

### Requirement: Warnings and errors kept per recording
Every warning and error raised during a recording SHALL also be written as one row of that recording's `eventsNNNN.tsv`, in the order raised. This covers every warning raised from the moment the recording's files exist until it reaches its final state, including the recording's own final error.

Each row SHALL hold:
- the kind's name, as the phone protocol spells it;
- `t`, the recording time in seconds when it was raised (the newest point's time; empty before the first point);
- the level;
- the text, with tabs and line breaks replaced by spaces.

Blind-passage start and end rows SHALL keep the format 5 columns and values, with `level` and `text` filled in. A warning raised before the files exist (the sensor did not start, the files could not be opened) SHALL NOT create any file.

#### Scenario: Lens warning kept
- **WHEN** the lens dirtiness warning is raised 42.3 s into a recording
- **THEN** that recording's `eventsNNNN.tsv` has a row with kind `lens_dirty`, `t` 42.3, level `warning` and the warning's text

#### Scenario: Storage failure kept
- **WHEN** writing the recording fails and the recording ends in Error
- **THEN** the events file holds the `storage_failed` row with level `error`, as far as the disk still takes it (a row that cannot be written is lost without affecting the recording)

#### Scenario: Sensor does not start
- **WHEN** the sensor does not start
- **THEN** no scan folder and no events file is created, as before

### Requirement: Warning levels
Each warning kind SHALL have a fixed level:
- `error`: `storage_failed`, `sensor_failed`, `sensor_silent`, `recording_failed`, `blind_passage_failed`;
- `warning`: `lens_dirty`, `storage_slow`, `storage_low_space`, `blind_passage`, `blind_passage_end`.

The events file and `scans.summary` SHALL use this level.

#### Scenario: Silent sensor is an error
- **WHEN** a recording stops because the sensor sent no points for 10 s
- **THEN** its `sensor_silent` row and its `scans.summary` entry have level `error`

### Requirement: Recording format 6 only adds data
Recording format 6 SHALL append the columns `level` and `text` to the `eventsNNNN.tsv` header and add the new rows. The new `summaryNNNN.json` is added. Every other recording file SHALL be byte-identical to format 5 for the same packets, except the version number in `timingNNNN.json` and the LAZ `generating_software`. A leftover points temp file of format 5 or older SHALL still be finished on start.

#### Scenario: Golden replay
- **WHEN** a packet log is replayed through format 5 and format 6
- **THEN** the LAZ points, the IMU CSV, the packet log, the packetstate file and `passageNNNN.tsv` are identical, and `tools/verify_recording_format.py` passes

### Requirement: Summary file per scan
Each recording SHALL get `summaryNNNN.json` in its folder once it is saved, after its last warning. It holds:
- `recording_format_version`;
- `summary`: the `status.get` summary fields, or null;
- `events_recorded`;
- `events`: every warning and error in the order raised, each `{t, level, kind, text, passage?}`, a blind passage as one entry with its end's `duration` and `note`.

The file SHALL be derived from the recording's timing and events files, so it never disagrees with them. It SHALL be written whole or not at all: it is written under a temporary name and renamed.

A recording interrupted before it was saved (kill, crash, power loss) SHALL get the file when startup recovery finishes it. A recording that ends in Error SHALL still get the file, from whatever its timing and events files hold.

#### Scenario: Saved recording
- **WHEN** a recording with a dirty lens warning at 12.0 s is saved
- **THEN** its folder holds `summaryNNNN.json` with the summary and that warning, and `scans.summary` gives the same events

#### Scenario: Power loss
- **WHEN** the power fails during a recording that had a `storage_slow` warning, and the scanner starts again
- **THEN** recovery finishes the recording and writes `summaryNNNN.json` with that warning

### Requirement: Read a scan's summary
`scans.summary {"name"}` SHALL answer for the scan folder `name` from its summary file. A scan without one SHALL be answered from its timing and events files:

- `summary`: the object `status.get` gives as `summary` (`imu_mode`, `decision`, `imu_in`, `imu_out`, `lost_samples`), read from the scan's `timingNNNN.json`, or null when the folder has no readable timing file.
- `events`: the warnings and errors in the order raised. Each entry is `{t, level, kind, text}`, with `t` null when it was raised before the first point.
- `events_recorded`: true when the scan keeps every warning (format 6 or later), false otherwise.
- `truncated`: the number of events left out, only when some are.

A blind passage SHALL be one entry, at the place of its start, with kind `blind_passage` and a `passage` object:
- its start's fields (`t`, `decided_t`, `since`, `axis`, `reading`, `value`, `l_min`, `ratio`);
- `duration` from its end, or null when the recording has no end for it (power loss);
- `note` when the end has one.

The answer SHALL fit into 16 KiB. Events that do not fit SHALL be left out from the end and counted in `truncated`.

The command SHALL be listed in `hello`. It SHALL need the same bond as every other command.

Errors:
- `bad_request`: `name` is not a folder name in the output directory;
- `not_found`: no such folder;
- `busy`: the scan is being recorded or saved.

#### Scenario: Format 6 scan
- **WHEN** the phone asks for a scan that had a dirty lens at 12.0 s and a blind passage from 30.0 s to 41.0 s
- **THEN** `events` is the `lens_dirty` entry, then one `blind_passage` entry with `t` 30.0 and `passage.duration` 11.0, and `events_recorded` is true

#### Scenario: Format 5 scan
- **WHEN** the phone asks for a scan recorded by the format 5 build with one blind passage
- **THEN** `events` holds that blind passage with level `warning` and a text, and `events_recorded` is false

#### Scenario: Older scan
- **WHEN** the phone asks for a scan from before format 5
- **THEN** `summary` comes from its timing file, `events` is empty and `events_recorded` is false

#### Scenario: No timing file
- **WHEN** the scan folder has no timing file
- **THEN** `summary` is null and the answer is still `ok`

#### Scenario: Too many events
- **WHEN** a long recording has more events than fit into 16 KiB
- **THEN** `events` holds the first ones in the order raised and `truncated` is the number left out

#### Scenario: Scan being recorded
- **WHEN** the phone asks for the scan being recorded or saved
- **THEN** the answer is `busy`
