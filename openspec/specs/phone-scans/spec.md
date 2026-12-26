# phone-scans Specification

## Purpose
Listing, renaming and deleting the recordings in the output directory from a remote client (the phone).

## Requirements

### Requirement: List scans
`scans.list` SHALL list every directory directly in the output directory whose name does not start with `.`, newest first (folder modification time, then name), with `name`, `modified` (Unix seconds), `bytes` (the files in it) and `recording` (true for the scan being recorded or saved). It SHALL page with `limit` (1 to 50, default 20) and an opaque `before` cursor from an earlier answer's `more`; `more` SHALL be null on the last page. Each answer SHALL fit into 16 KiB.

#### Scenario: Two pages
- **WHEN** the output directory holds 30 scan folders and the phone sends `scans.list` with `limit` 20
- **THEN** the answer has the 20 newest and a `more` cursor, and `scans.list` with `before` = that cursor gives the other 10 and `more` null

#### Scenario: Active scan
- **WHEN** a recording into `dLidar-scan-0007` is running
- **THEN** its entry has `recording: true`, every other entry `recording: false`

### Requirement: Rename a scan
`scans.rename` SHALL rename the folder `name` to `new_name` and answer `{}`; the files in it SHALL keep their names. `new_name` SHALL be 1 to 255 bytes of UTF-8 (the app sends NFC), without `/`, without control characters (U+0000–U+001F, U+007F–U+009F) and not starting with `.`; everything else is allowed, spaces, emoji and `: * ? " < > | \` included, and is used as it is (no trimming). Errors: `not_found` (no such folder), `exists` (`new_name` is taken), `bad_request` (a name not allowed), `busy` (the scan is being recorded or saved).

#### Scenario: Rename
- **WHEN** the phone renames `dLidar-scan-0007` to `Cave entrance`
- **THEN** the answer is `{}` and the folder `Cave entrance` holds `lidar0007.laz` and `imu0007.csv`

#### Scenario: Any name Linux allows
- **WHEN** the phone renames a scan to `szelek bejárat 50m` or `Höhle: *?"<>|\ 2`
- **THEN** the answer is `{}` and `scans.list` shows the folder under exactly that name

#### Scenario: Control character
- **WHEN** `new_name` contains a newline, a tab or U+0085, or is not valid UTF-8
- **THEN** the answer is `bad_request` and nothing changes

#### Scenario: Name that leaves the directory
- **WHEN** `new_name` is `../x` or `name` is `..`
- **THEN** the answer is `bad_request` and nothing changes

### Requirement: Delete a scan
`scans.delete` SHALL delete the folder `name` with everything in it and answer `{}` once it is gone. Errors: `not_found`, `bad_request`, `busy` (the scan is being recorded or saved).

#### Scenario: Delete during that recording
- **WHEN** the phone deletes the folder of the running recording
- **THEN** the answer is `busy`, the folder stays, and the log has a warning naming the folder

### Requirement: Numbering after a rename
Scan numbering SHALL count only folders named `<anything>-scan-<digits>`; other folders SHALL be ignored.

#### Scenario: Highest scan renamed
- **WHEN** `dLidar-scan-0009` (the highest) is renamed to `Cave`
- **THEN** the next recording goes into `<station>-scan-0009`
