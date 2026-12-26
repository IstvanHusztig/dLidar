# Spec Delta

## Purpose
Defines how a program on the same network, such as dMapper, finds the scanner, recognizes its finished recordings and downloads them, so nobody has to copy files by hand.

## ADDED Requirements

### Requirement: The scanner announces itself
An installed scanner SHALL announce its recordings service on its network under its station name, with the port and the recordings folder. The announcement SHALL NOT contain the login's user name.

#### Scenario: Found by name
- **WHEN** a PC on the same Wi-Fi searches for dLidar scanners and `Scanner-1` is switched on
- **THEN** it finds `Scanner-1` with an address, a port and the recordings folder

#### Scenario: Another network
- **WHEN** the scanner joins another Wi-Fi network
- **THEN** it is found there under the same name, without any change on the scanner

#### Scenario: Name changed
- **WHEN** the install script runs again with a new station name
- **THEN** the scanner is announced only under the new name

#### Scenario: Two scanners
- **WHEN** two scanners with different station names are on the same network
- **THEN** both are found, each under its own name

### Requirement: Recordings are readable over SFTP
The scanner's user SHALL be able to list and read every recording over SFTP on the announced port, with the login the user chose for the scanner.

#### Scenario: Download of a recording
- **WHEN** a client logs in and downloads the files of a finished recording
- **THEN** the copies are identical to the files on the scanner

#### Scenario: Broken connection
- **WHEN** the Wi-Fi drops during a download and the client continues from the bytes it already has
- **THEN** the completed file is identical to the one on the scanner

### Requirement: A finished recording can be recognized
A client SHALL be able to tell from a folder's file list alone whether its recording is finished: it is finished when the folder holds a point cloud `lidar<nr>.laz` and no raw points file `points_temp<nr>.bin`. The point cloud, IMU and timing files of a finished recording SHALL NOT change afterwards.

#### Scenario: While recording
- **WHEN** a client lists the folder of the recording in progress
- **THEN** the folder holds the raw points file, so the recording is not finished

#### Scenario: While saving
- **WHEN** a client lists the folder while the recording is being saved
- **THEN** the raw points file is still there, so the recording is not finished

#### Scenario: Interrupted recording
- **WHEN** the scanner lost power while recording and has not finished that recording yet
- **THEN** the recording is not finished, and it becomes finished once the scanner has recovered it

#### Scenario: Renamed scan
- **WHEN** the phone renames the folder of a finished recording
- **THEN** its files keep their names and contents, and it is still recognized as finished

### Requirement: The contract is documented
The project SHALL document for client authors how to find the scanner, log in, list recordings, recognize finished ones, download, continue and check a download, and avoid disturbing a recording in progress. Incompatible changes SHALL raise the contract version in the announcement.

#### Scenario: Client written from the document
- **WHEN** a developer who does not know dLidar's code follows the document with a standard SFTP client
- **THEN** they can find the scanner, list the finished recordings and download one completely

### Requirement: The installation check covers downloads
The report of the install script SHALL say whether the scanner is announced and whether SFTP can be reached, with the remedy if not. If the scanner accepts no password login, it SHALL say so as a notice. The script SHALL NOT switch SSH on or change how it accepts logins.

#### Scenario: Everything works
- **WHEN** the check runs on a scanner with SSH and password login switched on
- **THEN** it reports that recordings can be downloaded

#### Scenario: SSH switched off
- **WHEN** the check runs on a scanner without a running SSH server
- **THEN** it reports the download as not working and says how to switch SSH on

#### Scenario: Logins by key only
- **WHEN** the scanner's SSH accepts only keys
- **THEN** the check shows a notice that a user name and password will not work, and does not fail
