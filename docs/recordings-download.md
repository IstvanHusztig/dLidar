# Downloading recordings from the scanner

How a program on the same network, such as dMapper, finds a dLidar scanner and downloads its finished recordings. **Contract version 1.** It uses SFTP, the file transfer of the scanner's SSH server; dLidar itself takes no part in it, so it works in every state of the scanner.

In the examples, `NNNN` is the recording's number, the same in all its file names.

## 1. Find the scanner

A scanner installed with dLidar's install script (from the first release after `v27.1a`) announces itself with mDNS / DNS-SD:

| Field | Value |
|---|---|
| service type | `_dlidar._tcp` |
| instance name | the station name, the one the phone shows, e.g. `Scanner-1` (1 to 20 printable ASCII characters) |
| port | the SSH port, `22` |
| TXT `v` | the contract version, `1` |
| TXT `path` | the recordings folder, `PointCloudDump`, relative to the folder an SFTP login starts in |

- If `path` is missing, use `PointCloudDump`. Ignore TXT keys you do not know.
- A `v` you do not know means that the rules below may have changed: tell the user to update the client.
- Two scanners with the same station name appear as `Scanner-1` and `Scanner-1 #2`. Which is which can change, so tell scanners apart by their host key (below).
- **Always offer a typed host name or address too.** Guest networks and some phone hotspots block the search, and `v27.1a` does not announce itself. `HOSTNAME.local` works where mDNS does.

On Linux, `avahi-browse -tr _dlidar._tcp` lists the scanners.

## 2. Log in

With the user name and password that were set when the scanner's card was made. The announcement does not contain the user name.

- **Host key:** remember it at the first connection, and warn the user when it is different later. A newly made card has a new one.
- **Algorithms:** negotiate them; do not fix them to one. Scanners run Debian 12 or 13.
- **Password refused:** the card may have been made for logins by key only.
- **Optional, a read-only key:** to keep no password on the PC, add a key of your own to the scanner's `~/.ssh/authorized_keys` as `restrict,command="internal-sftp -R" ssh-ed25519 …`. It can list and read, but not write, and gives no shell.

Change nothing in the recordings folder: recordings are renamed and deleted from the phone.

## 3. List the recordings

Every folder directly in `path` whose name does not start with `.` is a recording. Ignore files next to them (recordings of very old versions). A folder is named `<station>-scan-<nr>`, or has any name the user gave it on the phone.

**A recording is finished when its folder holds `lidarNNNN.laz` and no `points_tempNNNN.bin`.** Offer only finished ones. This holds for recordings of every version.

| The folder holds | State |
|---|---|
| no `lidarNNNN.laz` | being recorded, or interrupted |
| `points_tempNNNN.bin` | being recorded or saved, or interrupted by a power cut; dLidar finishes it when it starts again |
| `lidarNNNN.laz`, no `points_tempNNNN.bin` | **finished** |

`lidarNNNN.laz`, `imuNNNN.csv` and `timingNNNN.json` of a finished recording do not change any more. `summaryNNNN.json` can appear a moment later. Ignore `*.tmp`.

For the list, without downloading the point cloud:

| To show | From |
|---|---|
| name | the folder's name (UTF-8) |
| date | `epoch_offset_ns` in `timingNNNN.json`: Unix time in ns of the recording's start. The scanner has no clock of its own while it is off, so without a network the date can be wrong. |
| length | `span_s` in `timingNNNN.json`, in seconds |
| warnings | `events` in `summaryNNNN.json` (since recording format 6; the file can be missing) |
| size | the file sizes of the listing |

`epoch_offset_ns` also identifies a recording: use it to recognize one that was downloaded before, because the phone can rename the folder. Read it as a 64-bit integer; it does not fit into a double.

## 4. Do not disturb a recording

A download shares the scanner's card with the recording. Wait while the scanner is busy:

- **Busy** means that any file of an unfinished recording (section 3) grows between two listings 3 s apart: `points_tempNNNN.bin` and `imuNNNN.csv` while recording, `lidarNNNN.laz.tmp` while saving. Look at all of them: with something in front of the sensor, no points may come for a while, but the IMU file goes on.
- An unfinished recording in which nothing grows is a leftover and blocks nothing.
- Do not start a download while the scanner is busy. During one, look again at least every 10 s, and pause until the scanner is no longer busy.

While a recording is being saved, there are moments in which neither file grows. A download that starts then harms nothing, it only makes the saving slower. The rule protects the recording itself, during which files grow about once a second.

## 5. Download

| File | |
|---|---|
| `lidarNNNN.laz`, `imuNNNN.csv` | the recording; what dMapper processes |
| `timingNNNN.json` | its identity, date and length, and the sensor data (`sensor_model`, `imu_position_m`) |
| `summaryNNNN.json`, `eventsNNNN.tsv`, `passageNNNN.tsv` | warnings; small |
| `packetstateNNNN.tsv`, `packetsNNNN.bin` | diagnostics, about a fifth of the size; leave them out unless they are needed |

A Mid-360S recording takes about 190 to 215 MB per minute in all, 150 to 175 MB without the diagnostics. Every file is described in [`recording-format.md`](recording-format.md).

1. Copy into a temporary folder on the PC, so that a half copy is never taken for a recording.
2. After a broken connection, list the folder again. If the file's size is still the same, continue at the length you already have.
3. When every file has the size of the listing, rename the temporary folder. SSH protects the data on the way, so no checksum is needed.
4. If a file is suddenly missing ("no such file"), the phone renamed or deleted the recording. List again, and find it by its `epoch_offset_ns`.

Up to `v27.1a`, a power cut within seconds of saving could leave a damaged `lidarNNNN.laz` that looks finished. Report a file that cannot be opened as damaged on the scanner.

**Folder names on Windows.** A recording's name may be anything Linux allows. Make a safe name for the folder on the PC, and show the original one:

- replace `: * ? " < > | \`;
- remove dots and spaces at the end;
- avoid reserved names (`CON`, `PRN`, `AUX`, `NUL`, `COM1` …, `LPT1` …);
- expect names that differ only in upper and lower case.

## Try it by hand

```bash
sftp USER@HOSTNAME.local
sftp> ls -l PointCloudDump
sftp> ls -l "PointCloudDump/Scanner-1-scan-0001"
sftp> get "PointCloudDump/Scanner-1-scan-0001/lidar0001.laz"
sftp> reget "PointCloudDump/Scanner-1-scan-0001/lidar0001.laz"    # continues a broken download
```

## Versions of this contract

| `v` | Change |
|---|---|
| 1 | The first one. |

Additions, such as new TXT keys or new files in a recording's folder, keep the version. A change that breaks a client written for the old rules raises it.
