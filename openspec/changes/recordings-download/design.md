# Design

## Context

See proposal.md for the motivation. What exists today:

- Recordings are folders in `~/PointCloudDump/` (`openspec/specs/recording-layout`). While recording and saving, a folder holds `points_tempNNNN.bin`; it is deleted last, after `lidarNNNN.laz.tmp` was renamed to `lidarNNNN.laz`. The timing file is written before that.
- SFTP comes with Debian's SSH server. The user switches SSH on when flashing the card, because the installation needs it.
- Avahi (the network announcement service) runs on Raspberry Pi OS; `HOSTNAME.local` in the manual already relies on it.

Measured on the development Pi, 2026-12-26:

| What | Result |
|---|---|
| SFTP on the Pi itself, a 1.6 GB point cloud | 75 MB/s, so the Wi-Fi (about 400 Mbit/s here, less in practice) is the limit |
| Continuing a file broken off at 100 MB | identical to the original |
| A key limited to `internal-sftp -R` | lists and reads; a write is refused, and there is no shell |
| Storing a freshly written 326 MB point cloud on the card (`fsync`) | 6.3 s; until then a power cut can lose it |
| Announcing a name with spaces and special characters | found with name, address, port and folder |
| Extra time of D4 at the end of saving, replays as the Mid-360S: 2 min / 11 min of recording | 4.4 s / 1.3 s: most of the point cloud reaches the card while it is being compressed, so the wait does not grow with the length |
| dMapper's search on Windows 11, by its agent, with a temporary announcement | found within 2 s, one entry, folder read |

## Goals / Non-Goals

**Goals:**
- dMapper needs no dLidar code, no new open port and no second login.
- The rules work with any SFTP client, and with recordings made before this change.
- The capture is not affected by a download.

**Non-Goals:**
- No live scanner state for the PC (battery, sensor, progress). The phone has it.

## Decisions

### D1: SFTP, not a server in dLidar
SFTP is already there, encrypted, has a login, and can continue a broken file. dLidar itself does not take part in a transfer. A download server inside dLidar would need its own login, encryption and tests, and would run next to the capture. A network share (SMB) would be another service to install and secure.

### D2: The announcement is a file of Avahi
The installer writes `/etc/avahi/services/dlidar.service`:

| Field | Value |
|---|---|
| type | `_dlidar._tcp` |
| name | the station name (`[phone] name`), escaped for XML |
| port | 22 |
| `v` | `1`, the version of the contract |
| `path` | `PointCloudDump`, relative to where an SFTP login starts (the home folder) |

- The relative path keeps the user name off the network.
- An own type instead of the general `_sftp-ssh._tcp`, so dMapper shows only dLidar scanners.
- Avahi follows Wi-Fi changes by itself, and numbers a second scanner of the same name (`Scanner-1 #2`).
- The station name is the one the phone shows and the recordings carry. When it is changed by hand in the settings, the install script has to run again, as for the sensor's address; the manual says so.

Alternative: dLidar announces itself from C++ and follows the settings directly. Rejected for now: more code in the capture program for a name that hardly ever changes.

### D3: "Finished" is read from the file list
Finished = `lidarNNNN.laz` present and `points_tempNNNN.bin` absent. This holds in every state: just created (no point cloud), recording, saving, interrupted, being recovered. It needs no new file and is true for older recordings. `summaryNNNN.json` and `eventsNNNN.tsv` may be completed a moment later, so they are optional for the client.

Alternative: a marker file such as `complete`. Rejected: older recordings would not have it, and it would have to be kept correct by recovery too.

### D4: On the card before the raw points go
`FinalizePointsTemp` is the only place that deletes the raw points, for normal saving and for recovery. New order: write `lidarNNNN.laz.tmp`, store it (`fsync`), rename, then `syncfs` on the folder's file system, then delete the raw points. `syncfs` covers the rename and the other files of the recording (timing, packets) in one call. If either call fails, the raw points stay and saving counts as failed, as for any other failure there.

The saved bytes do not change. The state `finalizing` lasts longer by the time the card needs. This matters beyond downloads: the scanner runs on batteries, and a recording could be lost by switching it off shortly after saving.

### D5: Rules for the client (the contract)
`docs/recordings-download.md` states, for contract version 1:

- **Find:** browse `_dlidar._tcp`; offer a typed host name or address as well, because some networks (guest Wi-Fi, some phone hotspots) block such searches.
- **Login:** the scanner's user name and password. Remember the scanner's host key at the first connection and warn when it changes; a newly flashed card has a new one. Optional: put an own key on the scanner, limited to `restrict,command="internal-sftp -R"`, so the PC keeps no password and can only read.
- **List:** every folder in `path` not starting with `.`, as `scans.list` does. Date, length and warnings come from the small files `timingNNNN.json` (`epoch_offset_ns`, `span_s`) and `summaryNNNN.json`; sizes from the file list.
- **Which files:** `lidar`, `imu` and `timing` are needed; the rest are diagnostics (about a fifth of the size in a real recording). dMapper copies only these three (user's decision, 2026-12-26).
- **Recognize a recording again** by its `epoch_offset_ns`, not by the folder's name, which the phone can change.
- **Download:** into a temporary folder on the PC, renamed when every size matches. Continue a broken file at its length. dMapper must never see a half copy as a recording.
- **Windows names:** a scan's name may hold characters Windows does not allow (`: * ? " < > | \`), end in a dot or a space, be a reserved name (`CON`), or differ from another only in upper and lower case. The client makes a safe folder name and keeps the original for display.
- **Do not disturb a recording:** the scanner is busy when any file of an unfinished recording grows between two listings 3 s apart. The client does not start then, and looks again at least every 10 s during a download and pauses. An unfinished recording in which nothing grows is a leftover and blocks nothing. (First agreed for `points_tempNNNN.bin` and `lidarNNNN.laz.tmp` only; widened after the architecture review, because `imuNNNN.csv` still grows when every point is filtered out.)
- **Read only:** the client changes nothing in the recordings folder.

Agreed with the dMapper agent on 2026-12-26, without changes: dMapper browses `_dlidar._tcp` and lets the user pick a scanner (user's decision), takes `PointCloudDump` if `path` is missing, and never writes, renames or deletes on the scanner. Its SFTP library is still open; the rules need only listing, sizes and reading at an offset. The agent reports back if one of them does not work with the library.

### D6: The report asks the SSH server itself
`install.sh --check` runs without `sudo`, and newer systems keep parts of the SSH settings readable for root only. So it asks the server: a login attempt without any method on `127.0.0.1` is refused with the list of accepted methods (`publickey,password`). No answer means that SSH is off. The script reports and does not change SSH: someone who switched it off did so on purpose.

### D7: Tests
- ctest `test_datawriter`: the order of D4 at every step, with a process killed in between, and a failing store. A power cut itself cannot be simulated there; the order of the calls is checked with `strace`.
- ctest `install_script`: the announcement for a fresh card, a second run, a changed name and a name with `&` and `<`; the three results of the check.
- On the development Pi: the document followed step by step with the standard `sftp` program and a temporary announcement (`avahi-publish`), with no change to the system.
- `tools/golden_replay.sh`: every recorded byte as before.

## Risks / Trade-offs

- [Saving takes longer] → A few seconds, whatever the length (table above); the phone shows `finalizing` as today.
- [`syncfs` waits for everything on the card, also other programs' files] → Nothing else writes much on a scanner.
- [A download slows the capture through the shared card] → The client pauses (D5), but a client could ignore it. Task 4.2 measures a download during a recording.
- [The scanner's password is stored on the PC] → dMapper decides how; the read-only key avoids it.
- [The search does not work on a network] → Host name or address typed by hand.
- [Not tested on Debian 13] → Tested on the new card, together with `scanner-install-script` group 5.

## Migration Plan

1. Build groups 1 to 3, merge into `main`, release the next version with an updated package.
2. Install it on the scanner. Going back to `v27.1a` works as for any version; the announcement stays and is harmless.
3. dMapper's version with the download can come before or after: it also works with `v27.1a` and a typed host name.
