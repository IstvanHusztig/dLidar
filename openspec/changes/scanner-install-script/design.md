# Design

## Context

What the scanner's card has today that a fresh one does not (read from the running system, 2026-12-26; Raspberry Pi OS on Debian 12, Pi 5):

| Item | Today | Written down |
|---|---|---|
| Program | `~/dLidar/bin/dLidar`, `bin/lib/liblaszip.so.8` | yes |
| Service, 2 polkit rules | placeholders `USER`, `REPO` filled in by hand | yes |
| Bluetooth | `ControllerMode = le` in `/etc/bluetooth/main.conf` | yes |
| Ethernet | NetworkManager profile `lidar` on `eth0`: `192.168.1.5/32`, route `192.168.1.109/32 src 192.168.1.5`, never default | partly: how to change it, not how to create it |
| Recordings folder | `~/PointCloudDump`, must exist | yes |
| Persistent journal | `/var/log/journal` exists | no |

Facts that shape the approach:
- dLidar reads `dlidar.toml` one folder above the folder of its real binary (`DefaultSettingsPath()` resolves `/proc/self/exe`).
- Recordings go to `/home/$USER/PointCloudDump`.
- Besides LASzip it links only to GLib/GIO, libsystemd and the C/C++ runtime. It needs at most GLIBC 2.35 and GLIBCXX 3.4.30, neither newer than what Debian 12 ships.
- The phone's Wi-Fi setup never touches Ethernet profiles.
- The card in the scanner is the only place where the current setup runs, and it goes back to the development Pi.

## Goals / Non-Goals

**Goals:**
- One command on each side.
- Every hand-made setting comes from a file in the repository.
- A layout that a later update from the phone app can use without moving files.

**Non-Goals:**
- Automatic return to the old version after a failed update. That belongs to updates from the app, where nobody is at a terminal; here the user runs the old version's script.
- Package signing (same reason).
- Changing the build type. The package holds the same Debug build that is tested.
- An uninstaller: the card is flashed again.

## Decisions

### D1: A `tar.gz` with an install script, not a `.deb`
`installer/make_package.sh` checks that it stands on a release (D9), builds, runs the tests, and writes `installer/packages/dlidar-<version>-arm64.tar.gz` with a `SHA256SUMS` over its files. On the scanner:

```bash
tar xzf dlidar-<version>-arm64.tar.gz
sudo ./dlidar-<version>/install.sh --name Scanner-1
```

Everything about it is in one folder, `installer/`: the package command, the install script, a README with the commands, and the finished packages in `installer/packages/` (ignored by git: they are large and a tag can rebuild them).

A `.deb` would bring dependency handling, but the network, the user and the station name do not belong in package hooks, which must run unattended. It would still need a script beside it.

The checksums catch a damaged copy. They do not prove who made the package.

### D2: Versioned folders and one link
```
/opt/dlidar/releases/<version>/{bin,systemd,tools,install.sh,…}   root-owned
/opt/dlidar/current -> releases/<version>
/opt/dlidar/releases/<version>/dlidar.toml -> /etc/dlidar/dlidar.toml
/etc/dlidar/dlidar.toml            the scanner's settings, created once
/etc/dlidar/dlidar.toml.default    the installed version's defaults
```
- The service gets `REPO` = `/opt/dlidar/current`, so `systemd/dlidar.service` stays as it is. The `dlidar.toml` link in each version makes dLidar find the settings without `--config`, also when started by hand.
- A version is copied to a temporary name, synced and renamed. The `current` link is replaced by a rename. After a power cut, the link points to a complete old or new version.
- The current and the previous version are kept, older ones removed.
- An update from the app can later place a version and switch the link the same way.

Alternative: the same layout as the repository in the user's home. Rejected: an update would overwrite the running program, and the settings would lie among the program's files.

### D3: Bash, with Python for reading the settings
The script runs `apt-get`, `nmcli` and `systemctl`, so Bash fits. The settings are read with Python's `tomllib` (Python 3.11 in Debian 12, newer in 13), so there is no second hand-written parser. Only `--name` writes to the settings: it replaces the `name` line in `[phone]` and leaves the comments.

Decisions without side effects (settings → network plan, checks on collected facts) are functions of their own in `installer/lib.sh`, reading and editing the settings (with the name rule) is `installer/settings.py`, away from the commands that change the system.

### D4: Order of steps
1. **Check** everything the spec lists, plus `ldd` on the packaged binary (no missing library or version).
2. **System packages:** only missing ones are installed, so a run without internet works when all are there. No system upgrade.
3. **Files:** version folder, settings (only if absent), recordings folder, polkit rules, journal setting.
4. **Bluetooth** and **Ethernet**.
5. **Service:** switch the link, reload, enable, restart.
6. **Report** (also alone: `install.sh --check`).

A step first compares, and changes only what differs. That makes a second run safe and completes an interrupted one. The service is stopped only in step 5.

### D5: The Ethernet connection
The script owns one profile, `lidar`, bound to the Pi's only Ethernet port, and sets all its fields on every run, so no old address remains.

| Settings | Address | Route |
|---|---|---|
| `lidar_ip` set | `host_ip/32` | `lidar_ip/32 src host_ip` |
| `lidar_ip` empty | `host_ip/24` | — |

Both: never default route, no DNS, no IPv6, connect automatically with a higher priority than the system's own wired profile, which stays. The first row is what runs today, minus an address the Mid-360S does not use. The route metric is 700, above the Wi-Fi's 600 (today 300): with an empty `lidar_ip` and both in the same range, a lower one would send the Wi-Fi's traffic, a login over SSH included, to the sensor's port. It works beside any Wi-Fi, also one on 192.168.1.x.

With an empty `lidar_ip`, a Wi-Fi in the same range could take the traffic meant for the sensor, hence the warning.

### D6: Bluetooth, rights, log
- `ControllerMode = le` is set in `/etc/bluetooth/main.conf` as in the manual, with a backup before the first change. Bluetooth restarts on every run: after an interrupted one the file may be written but not yet read. Active `disable-bt` or UART flow-control lines in `config.txt` stop the script in step 1 with the line to remove; a fresh image has none.
- The polkit rules and the unit are filled in from the templates. The user name is checked against the pattern of normal Linux names first, because it ends up inside a rule.
- `/etc/systemd/journald.conf.d/90-dlidar.conf` sets `Storage=persistent` and `SystemMaxUse=200M`. Newer Raspberry Pi OS images may keep the log in memory only (to be checked on the flashed card, task 5.1); then the phone would lose the log at every reboot. The number 90 makes it win over a lower-numbered file of the system.

### D7: Supported systems
Debian 12 (what the scanner runs now) and 13 (the current Raspberry Pi OS), 64-bit, Lite recommended. The binary is built on Debian 12 and runs on newer systems, not on older ones. If the development Pi moves to Debian 13, its packages may no longer run on 12; the `ldd` check in step 1 catches that.

Only the version flashed for the final test is proven. The other passes the checks but is named as untested in the manual.

### D8: Tests without a scanner
ctest `install_script` runs the script against a temporary root folder with stand-ins for `apt-get`, `nmcli`, `systemctl` and `rfkill` that record their calls and hold a small state. It covers the refusals, a first run, a second run without changes, a new version, the way back, and an interruption at each step. It cannot prove that the real NetworkManager, BlueZ or polkit accept the result; the test on the flashed card does.

### D9: The `release` branch and version tags
One long-lived branch, `release`, next to `main`:

```
main      ──●──●──●──●──●──●──
                ↓        ↓
release   ──────●────────●────
             v27.1a    v27.2a
```

- **A release:** `release` is moved forward to a commit of `main` (`git merge --ff-only`), then gets an annotated tag `vYY.N`, plus `a` for an alpha. So a released commit is exactly one that was reviewed and tested on `main`.
- **An urgent fix** while `main` holds unfinished work: a branch from `release`, reviewed as usual, merged into `release` and tagged (`v27.2a`), then `release` merged back into `main`. After that `release` can move forward again.
- **Numbers** (user, 2026-12-26): `v27.1a` is the first release of 2027, an alpha. Every release takes the next number, also a fix.
- **The version comes from the tag:** the build already runs `git describe --always --dirty`, which gives `v27.1a` on the tagged commit and `v27.1a-5-g1a2b3c4` five commits later. No version number is written in a file.
- **Review:** the push hook already asks for an approved architecture review on every branch, and the commits of `main` have it. The merge hook covers only `main`; it is extended to `release` for the urgent fixes.
- **Packages** are not stored in git. The tag can rebuild one. Each is attached to its tag as a GitHub Release: it stays there next to its code, and updates from the app could load it from there. Google Drive would do as a second copy; WeTransfer links expire.

Alternatives: one branch per version (`release/0.1`) only pays off when several versions are maintained at once, and there is one scanner line. Tags on `main` alone would do for tracing, but leave no place for an urgent fix.

## Risks / Trade-offs

- [The binary or BlueZ behaves differently on Debian 13: pairing, re-pairing after `--forget`, joining Wi-Fi] → All phone functions are tested on the flashed card (5.3). The old card stays untouched as a fallback until then.
- [NetworkManager on Debian 13 may store profiles in another place] → The script uses only `nmcli`, never profile files.
- [The Ethernet profile without the extra address of today's setup was never tested] → First check with the sensor (5.2).
- [Two scanners with the same name when the old card goes back] → `--name` at installation tells them apart. The old card's service stays on: other scanners in range do not disturb the phone.
- [Same host name on both Pis] → The guide sets another one when flashing.
- [No time from the network or a clock battery: wrong recording dates] → Same as today, not part of this change.

## Migration Plan

1. Merge this change, with `feature/blind-passage-speed`, into `main` and release `v27.1a` (user's decision, 2026-12-26: an alpha before the test on a card).
2. Test it on a newly flashed card (group 5).
3. What the test finds is fixed in the next release, installed over the first, which also tests updating.
4. Copy the recordings still needed. The old card goes back to the development Pi, with its service left on.

Way back at any time: put the old card into the scanner.
