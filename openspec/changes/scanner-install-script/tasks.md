# Tasks

## 1. Release branch and package (D1, D9)

- [x] 1.0 Branch `release`, created from `main` (11df319) on 2026-12-26, local. Verify: `git log -1 release` shows a commit of `main`.
- [x] 1.1 `installer/make_package.sh`: refuses anything but a tagged commit of `release` without uncommitted changes (`--test` allows it), builds, runs the tests, writes `installer/packages/dlidar-<version>-arm64.tar.gz` with program, library, settings, service files, `pair.sh`, `phone_client.py`, install script and `SHA256SUMS`; `installer/README.md` with the commands; `installer/packages/` in `.gitignore`. Verify: unpacked outside the repository, `ldd` finds every library, `liblaszip` from the package itself; the version in the name equals the one dLidar reports.
- [x] 1.2 `docs/releasing.md`: a release and an urgent fix step by step, and the numbering; `docs/tools.html`: the package command. Verify: both paths and each refusal of 1.1 are played through in a throwaway clone.
- [x] 1.3 `tools/git-hooks/review_gate.sh`: merges into `release` need an approval like merges into `main`. Verify in a throwaway clone: an unapproved merge into `release` is refused, an approved one and moving `release` forward to an approved commit of `main` go through, and `main` behaves as before.

## 2. Checks before any change (D3, D4)

- [x] 2.1 `installer/lib.sh` and `installer/settings.py`: the decisions without side effects: settings to network plan (both rows of D5), name rule as in `[phone] name`, system checks on collected facts. Verify with ctest `install_script`: every row and boundary, including the shipped `dlidar.toml`.
- [x] 2.2 `installer/install.sh`, step 1, and the test's stand-ins (D8): checksums, `sudo` user, Pi 5, 64-bit, Debian 12/13, NetworkManager, one Ethernet port, sensor, foreign dLidar service, session or internet over the Ethernet port, running recording, `config.txt` lines, `ldd`. Verify with ctest `install_script`: each refusal gives its message and leaves the temporary root unchanged.
- [x] 2.3 Verify on the development card: the script refuses, names the repository folder, and the service keeps running. (2026-12-26, with the test package `3e35886` as the normal user with a pretended user id 0, so it could not have changed anything.)

## 3. Installation (D2, D4 to D6)

- [x] 3.1 System packages, version folder, `current` link, settings, `--name`, recordings folder. Verify with ctest `install_script`: owners and rights, settings kept on a second run, the previous version kept and older ones removed.
- [x] 3.2 Ethernet profile, Bluetooth, polkit rules, journal, service. Verify with ctest `install_script`: the recorded calls and files for a first run, a second run leaves every file and the network plan as they were, and a changed `lidar_ip` leaves no old address.
- [x] 3.3 Verify with ctest `install_script`: a run stopped after each step, then repeated, ends like an undisturbed run; the previous version's script brings that version back.

## 4. Report and guide

- [x] 4.1 The report and `install.sh --check` (service, phone link through `status.get`, Bluetooth, Ethernet address, sensor). Verify with ctest `install_script`: all working, no sensor (success), service failing on a bad setting (dLidar's message shown, error).
- [x] 4.2 `docs/manual.html`: "Setting up a scanner": flashing (64-bit Lite, own host name, user, Wi-Fi with country, SSH), copying the package, installing, `--name`, pairing, `--check`, changing settings, updating, going back, returning the old card to the development Pi. The existing hand installation stays, marked as the one for the development Pi. `docs/architecture.md` and `CLAUDE.md` name `installer/`. Verify: every command and path in it exists in the package; group 5 follows it and fixes any gap found.

## 5. On the new card, with the user

- [ ] 5.1 Flash a card with the current Raspberry Pi OS Lite (64-bit) and follow the guide without the sensor. Verify: the script ends successfully with the sensor as a notice; after a reboot the app finds the scanner. Note the system's version, its journal setting and the time the script took.
- [ ] 5.2 With the sensor: verify that it is found with the Wi-Fi on 192.168.1.x, and that a 10 min recording has no lost packets.
- [ ] 5.3 Phone functions: verify pairing, pairing again after `pair.sh --forget`, joining a Wi-Fi network and rejoining after a reboot, the log from before the reboot, and power down.
- [ ] 5.4 Run the script again with the same test package. After the merge into `main`, release `v0.1.0` (`docs/releasing.md`), build its package and install it over the test package. Verify: `info.get` gives version `v0.1.0`; settings, recordings, paired phone and Wi-Fi networks are still there; the previous version's script brings it back.
- [ ] 5.5 Return the old card to the development Pi with its service turned off. Verify: the repository builds and its tests pass there, and the scanner works on its new card.

## Workflow follow-up

- Updates from the phone app (next year) are a change of their own, on the layout of D2: transfer, proof of origin, the right to switch versions, and automatic return after a failed start.
