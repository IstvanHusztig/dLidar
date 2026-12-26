# Tasks

## 1. Recordings safe on the card (D4)

- [x] 1.1 `FinalizePointsTemp`: store the point cloud before the rename, then the recording's files, and only then delete the raw points; a failure keeps them. `docs/recording-format.md` and the manual's section on saving describe it. Verify: ctest `test_datawriter` with a stop after each step and a failing store; `strace` shows the order; `tools/golden_replay.sh` finds every byte unchanged.
- [x] 1.2 Measure how much longer saving takes, for a replay of about 2 min and one of about 10 min. Verify: the times are noted in design.md.

## 2. The contract (D3, D5)

- [ ] 2.1 `docs/recordings-download.md`, version 1, with the rules agreed in D5; linked from `README.md` and `docs/architecture.md`. Verify: the dMapper agent has read it and confirms that it matches dMapper's plan.
- [x] 2.2 Follow the document on the development Pi with `sftp` and a temporary announcement: find, list, tell finished from unfinished (a replay in progress), download, break off, continue. Verify: every step works as written, and the copies are identical.

## 3. Installer (D2, D6)

- [x] 3.1 The announcement: file, `avahi-daemon` if missing, station name escaped; the manual says how to change the name. Verify with ctest `install_script`: fresh card, second run without changes, changed name, special characters, a power cut at every step.
- [x] 3.2 Report and `--check`: announcement, SFTP reachable, password login. Verify with ctest `install_script`: all working, SSH off (failed, with the remedy), keys only (notice).
- [x] 3.3 `docs/manual.html`: password login when flashing, downloading with dMapper, WinSCP as the way without it, and the announcement for the development Pi's hand-made setup. Verify: every command in it was run. (2026-12-26: the `sudo tee` into `/etc/avahi/services` was not, to leave this Pi's system as it is; its input was checked against Avahi's own file format.)

## 4. With the scanner and dMapper, with the user

- [ ] 4.1 The next release on the scanner's card. Verify: from the Windows PC the scanner is found by name, also after joining another Wi-Fi; a recording downloaded by dMapper is identical and can be processed; a download broken by switching the Wi-Fi off continues.
- [ ] 4.2 A 5 min recording during which a client ignores the rules and downloads all the time. Verify: lost packets and storage warnings are noted in design.md and compared with a recording without a download.
