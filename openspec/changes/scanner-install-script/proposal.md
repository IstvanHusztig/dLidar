# Proposal

## Why

The scanner runs on the development Pi's SD card, so the development Pi cannot be used. That card was set up by hand, and only part of the setup is written down (`docs/manual.html`, `docs/livox_mid360s.md`). The scanner needs its own card: flash a fresh Raspberry Pi OS, run one script, and it scans.

## What Changes

- **A package built on the development Pi.** One command there builds dLidar and packs the program, its library, its settings, the service files, the tools and the install script into one file, named after its version. The scanner needs no source code, compiler or GitHub access.
- **A `release` branch.** Work goes to `main` as before. A release moves `release` to a tested state of `main` and gives it a version number (`v27.1a`: the first release of 2027, an alpha). Packages for the scanner are built from there, so each one can be traced to one released state.
- **An install script inside the package.** Run once with `sudo` on a fresh Raspberry Pi OS (64-bit), it sets up everything dLidar needs:
  - missing system packages;
  - the program in a versioned folder under `/opt/dlidar`, the settings in `/etc/dlidar/dlidar.toml`, the recordings folder;
  - the sensor's Ethernet connection, from the addresses in the settings;
  - Bluetooth for the phone link, the rights to join Wi-Fi and to power down, a log that survives a reboot;
  - the service, started at every boot.
- **Checks before and after.** It stops before changing anything on an unsuitable system, and ends with a check that says what works and what does not (service, phone link, Bluetooth, sensor).
- **It can be run again**, with the same package to repair or after a settings change, or with a newer one to update. It keeps the settings, recordings, paired phones and Wi-Fi networks.
- **A guide** in the manual: from flashing the card to the first recording, and returning the old card to the development Pi.

Out of scope:
- **Updates from the phone app** (planned for next year, a change of its own). This change only chooses a layout they can use.
- A ready-made SD card image.
- Building on the scanner.
- Copying recordings or paired phones from the old card.

## Capabilities

### New Capabilities
- `scanner-installation`: how a fresh Raspberry Pi becomes a working scanner: the package, what the install script checks and sets up, what it keeps when run again, and how it reports the result.

### Modified Capabilities

None. The program, the service and the settings keep their behaviour.

## Impact

- **New:** `installer/make_package.sh` (development Pi), `installer/` (install script and its helpers), a ctest for them, a section in `docs/manual.html`, `docs/releasing.md`, the branch `release` and its version tags.
- **Reused as they are:** `systemd/dlidar.service`, the two polkit rules, `dlidar.toml`, `tools/pair.sh`, `tools/phone_client.py`.
- **No C++ change**, so recordings, the phone protocol and what dMapper reads stay the same. Only the version text in `timingNNNN.json` and `info.get` now reads `v27.1a` instead of a commit number.
- **The development Pi** keeps running dLidar from the repository. The script refuses to replace that setup.
- **Hardware:** the final test needs a spare SD card, a Pi 5, the Mid-360S and the phone.
