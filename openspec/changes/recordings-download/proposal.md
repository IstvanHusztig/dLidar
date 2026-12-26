# Proposal

## Why

Recordings are copied from the scanner to the PC by hand with WinSCP. dMapper should do this itself: find the scanner on the Wi-Fi, show its recordings and download the ones the user selects. The transfer uses SFTP, which every scanner already has through SSH (user's decision, 2026-12-26).

This change is the dLidar side. dMapper's part is planned and built in its own project; the contract between the two is written here.

## What Changes

- **The scanner announces itself on the Wi-Fi.** The install script sets this up, so dMapper finds the scanner by its station name, without an IP address.
- **A contract for client authors**, `docs/recordings-download.md`: how to find the scanner and log in, where the recordings are, how to tell a finished recording from one still being recorded or saved, what to show in a list, how to continue a broken download, and how to turn a scan's name into a Windows folder name.
- **"Finished" becomes reliable after a power cut.** Today dLidar deletes a recording's raw points right after writing the point cloud, while parts of it may still be only in memory. A power cut in the seconds after saving can therefore lose the recording. The raw points will be deleted only once the recording is on the card.
- **The check covers it:** `install.sh --check` also reports the announcement, SFTP and whether a password login is possible.

Out of scope:
- Everything inside dMapper: its window, its SFTP library, where it stores files and logins.
- Deleting or renaming recordings from the PC. The phone app does that.
- A download server inside dLidar, and downloads over Bluetooth or through the internet.

## Capabilities

### New Capabilities
- `recordings-download`: how a program on the same network finds the scanner, recognizes finished recordings and downloads them.

### Modified Capabilities
- `recording-layout`: a recording's raw points are deleted only once the finished recording is safely on the card.

## Impact

- **Effect on dMapper's input:** none. File names, contents, units, axes and timestamps stay the same, and so does the recording format version.
- **Code:** the end of saving in `src/adapters/storage/` (one step before the raw points are deleted). Saving takes up to a few seconds longer (measured: 4.4 s and 1.3 s for recordings of 2 and 11 min).
- **Installer:** the announcement, the package `avahi-daemon` if it is missing, two more lines in the report. It needs a new release after `v27.1a`.
- **Docs:** `docs/recordings-download.md` (new), `docs/manual.html`, `docs/recording-format.md`, `docs/architecture.md`.
- **Phone protocol:** unchanged.
- **With `v27.1a`**, dMapper can already download by the same rules; the user then types the scanner's host name.
