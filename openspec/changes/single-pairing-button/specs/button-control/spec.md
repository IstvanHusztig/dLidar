## REMOVED Requirements

### Requirement: Button wiring and debounce
**Reason**: The record button is removed; the device's only button is the pairing button (user decision, 2026-12-14).
**Migration**: The pairing button uses the same wiring and debounce on GPIO 17 (`pairing-button`).

### Requirement: Short press starts and stops a recording
**Reason**: Recordings are started and stopped from the phone.
**Migration**: `recording.start` / `recording.stop` (phone protocol), or `--once` and a signal for tests.

### Requirement: Long press shuts the device down
**Reason**: The 5 s hold of the only button now forgets the phones and opens the pairing window.
**Migration**: The phone's `system.shutdown` (save any recording, then power off).
