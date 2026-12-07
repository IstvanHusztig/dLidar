# Proposal

## Why

The phone app gets a "Shut down" button (app question 38), so the user can power the scanner off without reaching the push button. The scanner already powers off on the button's 5 s hold (save any recording, then `systemctl poweroff`); the phone has no command for it.

## What Changes

- New phone-protocol command `system.shutdown`, no arguments, protocol stays 1. `hello` lists it when the scanner can power off (the composition root wires it in). Like every request it needs the bond.
- Answer at once: `{"accepted":true}`. A running recording is not refused: like the button's long press, it is stopped and saved first, then the Pi powers off. A second request while a shutdown is under way answers `{"accepted":false}` and starts nothing.
- The power-off comes at least 2 s after the answer, so the answer leaves over BLE before the link goes down. No event follows the answer (the `state` events of the saving recording still do).
- A refused power-off (polkit rule missing) prints the same warning as the button; dLidar keeps running.
- The service needs no new right: `systemd/50-dlidar-poweroff.rules` already allows `systemctl poweroff`.

## Capabilities

### New Capabilities
- `phone-shutdown`: powering the scanner off from a remote client: the command, its answer, saving a running recording first, the delay and the failure case.

### Modified Capabilities
None.

## Impact

- Code: new port `src/application/ports/power_control.h`; `DeviceApi::Shutdown()` (`src/application/remote/device_api.h`); `system.shutdown` in `PhoneServer` and its encoder in `protocol_codec.cpp`; `src/app/power_down.h` (a background "save, then power off" shared with `ButtonCommands`); `main.cpp` wires it in.
- Phone protocol: one added command, `docs/phone-protocol.md`. Older apps are unaffected.
- Recordings: unchanged (golden replay stays byte-identical).
- Tests: `tests/application/test_device_api.cpp`, `tests/adapters/phone/` (server: hello lists it, answer, second request), `tests/app/` (power-down: saves first, delay, refusal).
- Docs: `docs/phone-protocol.md`, `docs/manual.html`, `docs/architecture.md`, `CLAUDE.md`.
