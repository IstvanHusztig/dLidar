# Spec Delta

## Purpose

Powering the scanner off from a remote client (the phone), the same way as the push button's 5 s hold.

## ADDED Requirements

### Requirement: Shutdown command
dLidar SHALL accept the request `system.shutdown` without arguments from a remote client when it can power the device off, and SHALL list it in `hello`'s `commands` then. Without power control it SHALL NOT list it, and a request for it SHALL get the unknown-command error. The answer SHALL be immediate: `{"accepted":true}` for the first request, `{"accepted":false}` while a shutdown is already under way (nothing new starts).

#### Scenario: Idle scanner
- **WHEN** the scanner is idle and the phone sends `{"id":5,"cmd":"system.shutdown"}`
- **THEN** it answers `{"id":5,"ok":true,"result":{"accepted":true}}` and powers off no earlier than 2 s later

#### Scenario: Second request
- **WHEN** a shutdown was accepted and another `system.shutdown` arrives before the power-off
- **THEN** the answer is `{"accepted":false}` and the power-off happens once

#### Scenario: No power control
- **WHEN** dLidar runs without power control
- **THEN** `hello` does not list `system.shutdown`

### Requirement: Save before power-off
A recording that is preparing, running or being saved SHALL be stopped (a start-up abandoned) and saved completely before the power-off; the request SHALL NOT be refused because of it. The `state` events of that recording SHALL still be sent.

#### Scenario: Shutdown during a recording
- **WHEN** a recording is running and `system.shutdown` is accepted
- **THEN** the recording is stopped and saved (Finalizing, then Idle) and only then the device powers off

### Requirement: Refused power-off
If the system refuses the power-off, dLidar SHALL print the same warning as for the button's long press and keep running; a later `system.shutdown` SHALL be accepted again.

#### Scenario: Missing polkit rule
- **WHEN** `systemctl poweroff` fails
- **THEN** the warning names `systemd/50-dlidar-poweroff.rules`, dLidar keeps running, and the next `system.shutdown` answers `accepted:true`
