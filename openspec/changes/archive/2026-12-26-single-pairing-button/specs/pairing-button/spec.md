## REMOVED Requirements

### Requirement: Pairing button wiring and setting
**Reason**: It described a second button beside the record button, with a check that both use different lines; the record button is gone (user decision, 2026-12-14).
**Migration**: "The pairing button is the only button" below, on GPIO 17.

### Requirement: Pairing window shown on the LED
**Reason**: The device has no LED (user decision, 2026-12-14).
**Migration**: None. The console and the journal print when the window opens and closes.

## ADDED Requirements

### Requirement: The pairing button is the only button
The pairing button SHALL be the device's only button: a push button between a GPIO line and GND, read with the internal pull-up and debounced (50 ms). Its line SHALL be `[pairing_button] gpio` (default 17, header pin 11, GND on pin 9).

#### Scenario: Default wiring
- **WHEN** a push button connects header pin 11 (GPIO 17) to GND and dLidar starts with no `[pairing_button]` section
- **THEN** dLidar reads that button as the pairing button

#### Scenario: Other pin
- **WHEN** the settings file has `gpio = 22` under `[pairing_button]`
- **THEN** dLidar reads the pairing button on GPIO 22

### Requirement: One dLidar at a time
Every mode of `bin/dLidar` SHALL hold an exclusive lock on `<output directory>/.dlidar.lock` while it runs. A second dLidar SHALL stop at start, before it touches a leftover recording or the sensor, with a message that another dLidar is running and how to stop the service. If the lock file cannot be opened, dLidar SHALL warn and go on.

#### Scenario: By hand next to the service
- **WHEN** the service runs and the user starts `./bin/dLidar --once`
- **THEN** it prints "Another dLidar is running …" and exits with code 2, and the service's recording and leftovers are untouched

#### Scenario: After a crash
- **WHEN** a dLidar was killed and a new one starts
- **THEN** the lock is free, because the kernel released it, and the new one runs
