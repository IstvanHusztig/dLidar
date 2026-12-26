# pairing-button Specification

## Purpose
Defines the pairing button: the device's only push button, which opens the Bluetooth pairing window or forgets every bonded phone, and its wiring and setting.

## Requirements

### Requirement: Pairing button is optional
A pairing button that cannot be used (the line is busy or missing) SHALL only print a warning; dLidar SHALL run as usual, and the pairing window SHALL still open with `tools/pair.sh`. A button that is not wired SHALL simply never be pressed.

#### Scenario: Line busy
- **WHEN** another program holds GPIO 22 at dLidar's start
- **THEN** dLidar prints a warning naming `[pairing_button] gpio` and runs with the phone link

### Requirement: Short press opens the pairing window
A short press SHALL open the 2-minute pairing window, as `tools/pair.sh` does; a press while it is open SHALL open it anew for 2 minutes. It SHALL not change a running recording.

#### Scenario: Pair a phone in the field
- **WHEN** the user presses the pairing button and connects an unbonded phone with the app within 2 minutes
- **THEN** the phone pairs and the app works, without a shell on the Pi

### Requirement: Long press forgets every phone
Holding the pairing button for 5 s SHALL remove every bonded phone from the Pi and then open the pairing window, as `tools/pair.sh --forget` does. The console SHALL print how many phones were forgotten. It SHALL not change a running recording.

#### Scenario: Phone unpaired on its side
- **WHEN** the user has unpaired the scanner on the phone, holds the pairing button 5 s, and then connects the phone with the app
- **THEN** the old bond on the Pi is gone, the phone pairs anew, and the console printed `Bluetooth: forgot 1 phone`

#### Scenario: Lost phone
- **WHEN** a phone was lost and the user holds the pairing button 5 s
- **THEN** the lost phone can no longer connect, and the user's new phone can pair within 2 minutes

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
