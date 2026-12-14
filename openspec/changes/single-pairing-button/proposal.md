## Why

The scanner is controlled from the phone. The user decided on 2026-12-14 that the device has **one button only, for pairing**, and **no LEDs**:

- The record button (start, stop, and a 5 s hold for power-down) and the status LED go.
- They came from `push-button-recording`; the pairing button came from `phone-link-commands`, as a second button.
- Recording control and the device's state are the phone's job: `recording.start`, `recording.stop`, `system.shutdown`, and the `state`, `sensor` and `warning` events.

## What Changes

- **One button, the pairing button, on GPIO 17 (header pin 11, GND on pin 9).** This is the pin the record button used.
  - A short press opens the 2-minute Bluetooth pairing window.
  - A 5 s hold forgets every bonded phone, then opens the window.
  - It stays optional: an unusable line only warns, and `tools/pair.sh` still works.
- **BREAKING (settings):** `[button]` and `[led]` are removed. A settings file that still has them stops at start with the line number and a hint. `[pairing_button] gpio` now defaults to 17 (was 22).
- **Removed:**
  - the record button's commands (`ButtonCommands`);
  - the status LED (`StatusLed`, `LedOn`, `GpioLine::OpenLed`, `LedLine`);
  - the phone link's LED hook (`BleOptions::on_pairing`, `BluezPeripheral::Options::on_pairing`);
  - their tests.
- **Power-down only from the phone.** `system.shutdown` still saves any recording, then powers off; the polkit rule stays.
- **One dLidar at a time.** Until now the record button's busy GPIO line stopped a second `bin/dLidar` next to the service. Now every mode holds a lock (`flock`) on `<output directory>/.dlidar.lock`, and a second dLidar stops before it touches a leftover recording or the sensor.
- No recording byte changes.

## Capabilities

### New Capabilities
<!-- none -->

### Modified Capabilities
- `pairing-button`: the only button, on GPIO 17. The LED requirement goes.
- `button-control`: removed (no record button).
- `status-led`: removed (no LED).
- `device-settings`: the `[button]` and `[led]` settings go; old files stop with a hint.

## Impact

- **Code:**
  - `src/adapters/gpio/` (input only);
  - `src/app/main.cpp`, `settings.*`, `device_config.h`, new `instance_lock.h`;
  - `src/adapters/phone/` (the `on_pairing` hook removed);
  - CMake.
- **Tests:**
  - removed: `button_commands`, `status_led`;
  - added: `instance_lock`;
  - updated: `settings`.
- **Docs:** manual (wiring, service, settings), architecture, CLAUDE.md, `dlidar.toml`, systemd comments.
- **Hardware:** move the pairing button's wire from pin 15 (GPIO 22) to pin 11 (GPIO 17); its ground goes from pin 20 to pin 9, or any GND.
- **App:** nothing to change. The phone already starts and stops recordings.
