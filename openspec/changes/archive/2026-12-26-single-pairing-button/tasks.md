## 1. Remove the record button and the LED

- [x] 1.1 Delete `button_commands.h`, `status_led.*`, `led_pattern.h` and their tests; remove `GpioLine::OpenLed`, `LedLine`; update CMake
- [x] 1.2 Remove the phone link's `on_pairing` hook (`BleOptions`, `BluezPeripheral::Options`, `ShowPairing`)
- [x] 1.3 `main.cpp`: only the optional pairing button (`PairingButtonCommands`), the ready text, comments

## 2. Settings

- [x] 2.1 `[pairing_button] gpio` default 17 (`kPairingButtonGpio`); drop `button_gpio`, `led_gpio`, the duplicate-line check
- [x] 2.2 `[button]` / `[led]` stop at the section with a hint; tests; `dlidar.toml`

## 3. One dLidar at a time

- [x] 3.1 `InstanceLock` in every mode; message and exit 2 when busy, warning when unavailable
- [x] 3.2 Test `instance_lock`

## 4. Docs, checks, live

- [x] 4.1 Manual (wiring, service, settings, layers, threads), architecture, CLAUDE.md, livox_mid360s, systemd comments, code comments
- [x] 4.2 Build, ctest, golden replay (L2 and Mid-360S logs) byte-identical
- [x] 4.3 Architecture review, push, restart the service; check the ready text, the pairing button warning or press, and a second `bin/dLidar` being refused
- [x] 4.4 Rewire the pairing button to pin 11 / GPIO 17 and test a short press and a 5 s hold (user, hardware)

  **2026-12-26:** moved to `add-livox-mid360s-sensor` 8.6 with the other hardware checks (postponed by the user, 2026-12-14); **not tested yet**.
