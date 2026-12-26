# Tasks

## 1. Core

- [x] 1.1 Add the port `src/application/ports/power_control.h` (`RequestShutdown()`) and `DeviceApi::Shutdown()` with an optional `PowerControl *`; verify in `tests/application/test_device_api.cpp` that it forwards and that without power control it reports unavailable
- [x] 1.2 `src/app/power_down.h`: `SaveAndPowerOff` (shared with `ButtonCommands::OnLong`) and `PowerDown` (background thread, 2 s minimum delay, one at a time, refusal warning, accepts again after a refusal); verify in `tests/app/` with a real `ScannerController` and a fake power-off: idle, during a recording (saved before the power-off), the delay, a second request, a refusal

## 2. Phone protocol

- [x] 2.1 `PhoneServer`: register `system.shutdown` only with power control, answer `{"accepted":bool}` (`EncodeShutdownResult`), one console line (`phone: shutdown`); verify in the phone server tests that `hello` lists it only then, the answer, and the duplicate
- [x] 2.2 `main.cpp`: build `PowerDown` from the controller and `PowerOff`, pass it to `DeviceApi`; `ButtonCommands` uses `SaveAndPowerOff`; verify that the button tests still pass

## 3. Docs and checks

- [x] 3.1 `docs/phone-protocol.md` (command, answer, timing, no `busy`), `docs/manual.html` (phone section, power-down), `docs/architecture.md` (port), `CLAUDE.md`; verify that `ctest --test-dir build --output-on-failure` passes, including `architecture`
- [x] 3.2 `tools/golden_replay.sh HEAD`: recordings unchanged
- [x] 3.3 On the dev board with the service running the new build: `tools/phone_client.py hello` lists `system.shutdown` (the session does not send it: it would power off the machine it runs on); the user sends it from the phone and checks the halt time and the LED

  **2026-12-26:** sent from the phone several times since 2026-12-09 (journal: `phone: shutdown`); on 2026-12-14 the machine was down about 6 s after the command, and the service came back at the next boot. No LED any more.
