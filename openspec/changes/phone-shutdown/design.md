# Design

## Context

`ButtonCommands::OnLong` (`src/app/button_commands.h`) stops any recording, waits with `ScannerController::WaitIdle()` until it is saved, then calls `PowerOff()` (`src/app/power.cpp`, `systemctl poweroff`, allowed by `systemd/50-dlidar-poweroff.rules`). It runs on the button's thread and blocks it. Phone commands run on the phone loop's thread (`PhoneServer`, private `GMainContext`), which must never block: the answer, the `state` events and the BLE link all run there.

## Goals / Non-Goals

**Goals:** the same behaviour as the button's long press, triggered from the phone; the answer leaves before the link goes down; no new system right.

**Non-Goals:** a reboot command; cancelling a shutdown once accepted (the app cancels during its own 5 s countdown); refusing new button starts during the short window before the power-off.

## Decisions

1. **Port `PowerControl` (application).** `bool RequestShutdown()`: starts "save any recording, then power off" in the background and returns at once; false if one is already under way. `DeviceApi` takes an optional `PowerControl *` and offers `Shutdown()`; without it `PhoneServer` does not register `system.shutdown`, so `hello` does not list it. *Alternative:* a `std::function` in `PhoneServer`. Rejected: the decision belongs to the remote API, next to `Start`/`Stop`, and the port keeps the core free of process calls.
2. **`PowerDown` (composition root, `src/app/power_down.h`)** implements `PowerControl` with its own thread: `StopRecording()`, `WaitIdle()`, wait until `min_delay` (2 s) has passed since the request, then `power_off()`; on false the button's warning. The destructor joins the thread. `ButtonCommands::OnLong` keeps running synchronously on its thread but uses the same `SaveAndPowerOff` function, so both paths stay the same.
3. **Save first, never `busy`.** A running or preparing recording is stopped and saved, a finalizing one is waited for; the answer is always `accepted:true` for the first request. That lets the app enable the button during a recording.
4. **Answer `{"accepted":bool}` only.** No state field: the `state` events report the saving. A duplicate request gets `accepted:false` (nothing new started).
5. **Delay 2 s** (the app asked for at least 1 s): measured from the request, so a long save adds nothing.

## Risks / Trade-offs

- [A button start between Idle and the power-off] → the recording is stopped by systemd's SIGTERM, which finalizes normally; no data lost. Not guarded.
- [Power-off refused] → warning in the journal (visible through `log.get`); the app already closed the link and shows "shutting down". The user sees the LED stay off and the Pi still up; documented.
- [Testing the real power-off on the dev board powers off the machine the session runs on] → tests use a fake `power_off`; the real path is the existing, already tested `PowerOff()`. The user checks the halt time and LED on the device.
