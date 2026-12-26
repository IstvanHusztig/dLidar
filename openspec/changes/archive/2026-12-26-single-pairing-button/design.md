## Context

- `push-button-recording` gave the device:
  - a record button on GPIO 17 (short press: start or stop; 5 s: save and power off);
  - a status LED on GPIO 27.
- `phone-link-commands` added a pairing button on GPIO 22, and made the LED flash while the pairing window is open.
- The phone now does all of it: start, stop, shutdown, state, sensor status and warnings.
- The user decided: one button, for pairing, on GPIO 17, and no LEDs. A 5 s hold forgets the phones, then pairs.

## Goals / Non-Goals

**Goals**
- Remove every trace of the record button and the LED: code, settings, tests, docs.
- Keep the pairing button's behaviour, on the record button's old pin.
- Keep "only one dLidar at a time", which the record button's busy line used to give.

**Non-Goals**
- Any change to recordings, the phone protocol, or how the pairing window works.

## Decisions

1. **GPIO 17 by default, still optional.** The phone is the main control, so a missing or busy line only warns. Before, a busy record-button line stopped the service; the pairing button never did.
2. **Old sections stop the start.** `[button]` and `[led]` fail at the section header with a hint, like `pairing_at_start` and `target_chunks` before them. A silent ignore would hide a wiring that no longer does what the file says. The duplicate-line check is gone, because only one line is left.
3. **The LED hook goes from the phone adapter.** `on_pairing` existed only for the LED. Nothing else uses it, and the console already prints when the window opens and closes.
4. **A lock file instead of the busy GPIO line.**
   - `InstanceLock` (`src/app/instance_lock.h`) takes `flock(LOCK_EX|LOCK_NB)` on `<output directory>/.dlidar.lock`, in every mode (`--finalize` and `--once` included), right after the settings.
   - The kernel releases the lock when the process ends, even after a kill.
   - The file sits in the output directory because the service and a run by hand share it (same user), while their runtime directories differ (`/run/dlidar` and `$XDG_RUNTIME_DIR`).
   - The scan list skips dot files and plain files, and dMapper reads only scan folders, so the file is invisible to both.
   - Without the directory, dLidar only warns, as before (recording would fail there anyway).
5. **`ButtonInput` and `PressDetector` stay unchanged**, apart from comments. They already serve the pairing button.

## Risks / Trade-offs

- An old `dlidar.toml` stops the service until it is edited. This is intended (decision 2). The repository's file is updated.
- The hardware must be rewired: the pairing button moves from pin 15 to pin 11. Until then a short press does nothing, and `tools/pair.sh` still works.
