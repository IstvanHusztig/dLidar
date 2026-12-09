## Context

- The service opens a fresh Livox-SDK2 session at each recording's `Prepare`, through `DeferredSensor`. It keeps the stopped sensor until the next recording, so finalization can read its diagnostics. Between recordings the `ScannerController` worker slept on its condition variable and nobody read the sensor.
- `LivoxHealthTracker` keeps the latest status push (about 1/s, also while not streaming), but it never says when that status is old.
- `recording.stop` in Error answered `accepted: false`.

## Goals / Non-Goals

**Goals**
- The phone always has the sensor's connection and work state. Every change is pushed.
- The sensor is never left sampling while no recording runs.
- The phone can leave Error.

**Non-Goals**
- How the app shows any of this.
- Watching an L2 beyond keeping its connection: it reports no status.
- Changing any recorded byte.

## Decisions

1. **The worker watches.** `ScannerController::WorkerLoop` waits with a 1 s timeout. On a timeout, with no start pending, it calls `LidarSensor::Watch()` and then publishes `SensorStatusOf(sensor)` when `SameSensorStatus` says it changed.
   - Recordings run on the same thread, so `Watch()` never overlaps `Prepare`, the capture or `Stop`. No locks are added in the adapters.
   - Alternative: a thread in the Livox adapter. Rejected: it would race `Prepare` and `Stop` for the sensor's commands.

2. **The watch lives in `DeferredSensor`, switched on only by `main.cpp`.** `Watch()` does the following:
   - it opens a connection when there is none; it retries every 15 s after a failure and keeps `why` as the cause;
   - it passes `Watch()` on to the open sensor;
   - once any connection has reported its health, it drops a connection whose `Health()` has been empty for 5 s, with the cause "the sensor sends no status …", and reconnects after 15 s.

   Requiring a report first keeps an L2, which never reports, from reconnecting forever. After a failed `Prepare`, the kept health is cleared at the first `Watch()` (the start error has used it by then), and the reconnect waits 5 s. `replay_capture` and the tests build no `DeferredSensor` with watch, so the golden replay is unchanged.

3. **Staleness in the tracker.** `LivoxHealthTracker::Health()` and `WorkState()` return nothing once the last status is more than 5 s old. The push comes about every second, so 5 s is five missed pushes. `SensorHealth::state` is the work state's name.
   - During a recording the stale reading changes nothing. The start and silence errors only add a fault text when one is current.

4. **Keeping the Mid-360S idle is the adapter's job.** `LiveLivoxSource::Watch()` runs only between `Stop` and the next `Prepare` (`active_`). If it sees sampling (1) or motor start-up (6) 3 times in a row, it sends `SetLivoxLidarWorkMode(idle)`, waits for the answer for at most 2 s, and logs a warning.
   - This also covers the sensor's power-up default (it samples) and an idle command lost with the cable out.
   - Three checks keep it from acting on the states the sensor passes through while it stops.

5. **One status type for every channel.** `SensorStatus {connected, cause, health}` goes through `DeviceEvents::OnSensor`. During a recording, `HealthMonitor::Check` publishes it on change through `RecordedEvents` → controller. Between recordings the controller publishes it.
   - The controller keeps the last one it published, so the two sources do not repeat each other.
   - The console prints nothing: the adapter already writes the journal lines.

6. **Phone.**
   - The `sensor` event's data is `{connected, state|null, fault, warning, text|null, cause|null}`.
   - `status.get` carries `sensor`, which is null until the first status.
   - `hello` lists the event.
   - Like the state, a backlogged client keeps only the latest status, and the dropped ones are counted. The mailbox never drops the latest status.

7. **A repeated open failure is printed once.** The service retries every 15 s with the cable out. `Reason()` in `live_livox_source.cpp` prints a text only when it differs from the last one it printed, so the journal is not flooded.

8. **Stop in Error** (commit 97ea602):
   - `DeviceControl::ClearError()` sets Idle only when no start is pending and every accepted recording has reported its state;
   - `DeviceApi::Stop` calls it in Error.

## Risks / Trade-offs

- **The SDK is open between recordings.** It holds its UDP ports, but that is the same as after a successful recording today.
- **Reconnecting re-inits the SDK** (Uninit/Init) at most every 15 s while the link is up but the sensor is silent. Each reconnect writes one "Livox SDK … started" line.
- **An unreachable L2 under watch** is opened again every 15 s, and the L2 SDK prints its own failure line each time (the Livox `Reason()` dedupe does not cover it). Accepted while no L2 is in use.
- **Change detection is kept twice**: `HealthMonitor` starts fresh each recording, so it may repeat the controller's last status once at a recording's start. That is harmless: the phone shows the same thing again.
- **Idle is forced while no recording runs.** Someone testing the sensor with Livox Viewer while dLidar's service runs will see it set back to idle. The service must be stopped for that, as it must already be for `bin/dLidar` by hand.
