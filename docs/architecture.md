# dLidar architecture

dLidar is the application of a handheld scanning device. It records a LiDAR with an IMU (a Unitree L2 or a Livox Mid-360S, chosen in the settings file) into files that dMapper, our SLAM solution, processes. Over time the device gained a pairing button (its only button; it has no LEDs), a Bluetooth link to a phone, and possibly a different LiDAR. The code follows Clean Architecture (Robert C. Martin) so that those can be added without touching the recording logic.

The change that introduced this structure is `openspec/changes/archive/2026-10-27-clean-architecture-sensor-port/`.

## Layers and the dependency rule

```
src/
  domain/        entities and pure rules: no I/O, no vendor code
  application/   use cases and ports (interfaces the use cases need)
  adapters/      implementations of the ports: sensor, storage, console
  app/           composition root: configuration and wiring (main.cpp)
```

Outside `src/`, `installer/` puts dLidar on a scanner (package, install script; `docs/manual.html`, "Setting up a scanner"). It uses the finished program, the files in `systemd/` and the settings file, and no code depends on it.

Dependencies point inward only: `app` → `adapters` → `application` → `domain`.

| Layer | May include | Never |
|---|---|---|
| `domain/` | C/C++ standard headers, `domain/` | anything else |
| `application/` | the above + `application/` | adapters, `app/`, vendor or OS device headers |
| `adapters/<x>/` | the core + its own directory (incl. its `vendor/`) and its vendor library's headers | `app/`, another adapter |
| `app/` | anything | |

Enforcement:
- **Build:** the CMake targets give each layer only what it needs.
  - `dlidar_core` (domain + application) has only `src/` on its include path. It is headers only, except `dlidar_passage` (`src/domain/passage/*.cpp`), the blind-passage reading: the one heavy computation during a recording, always built `-O2`, because at `-O0` it takes longer than the 1 s window it computes. `dlidar_core` links it and nothing else of ours.
  - `dlidar_l2` adds the Unitree SDK, `dlidar_livox` adds Livox-SDK2 (submodule `external/Livox-SDK2`, its static library linked privately), `dlidar_storage` adds LASzip and `3rd/`, `dlidar_phone` adds nlohmann/json (`external/json`) and GLib/GIO, privately, `dlidar_journal` adds libsystemd (sd-journal), privately, `dlidar_gpio`, `dlidar_network` and `dlidar_console` add nothing.
  - The core and its tests therefore build without the SDK or LASzip.
- **Includes:** `tools/check_architecture.py --strict` (ctest `architecture`) checks every `#include` under `src/` against the table above.

## What lives where

**Domain (`src/domain/`)**
- `recording/`: the recorded data and the fixed file records.
  - `PointRecord`: 48 bytes, recording format 2.
  - `ImuSample`: an `imuNNNN.csv` row.
  - `PacketTiming`: a 40-byte `packetsNNNN.bin` record.
  - `SensorChunk`, `RecordingInfo` (with `kRecordingFormatVersion` and the timing JSON keys).
- `timing/`: IMU time alignment (`ImuTimeline`, `LowerEdge`, `ImuTimestamper`); see `docs/imu_lidar_time_alignment.md`.
- `geometry/`:
  - `AxisMap`, the device's mount: a signed axis permutation applied by select-and-negate, so values keep their exact bits.
  - `PointFilter`: the range and intensity rule.
- `passage/`: blind-passage detection (openspec `blind-passage-warning`, after dMapper's `tools/blind_passage.py`): `PassageSettings`, `ComputePassageReading` (one 1 s window: voxel centroids, flat pieces, the normals' scatter and its eigenvalues, the weak axis), `PassageTracker` (hysteresis plus persistence and the `limit`, as dMapper's rule: `PassageEvent` starts and ends with the mean reading and axis, `AxisMean`); the detector reads coordinates as the LAZ stores them (`LazCoordinate`, `src/domain/recording/point_record.h`), so live and replay readings equal dMapper's from the LAZ, `SymmetricEigen3` (cyclic Jacobi, no dependency).

**Application (`src/application/`)**
- `ports/`:
  - `LidarSensor`: the sensor contract. Its optional `Health()` (openspec `livox-diagnostics`) is the sensor's own report: `SensorHealth` (`fault` and `warning`, a readable `text`, `generation` / `warning_generation` counted up per new fault / warning), cached and non-blocking, with the sensor's own work `state`; empty when the sensor gives none or its last report is stale (the Mid-360S: older than 5 s). The optional `StartFailure()` says why the sensor is not available: why the last `Prepare` failed, or, between recordings, why the watch has no connection. The optional `Watch()` (openspec `scanner-recovery`) runs about once a second between recordings on the controller's worker, never during one.
  - `RecordingStorage`; `HasRoom` (after each `Append`, on the writer thread) stops a recording that would not fit on the disk, which is then saved normally.
  - `DeviceEvents`: an output channel. `OnSensor(SensorStatus)` (openspec `scanner-recovery`): the sensor's connection, cause and health, on each change a user would see. `OnSystem(SystemHealth)` (openspec `system-health`): the computer's CPU temperature and fan, on each change a user would see.
  - `DeviceControl`: the commands an input channel gives (`Status`, `StartRecording`, `StopRecording`, optional `ClearError()`); `ScannerController` implements it.
  - `StorageSpace`: free space where the recordings go (`FileRecordingStorage` implements it).
  - `SystemSensors`: the computer's own health (`Read()`: `SystemHealth` with the CPU temperature, the fan's duty in percent and its rpm, each empty when not offered); `SysfsSystemSensors` implements it.
  - `ScanStore`: the recording folders in the output directory (`List` a page newest first with a cursor, `Rename` never replacing, `Delete`, `Summary` (a scan's `ScanSummary`: its summary and warnings), `FolderName(location)`); `FileScanStore` implements it.
  - `PowerControl`: powering the device off for a remote client (`RequestShutdown()`: save any recording, then power off, in the background; false while one is under way); `PowerDown` in `src/app/power_down.h` implements it.
  - `WifiManager`: the scanner's Wi-Fi (`Link()`, a cached value; `Connect(network, limit, done)`, which saves a network only when joined and calls `done` once); `NmcliWifi` implements it.
  - `LogReader`: the scanner's log, one bounded page per `Read(query)` (newest first, a cursor for the next older page; `LogCursorError`, `LogUnavailable`); `JournalReader` implements it.
  - `StopToken`.
  - `PassageLog`: where the blind-passage detector's windows go (`AppendWindow`), written by its own thread; `RecordingStorage::OpenPassageLog()` gives the recording's (`FilePassageLog` writes `passageNNNN.tsv`).
  - `EventLog`: the recording's warnings and errors (`Append(warning, t)`), from any of its threads; `RecordingStorage::OpenEventLog()` gives the recording's (`FileEventLog` writes `eventsNNNN.tsv`), and `RecordingStorage::WriteSummary()` writes the scan's summary file after the last one (openspec `scans-summary`). `WarningKindName` and `Level` in `device_events.h` give each kind its name and level.
- `capture/`:
  - `CaptureTiming`: owns the time zero; applies the mount, m/s² → g and the filter; feeds `ImuTimeline`.
  - `ChunkAssembler`.
  - `RecordSession`: one recording, with a writer thread so the SD card never stalls packet reading. Every warning of the recording goes through its `RecordedEvents` (a `DeviceEvents` decorator): while the files exist, it writes each into the `EventLog` with the current recording time, then forwards it unchanged; a failing log costs only the row.
  - `LensMonitor`.
  - `HealthMonitor`: reads `Health()` at most once a second (`SessionConfig::health_check_interval`) and raises `sensor_fault` (level error, never dropped, `KeepWarning`) once per new fault and `sensor_warning` (level warning) once per new warning, not with a fault; on each change a user would see (`SameSensorStatus`, which also counts a move of the core temperature `core_temp_c` by 1 °C from the last published value) it publishes the sensor's status (`SensorStatusOf`: connected, cause, health with the sensor's `state` and `core_temp_c`) as `DeviceEvents::OnSensor`; `FaultText` ends the start error (`sensor_failed`) and the silence error (`sensor_silent`) with the sensor's fault. It never stops a recording.
  - `PassageMonitor`: the blind-passage detector of one recording on its own thread. The capture thread hands it each chunk's points (`Feed`, never waiting: one finished window may wait, a newer one replaces it and the older is logged as dropped); starts and ends become `blind_passage` / `blind_passage_end` warnings (`DeviceWarning::passage`) and log rows; a failure ends only the detector (`blind_passage_failed`, log only). It never changes what is recorded. `SessionConfig::passage` holds its settings; `DeviceStatus` carries `rec_t` (newest point time) and `passage_monitor`.
- `device/`:
  - `ScannerController`: the state machine and the command interface. `ClearError()` (openspec `scanner-recovery`) takes Error back to Idle once the failed recording's Error has reached the channels; `publish_mutex_` keeps that Idle and the worker's states in order. Between recordings its worker wakes once a second, calls `LidarSensor::Watch()` and publishes the sensor's status when it changed (`SensorStatusChange` in `capture/sensor_status.h`, the same rule as the recording's `HealthMonitor`, whose published status it also counts as the last one), so the phone always has the sensor's own state.
  - `EventHub`: fans events out to the output channels. An async channel's full queue drops its oldest event, never a blind-passage warning (`KeepWarning`).
  - `SystemMonitor` (openspec `system-health`): reads `SystemSensors` every 5 s on its own thread, recording or not, and publishes `DeviceEvents::OnSystem` on the first reading and on each change a user would see (`SystemHealthChanged`: 1 °C from the value last published, another fan duty, `fan_stopped` flipping (driven at 0 rpm in two readings in a row, so a spin-up does not count), a value appearing or going; never the rpm alone). It only publishes into the hub, so it never touches a recording.
- `remote/`: `DeviceApi`, the typed commands a remote client (the phone) may give, on `DeviceControl` and `StorageSpace`, independent of any transport or message format; `DeviceInfo`, `kProtocolVersion`. `Scans`: the recordings for a remote client on `ScanStore` and `DeviceControl`: the name rules (`ValidName`, `ValidNewName`), `busy` for the scan being recorded or saved (`Active()`: the location's folder in Recording/Finalizing), the `recording` flag of the list. `Shutdown()` forwards to an optional `PowerControl` (`CanShutdown()`: whether the command is offered). `Start()` / `Stop()` decide by the state they see (`Stop()` in Error clears it) and return a `CommandResult` (`accepted`, `state_seen`, `busy` for a start while saving); the check and the start are one `StartRecording` call, so they never race another input channel. `WifiSetup`: Wi-Fi setup by a remote client on `WifiManager`: the `wifi.connect` argument rules (`Check`, never echoing a value), one join at a time (`Begin`: `Accepted` or `Busy`, `kWifiConnectLimit` = 60 s), and what `wifi.status` reports (the link, `connecting` while its join runs, `last`: pending, then the outcome).
- `analysis/`: `ReplayPackets` (`bin/replay_packets`).

**Adapters (`src/adapters/`)**
- `unitree_l2/`: `UnitreeL2Sensor` over an `L2PacketSource`.
  - `LiveL2Source` is the SDK reader, with the start-up sequence and the 2 s backlog drain.
  - `SyntheticL2Source` replays a packet log.
  - `l2_conversion` and `l2_packet_state` handle the L2's packets.
  - `vendor/` holds Unitree's unmodified headers.
- `livox_mid360s/`: `LivoxMid360sSensor` over a `LivoxPacketSource` (`docs/livox_mid360s.md`).
  - `LiveLivoxSource` is the Livox-SDK2 reader: callbacks on the SDK's thread into a `LivoxPacketPool` that never drops, a best-effort start-up (commands may go unanswered) and the 2 s backlog drop. Its status callback (`SetLivoxLidarInfoCallback`) feeds a `LivoxHealthTracker` (`livox_health.h`, pure: the SDK's status JSON, the HMS table, the journal line per change, `Health()`); a failed start without a status asks once (`QueryLivoxLidarInternalInfo`).
  - `SyntheticLivoxSource` replays a packet log as Mid-360S packets (`livox_packet_builder.h`).
  - `livox_conversion` and `livox_packet_state` handle the Mid-360S packets (only the SDK's packed structs).
- `storage/`: `FileRecordingStorage`, `ContinuousDataWriter`, the LAZ encoder (the only LASzip user; it also reads a LAZ for the offline tools, `laz_reader.h`), the blind-passage windows (`FilePassageLog`, `passage_log_file.h`), the recording's warnings (`FileEventLog`, `file_event_log.h`), the scan's summary file (`summary_file.cpp`: its own small JSON writer and reader; written at the end of a recording and by recovery), recovery, packet log reading, and the crash guard. Given a station name (the device: `[phone] name`), `FileRecordingStorage` puts each recording into a new folder `<station>-scan-<nr>` and numbers its files `<nr>`; without one (replay tools, tests) it writes flat. `Location()` is the output directory until the first `Open()`, then the current or last scan folder. `FileScanStore` lists, renames (`renameat2(RENAME_NOREPLACE)`) and deletes the folders for the phone, and reads a scan's summary (its `summaryNNNN.json`, or for older scans `timingNNNN.json` and `eventsNNNN.tsv`, `scan_summary_reader.cpp`). The points temp file is deleted only once the recording is on the card (`store_on_card.h`), so a folder with a LAZ and without a temp file is finished: programs on the network rely on that (`docs/recordings-download.md`; they use the SSH server's SFTP, no dLidar code). `RecoverLeftovers` finishes flat leftovers of older builds (into `recovered_<time>/` on start) and then those inside scan folders, in place.
- `console/`: `ConsoleEvents`, the texts `bin/dLidar` prints.
- `gpio/`: the pairing button, the device's only button, on the Pi's header (`docs/manual.html`, "Wiring and pinout"; openspec `single-pairing-button`: no record button, no LEDs). `GpioLine` (an input with the pull-up) is the only code that sees `<linux/gpio.h>` (kernel GPIO uAPI v2, no library).
  - `ButtonInput`: its own thread, `PressDetector` (pure: debounce, short and long press), callbacks.
- `system/` (CMake `dlidar_system`): `SysfsSystemSensors` implements `SystemSensors` from the Pi 5's sysfs (openspec `system-health`), the only code that reads it: the thermal zone of type `cpu-thermal` (else the hwmon `cpu_thermal`) and the hwmon `pwmfan` (`pwm1` 0–255 as a percentage, `fan1_input`), looked up by name on each read because their numbers change between boots.
- `journal/` (CMake `dlidar_journal`): `JournalReader` implements `LogReader` through libsystemd's sd-journal, the only code that sees it (openspec `phone-link-logs`). It opens the journal for each read, on the caller's thread (the phone loop), matches the unit's lines and systemd's lines about it, and reads at most 5000 entries; `journal_text` is pure (levels, the UTF-8 cut).
- `networkmanager/` (CMake `dlidar_network`): `NmcliWifi` implements `WifiManager` through `nmcli` (openspec `phone-link-wifi`). Its own worker thread runs one job at a time: a join, or a refresh of the cached link every 5 s.
  - A join never scans. It adds an in-memory profile (`save no`, autoconnect off) and activates it. When joined, it saves the profile (`modify` autoconnect on) and deletes the older infrastructure profiles of that SSID (`ProfilesToReplace`). Otherwise it deletes the attempt and rejoins the previous profile. It never changes the sensor's Ethernet, another SSID or an access point.
  - `CommandRunner` is its only window to the system. `ProcessRunner` uses `posix_spawnp`, `LC_ALL=C`, no inherited descriptors, a timeout and `Cancel()`; it never logs an argument vector, which may hold the password. Tests script the answers.
  - `nmcli_helpers` are pure: the add arguments, outcomes from nmcli's exit codes and texts (the polkit hint for missing rights), and the terse parsers.
- `phone/` (CMake `dlidar_phone`): the phone link, protocol v1 (`docs/phone-protocol.md`), over the local socket and Bluetooth LE. The only code that sees nlohmann/json (`protocol_codec.cpp`) and GLib/GIO.
  - `PhoneEvents` (output channel, `hub.AddAsync`) writes into a `Mailbox` (bounded, progress coalesced, the latest state never dropped) and wakes the loop.
  - `PhoneLoop`: the link's own thread with a private `GMainContext`; every transport and the server run on it.
  - `PhoneServer`: framing (`LineFramer`), the command table over `DeviceApi` (`recording.start` / `recording.stop` and, with power control, `system.shutdown`, with `Scans`, `scans.list` / `scans.rename` / `scans.delete` / `scans.summary` (inline; a page fitted into one message by `EncodeScanPage`, a summary's events by `EncodeScanSummary`; a refusal for the active scan logged as a warning) too, each logged with the client's `Connection::Kind()`: `phone: start`, `local client: stop ignored, idle`; with a `WifiSetup`, `wifi.connect` / `wifi.status`, whose result comes back through `Post` (`PhoneLoop::Invoke` behind a gate that closes at shutdown) and goes as a `result` event to the requesting connection only, never held back; with a `LogReader`, `log.get`, read inline and fitted into one message by `EncodeLogPage`), per-connection `seq` and `dropped`, progress at most 1 Hz; `status.get` answers from the events the loop has seen, so it is never older than an event already sent.
  - `SocketTransport` (a `Connection` per client): the local Unix socket `dlidar.sock` (`$RUNTIME_DIRECTORY`, else `$XDG_RUNTIME_DIR`), mode 0600, at most 4 clients, 64 KiB unsent bytes per client before it is closed.
  - `BleLink` (pure, unit-tested with fakes): the BLE transport's logic. One phone at a time, its `Connection` (open while TX notifications are on), min(MTU−3, 512)-byte pieces (Android delivers at most 512) with the MTU from the phone's writes, a token bucket at 24 KiB/s, the 64 KiB cap, advertising off while a phone is connected, an idle phone disconnected after 30 s.
  - `BluezPeripheral` (BlueZ over D-Bus, asynchronous calls only): the GATT application (RX `encrypt-write`, TX `notify` + `encrypt-notify`), the advertisement, the adapter's name, the pairing window (Just Works agent, 120 s), `ForgetPhones` (`RemoveDevice` for every bonded device, then the window), and the `Pairable` guard (never pairable outside the window). It follows bluetoothd and the adapter and recovers on its own; problems only warn.
  - `PhoneLink`: what `main.cpp` starts and shuts down. BLE starts next to the socket, never when another dLidar answers on the socket. `OpenPairingWindow(forget)` is the one entry for the pairing button, `SIGUSR1` and `SIGUSR2`.

**App (`src/app/`)**
- `main.cpp`: CLI flags, the settings, recovery of leftovers, building the adapters (also the phone link with its `[phone]` settings, and `NmcliWifi` with `WifiSetup` for it; the Wi-Fi adapter is stopped before the phone link). Every mode first takes `InstanceLock` (`instance_lock.h`: a flock on `<output directory>/.dlidar.lock`), so a second dLidar stops before it touches a leftover or the sensor. Service mode (default, `systemd/dlidar.service`): waits for the phone's commands until a signal, with the optional pairing button (`ButtonInput`; an unusable line only warns) and the `SystemMonitor`; `--once`: one recording at once.
- `deferred_sensor.h`: `DeferredSensor`, the `LidarSensor` the controller gets: it opens the real adapter (SDK connection) on the recording worker in each `Prepare` and closes it after `Stop`, keeping the stopped adapter until the next `Prepare` because finalizing still reads its packet diagnostics. So the service starts and waits for the phone even when the sensor is off or unreachable; each recording gets a fresh connection, also after a failed start or a sensor restart. With watch (only `main.cpp`; openspec `scanner-recovery`), `Watch()` keeps a connection between recordings: it opens one (again every 15 s while that fails, the failure kept as the cause), passes `Watch()` on, and, once a sensor has reported its health, drops a connection silent for 5 s ("the sensor sends no status") to reopen it. The Mid-360S adapter's `Watch()` sets a sensor found sampling for 3 checks back to idle; its health is empty once the last status is 5 s old.
- `power_down.h`: `SaveAndPowerOff` (stop and save any recording, then `PowerOff()`; the warning on a refusal), used by `PowerDown`, the `PowerControl` for the phone's `system.shutdown` (own thread, power-off at least 2 s after the request, one at a time).
- `pairing_button_commands.h`: what the pairing button does (short: `OpenPairingWindow(false)`; 5 s: `OpenPairingWindow(true)`, forget first; without a phone link a warning).
- `settings.h/.cpp`: the settings file `dlidar.toml` in the project root (`--config PATH`), a strict TOML subset: which sensor, its endpoints and mount, the pairing button's pin (the removed `[button]` and `[led]` sections stop with a hint), the Mid-360S IMU setting, the IMU time mode. Unknown keys and bad values stop the start with the line number. The keys are listed in `docs/manual.html` ("Settings").
- `device_config.h`: the settings' built-in defaults (the sensors' endpoints, work mode and mount, the pairing button's pin (GPIO 17), the Mid-360S IMU setting, the phone link's `kBleEnabled` and `kBleName`, and the blind-passage thresholds the device ships, `kBlindPassageOn` / `kBlindPassageOff` / `kBlindPassagePersist`: dMapper's frozen rule of 2026-12-09). The other `[blind_passage]` defaults (window parameters, `limit`) are the detector's own, `PassageSettings` in `src/domain/passage/blind_passage.h`; that struct has no thresholds (persist 3), so the replay tools and core tests set theirs explicitly.
- `sensor_factory.h/.cpp`: the only code that knows every sensor adapter; opens the sensor the settings choose.
- `signals.h`: SIGINT/SIGTERM/SIGHUP stop (a second signal kills); SIGUSR1 asks for the Bluetooth pairing window (`tools/pair.sh`), SIGUSR2 to forget every phone first (`tools/pair.sh --forget`); the loop in `main.cpp` passes both to `PhoneLink`; fatal signals truncate the CSV.

## Data flow of a recording

```
input channel ──StartRecording──> ScannerController ──(worker thread)──> RecordSession
                                        │ states/warnings                │
                                        v                                │ Poll() per packet
                                    EventHub ──> console (sync)          v
                                             └─> phone (async)        LidarSensor (UnitreeL2Sensor)
                                                                         │ ImuReading / points (sensor frame, SI)
                                                                         v
                                        CaptureTiming: zero, mount, g, filter, ImuTimeline
                                                                         v
                                        ChunkAssembler ──SensorChunk──> queue ──writer thread──> RecordingStorage
```

The phone output channel, on its own thread:

```
EventHub ──(async)──> PhoneEvents ──> Mailbox ──> PhoneLoop thread (GLib) ──> PhoneServer ─┬─> SocketTransport ──> local clients
                                                                                           └─> BleLink ──> BluezPeripheral ──> phone (BLE)
```

States: Idle → Preparing (sensor start-up) → Recording → Finalizing (sensor stopped, files finished) → Idle. The state is Error if the recording failed, with a warning first:
- the sensor did not start (the L2 gives up after 10 s without a packet, or 60 s without its status; the Mid-360S if it is not found within 10 s, or sends no packet for 10 s or no points within 60 s); no files are written. The error names the cause the sensor gives (`StartFailure()`, or the reason its open failed) and, after `sensor_fault` (or `sensor_warning` for a held warning code), the sensor's own fault (`DeferredSensor` keeps both for the sensor it deletes)
- the sensor sent no points for 10 s during the recording (`SessionConfig::sensor_silence_timeout`, host time; IMU packets do not count, so an L2 that restarted is caught too); the capture stops, what was captured is written and the files closed
- the storage could not open or failed while writing; the capture then stops
- an exception (sensor, storage, out of memory); the chunks already captured are written and the files closed

Error lasts until the next start, or until a remote client's stop clears it (`DeviceControl::ClearError()`, back to Idle; openspec `scanner-recovery`).

A new start is accepted from Idle or Error. A start command in any other state is rejected, and the current state is returned. The state that `Status()` and `StartRecording` report is the one that decides: an accepted start reads Preparing at once, and the final Idle/Error is stored before the channels hear of it, so a channel may start the next recording from its `OnState(Idle)`.

The storage opens only once the sensor has started, so a recording that never started (sensor failure, stop during Preparing: Preparing → Idle) leaves no files for dMapper to read. It opens on the worker, before the writer thread starts and before Recording is published, so the Recording state already carries the recording's `location`; a storage that does not open ends the recording in Error without a Recording state.

The phone link is an output and an input channel: `PhoneEvents` runs on the hub's thread for it and hands events to its own loop thread through the mailbox; requests are answered on the loop from `DeviceApi` (a mutex copy of the status, a statvfs; `recording.start` / `recording.stop` call `ScannerController`, which never blocks on a recording, so the loop never waits). A stop from the phone saves the recording like a signal does. A client that does not read gets no events until it does (its latest state and progress are kept, the rest counted in `dropped`) and is closed past 64 KiB of unsent bytes, so no client can delay a recording. `wifi.connect` hands the join to `WifiSetup` and answers at once. `NmcliWifi` runs it on its own thread and never touches the sensor's Ethernet, so a join during a recording leaves the recording alone. The outcome comes back to the loop through `PhoneLoop::Invoke`, and `wifi.status` reads a cached link, so the loop never waits for NetworkManager either.

Threads: the controller's worker runs the recordings (capture loop, `CaptureTiming`, the events of the recording), each recording has a writer thread (storage, storage warnings), `SystemMonitor`'s thread reads the Pi's temperature and fan every 5 s and publishes changes into the hub, and, with `[blind_passage]` enabled, a detector thread (`PassageMonitor`: the windows, the passage files, blind-passage warnings; it gets points from the capture loop and never makes it wait). The sensor is only used by the worker and the storage, after its `Open()` and `Location()` on the worker, only by the writer. The chunk queue between them is not bounded, since dropping chunks would break the recording; past 50 waiting chunks a warning is sent.

### Capture integrity and confidence filtering

CaptureTiming has an explicit initialized flag for zero timestamps. Duplicate
or reordered point packets up to 50 ms old stay in packet diagnostics but do not
append points. Larger backward point-clock jumps stop capture; backward IMU
jumps over 50 ms stop it when sensor timing is active. Host fallback policy and
normal timestamps are unchanged. This guard does not detect every forward
clock discontinuity or sub-50-ms reset.

RecordSession catches capture faults before normal finalization, preserving the
valid partial chunk and pending IMU and ending in Error. ChunkAssembler also
cuts at 2048 packets to bound buffers when all points are filtered. Livox rejects
nonfinite IMU readings before handing them to the core. Confidence policies and
raw tag diagnostics belong to the Livox adapter; the core has no tag knowledge.

## Recordings are byte-identical

The restructure changed no output. `tools/golden_replay.sh` replays a packet log through a base revision and the working tree and compares every file and the console log; the base was `36ecead`, the commit before the restructure. Since recording format 3 (`docs/recording-format.md`) the default base is `c6174f1`. Rules that keep this true:
- Every target builds with `-ffp-contract=off`. Fused multiply-adds would make results depend on the optimization level.
- `AxisMap` never multiplies. A multiply turns −0.0 into +0.0 and changes the IMU CSV text.
- The L2 conversion keeps its sequential angle accumulation and float `std::sin`/`std::cos`.
- The time zero rule: the stamp of the first point packet that has points, set before that packet is converted, even if all its points are filtered out.
- The order of work within a packet is fixed: log record, state row, points, IMU released by the point packet. `ChunkReady` is checked after every packet.
- A point packet whose first point time is not after the last packet's (a duplicate or reorder up to 50 ms) is logged and gets its state row, but is neither converted nor fed to the timeline.

## SOLID

New code and refactors follow the SOLID principles on top of the dependency rule:
- **Single responsibility:** a class has one reason to change. `CaptureTiming` owns the timing, `ChunkAssembler` the chunks, `laz_encoder.cpp` is the only LASzip user (encoding, and reading for the offline tools). When a class gains a second job, split it instead of growing it.
- **Open/closed:** a new sensor, input or output channel is a new adapter wired in `main.cpp`, not an edit of the core (see "How to add …"). If a feature needs a core change, extend a port or add one rather than branching on the concrete adapter.
- **Liskov substitution:** every implementation of a port keeps its contract, so `FakeSensor`, `SyntheticL2Source`/`LiveL2Source` and `MemoryStorage`/`FileRecordingStorage` are interchangeable. What the port documents (units, frame, clock, return value on failure, threads) holds for each of them; the core tests with fakes only prove something because of this.
- **Interface segregation:** ports stay small and shaped by the use case that calls them. Optional capabilities get a default (`LensDirtiness()`, `Diagnostics()`, `Health()`, `StartFailure()`, `Watch()`) so a sensor without them implements nothing extra; a method only one adapter needs does not go on a shared port.
- **Dependency inversion:** the core depends on ports, never on adapters, and receives them by reference or injection. Adapters are constructed only in `src/app/`.

Byte-identical recordings come first: a SOLID cleanup that would change output goes to "Deferred" instead (like the timing report JSON).

## How to add …

**A sensor.**
1. Write an adapter in `src/adapters/<sensor>/` implementing `LidarSensor` (`application/ports/lidar_sensor.h`). It must deliver:
   - points in its own frame: metres, intensity, measured range, time in seconds relative to the zero the core passes to `ConvertPoints`
   - IMU samples in the same frame, in m/s² and rad/s, stamped on the same clock as the points
   - one record per packet with the host arrival time
2. Fields of `PointRecord` the sensor does not have are 0.
3. Provide its default `PointFilter`, and optionally `LensDirtiness()`, `Diagnostics()` (its own `packetstate` columns), `Health()` (its own fault and warning report), `StartFailure()` and `Watch()` (what to do between recordings, such as keeping the sensor idle).
4. Add a CMake library for it, and a case for it in `src/app/sensor_factory.cpp`. Add its section to the settings (`src/app/settings.cpp`, with its defaults in `device_config.h`, and the table in `docs/manual.html`).

No core change is needed; `tests/application/fake_sensor.h` is a minimal example.

**An input channel** (a signal, a phone command). Depend on `DeviceControl` (`application/ports/device_control.h`) or, for a remote client, `DeviceApi`, and call `ScannerController::StartRecording` / `StopRecording` / `Status` from the adapter's own thread. They are thread-safe and never block on a recording, and `StartRecording` returns false with the current state when busy. `WaitIdle` blocks until every accepted recording has ended; called from an event callback it returns at once.

**An output channel** (like the phone link).
1. Implement `DeviceEvents` (`OnState`, `OnWarning`, `OnProgress`, `OnSummary`, and as needed `OnSensor`, `OnSystem`).
2. Register it in `main.cpp` with `hub.AddAsync(std::make_shared<MyChannel>(...))`. It gets its own thread and a bounded queue that drops the oldest event when full, except kept warnings (`KeepWarning`: blind-passage starts and ends), which are never dropped and may go past the bound, so a slow or failing channel never affects a recording. At shutdown the async channels get 1 s together to deliver their queue; a channel still stuck is left on its thread, which keeps it alive.
3. `AddSync` is only for the console. The hub hands sync channels one event at a time (a recording publishes from up to three threads: the worker, the writer and the blind-passage detector), on the publishing thread.

## Deferred

- The timing report JSON is built in the domain (`ImuTimeline::Report`, `AddRecordingInfo`). It belongs in a storage serializer, but moving it risks byte changes.
- `ContinuousDataWriter` still emits the timestamp-order warnings itself.
- `CaptureTiming` also holds the clock-integrity guard (reorder and backward-jump detection); a small `ClockGuard` in the domain would keep it single-purpose.
- With confidence filtering on (the shipped `dlidar.toml`), a Mid-360S point packet with a version other than 0 or non-zero reserved header bytes ends the recording in Error, and so does one non-finite IMU sample. Firmware 35.1.1.13 passes (recordings up to 11 min); check again after a firmware upgrade.
- `PointRecord` and the LAZ extra bytes keep the L2's layout (such as `raw_range` as uint16 mm); since format 3 each sensor defines what they mean (`RecordingProfile`, the Mid-360S puts distance and azimuth/elevation there). A sensor with other per-point data needs a new format.
- The Mid-360S's lens/window status (HMS code 0x0104) is only logged (`livox-diagnostics`), not a `lens_dirty` warning: the port's `LensDirtiness()` is a percentage, the Mid-360S gives a warning level.
- The L2 has no `Health()` yet.
- `LidarSensor` has no IMU-clock capability yet. A sensor whose IMU is on another clock relies on the auto mode's fallback.
- Removing or listing saved Wi-Fi networks (`wifi.forget`), and a live stream of new log lines. Today it serves protocol v1 (status, info, start, stop, Wi-Fi setup, the log) over the local socket and Bluetooth LE; any bonded phone may command (no per-phone allow-list).
- The signal stop flag stays set once raised, so it ends every later recording too. Right for both modes: a signal ends the service.
