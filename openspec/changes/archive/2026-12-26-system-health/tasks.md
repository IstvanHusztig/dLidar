## 1. Core

- [x] 1.1 Port `SystemSensors` / `SystemHealth`; `DeviceEvents::OnSystem` (EventHub, RecordedEvents forward it)
- [x] 1.2 `SystemMonitor` (own thread, 5 s) and `SystemHealthChanged`; test `system_monitor`
- [x] 1.3 `fan_stopped` (driven at 0 rpm in two readings in a row), published on a flip; codec field; tests (app agent's request)

## 2. Adapter

- [x] 2.1 `SysfsSystemSensors` (`dlidar_system`): thermal zone `cpu-thermal` / hwmon `cpu_thermal`, hwmon `pwmfan`, by name; `FanPercent`
- [x] 2.2 Test `sysfs_system_sensors` (fake tree, this machine)

## 3. Phone

- [x] 3.1 `Mailbox::Event::System` (latest kept), `PhoneEvents::OnSystem`, `PhoneServer` (`status.get` `system`, held latest, `hello`)
- [x] 3.2 Codec `EncodeSystemEvent`, `SystemFields`, `EncodeStatus(..., system)`; tests (codec, server, mailbox overflow)
- [x] 3.3 Tell the app agent: the `system` event and `status.get` field

## 4. Wiring, docs, checks

- [x] 4.1 `main.cpp` starts and stops the monitor; CMake
- [x] 4.2 Docs: phone-protocol (event, field, hello examples), manual, architecture, CLAUDE.md
- [x] 4.3 Build, ctest, golden replay byte-identical; architecture review, push
- [x] 4.4 Live: the service sends `system` events; `status.get` over the socket shows the values
