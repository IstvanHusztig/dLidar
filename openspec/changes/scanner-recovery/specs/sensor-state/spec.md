## ADDED Requirements

### Requirement: The sensor is watched between recordings
While the service runs and no recording runs, dLidar SHALL keep a connection to the sensor and read its status about once a second. If opening the connection fails, it SHALL retry every 15 s and keep the cause. If a sensor that reported its status sends none for 5 s, dLidar SHALL drop the connection, give the cause "the sensor sends no status", and reconnect after 15 s. A sensor that never reports a status (the L2) SHALL be opened once and kept. Replays and one-shot tools SHALL NOT watch.

#### Scenario: Cable out at service start
- **WHEN** the service starts with the sensor's Ethernet cable unplugged
- **THEN** the sensor status says not connected with the cause naming the missing address on the sensor's network, and dLidar retries every 15 s

#### Scenario: Cable unplugged while idle
- **WHEN** the cable is unplugged while no recording runs
- **THEN** within about 7 s the status says not connected with a cause, and when the cable is back the status is connected again within about 20 s

### Requirement: The sensor's state reaches the phone
dLidar SHALL send a `sensor` event to every phone connection whenever what the user sees changes: whether the sensor is connected, the cause when it is not, its own work state, whether it reports a fault or warning, or a new fault or warning code. A change of the temperature only SHALL NOT send one. During a recording, the same status SHALL come from the once-a-second health check.

#### Scenario: Sensor goes from idle to sampling at a start
- **WHEN** a recording starts and the Mid-360S reports sampling
- **THEN** the phone gets a `sensor` event with `connected: true`, `state: "sampling"`

#### Scenario: Only warmer
- **WHEN** the sensor's next status differs only in its core temperature
- **THEN** no `sensor` event is sent

### Requirement: status.get carries the sensor status
`status.get` SHALL carry the latest sensor status as `sensor`, null before the first one.

#### Scenario: App connects later
- **WHEN** the app connects and sends `status.get`
- **THEN** the result's `sensor` holds the latest status

### Requirement: The latest sensor status is never lost
A backlogged client SHALL get the latest sensor status when it reads again, with the skipped ones counted in `dropped`; the mailbox SHALL never drop the latest status.

#### Scenario: Slow client
- **WHEN** two sensor statuses arrive while a client does not read
- **THEN** it gets the second one later, with `dropped` 1

### Requirement: The Mid-360S is kept idle while no recording runs
While no recording runs, a Mid-360S that reports sampling or motor start-up in 3 checks in a row (about 3 s) SHALL be sent work mode idle, with a journal warning; this SHALL repeat at most every 3 checks while it lasts. During a recording, from its Prepare to its Stop, this SHALL NOT happen.

#### Scenario: Idle command lost at a stop
- **WHEN** a recording stopped while the cable was out (the idle command got no answer) and the cable is plugged back in
- **THEN** after reconnection the sensor reports sampling, dLidar sends idle within about 3 s, the journal has the warning, and the phone's `sensor` state becomes idle

#### Scenario: Recording running
- **WHEN** a recording runs and the sensor reports sampling
- **THEN** no idle command is sent
