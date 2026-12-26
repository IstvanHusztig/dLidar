# system-health Specification

## Purpose
Defines how the computer's temperature and fan are read and reported to the phone.

## Requirements

### Requirement: The computer's temperature and fan are read
dLidar SHALL read the computer's CPU temperature (°C, 0.1 °C steps), the fan's drive as a percentage (0–100, from its PWM duty) and the fan's speed (rpm) every 5 s, whether or not a recording runs. On the Raspberry Pi 5 the devices SHALL be found by name in sysfs (thermal zone `cpu-thermal`, else hwmon `cpu_thermal`; hwmon `pwmfan`), whatever their numbers. A value the computer does not offer SHALL be empty, never a guess. Reading them SHALL never delay or change a recording.

#### Scenario: Pi 5 with the Active Cooler
- **WHEN** the thermal zone of type `cpu-thermal` reads 47950 and hwmon `pwmfan` reads `pwm1` 75 and `fan1_input` 3180
- **THEN** the reading is 48.0 °C, fan 29 %, 3180 rpm

#### Scenario: No fan
- **WHEN** there is no hwmon named `pwmfan`
- **THEN** the fan's percentage and rpm are empty and the temperature is still read

### Requirement: Changes reach the phone
dLidar SHALL send a `system` event (`cpu_temp_c`, `fan_percent`, `fan_rpm`, `fan_stopped`, each `null` when empty) to every phone connection on the first reading after the start, and whenever the temperature has moved by 1 °C or more from the value last sent, the fan's percentage changes, `fan_stopped` changes, or a value appears or goes. A change of the rpm alone SHALL NOT send one.

#### Scenario: Warming up
- **WHEN** the temperature goes 47.9, 48.8, 48.9 °C at a steady fan duty
- **THEN** the phone gets events for 47.9 and 48.9 °C only

#### Scenario: Fan steps up
- **WHEN** the fan's duty goes from 29 % to 49 % while the temperature stays within 1 °C
- **THEN** the phone gets a `system` event with `fan_percent: 49`

### Requirement: A stopped fan is reported
`fan_stopped` SHALL be true when the fan is driven (percentage above 0) and its rpm reads 0 in two readings in a row, false when the percentage and rpm are known otherwise, and empty when either is unknown. A single reading of 0 rpm (a fan spinning up) SHALL NOT make it true; a reading with the fan turning SHALL make it false at once.

#### Scenario: Fan stuck at a steady duty
- **WHEN** the fan is driven at 29 % and its rpm reads 0 in two readings 5 s apart while the temperature stays within 1 °C
- **THEN** the phone gets a `system` event with `fan_stopped: true`

#### Scenario: Spin-up
- **WHEN** the fan's duty steps from 0 % to 29 % and the first reading shows 0 rpm, the next 3100 rpm
- **THEN** no event says `fan_stopped: true`

### Requirement: The latest reading is kept for the phone
`status.get` SHALL carry the latest reading as `system` (`null` before the first one), and `hello` SHALL list the `system` event. A client that fell behind SHALL get the latest when it reads again, and the event queue SHALL never drop the latest one.

#### Scenario: App connects later
- **WHEN** the app connects after the last change and sends `status.get`
- **THEN** the answer's `system` holds the latest reading

### Requirement: No judgement on the values
dLidar SHALL send the values as they are, without warnings or thresholds; the app decides how to show them.

#### Scenario: Hot computer
- **WHEN** the CPU reaches 82 °C
- **THEN** the phone gets a `system` event with that temperature, and no warning is raised
