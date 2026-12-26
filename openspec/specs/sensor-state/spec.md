# sensor-state Specification

## Purpose
Defines what a remote client (the phone) sees of the sensor's own state, during recordings and between them.

## Requirements

### Requirement: The sensor's core temperature reaches the phone as a number
The `sensor` event and `status.get`'s `sensor` SHALL carry `core_temp_c`: the sensor's core temperature in °C as the sensor reports it, or `null` when it reports none or is not connected. A move of `core_temp_c` by 1 °C or more from the value last sent SHALL send the `sensor` event, between and during recordings; a smaller move SHALL NOT.

#### Scenario: Mid-360S warming up while idle
- **WHEN** the Mid-360S reports core 40.00 °C, then 40.99 °C, then 41.00 °C while idle
- **THEN** the phone gets `sensor` events with `core_temp_c` 40.0 and 41.0, and none for 40.99

#### Scenario: Unitree L2
- **WHEN** the sensor is a Unitree L2, which reports no status
- **THEN** no `sensor` event is sent for it, as before
