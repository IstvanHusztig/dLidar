# device-settings Specification

## Purpose
Defines dLidar's settings file: its sections and keys, and what stops the start with a line number.

## Requirements

### Requirement: Mid-360S IMU settings
The `[livox_mid360s]` section SHALL accept `imu_rate_hz` (50, 100, 200 or 500; default 500), `imu_accel_range_g` (4, 8, 16 or 32; default 8) and `imu_gyro_range_dps` (2000, 1000, 500, 250, 125, 62.5, 31.25 or 15.625; default 2000). Any other value SHALL be rejected with the allowed values.

#### Scenario: Unsupported rate
- **WHEN** the file sets `imu_rate_hz = 400`
- **THEN** dLidar exits with an error listing 50, 100, 200 and 500

### Requirement: No chunk limit setting
The `target_chunks` key SHALL be rejected with an error saying that recordings are now started and stopped from the phone.

#### Scenario: Old settings file
- **WHEN** a settings file still contains `[device] target_chunks = 1500`
- **THEN** dLidar exits with an error naming the line and explaining that recordings are started and stopped from the phone

### Requirement: Removed button and LED sections stop the start
A settings file with a `[button]` or `[led]` section SHALL stop dLidar at start with the file name, the section's line number and a hint: that section is no longer supported, the only button is `[pairing_button] gpio` (default 17), and the section should be removed.

#### Scenario: Old settings file
- **WHEN** `dlidar.toml` still has `[led]` with `gpio = 27` on line 47
- **THEN** dLidar exits with `dlidar.toml:47: section [led] is no longer supported: dLidar has no status LED any more, only the pairing button ([pairing_button] gpio, default 17); remove [led]`
