## REMOVED Requirements

### Requirement: Button settings
**Reason**: The record button is removed.
**Migration**: `[pairing_button] gpio` (default 17) sets the only button's line.

### Requirement: LED settings
**Reason**: The LED is removed.
**Migration**: Remove `[led]` from the settings file.

## ADDED Requirements

### Requirement: Removed button and LED sections stop the start
A settings file with a `[button]` or `[led]` section SHALL stop dLidar at start with the file name, the section's line number and a hint: that section is no longer supported, the only button is `[pairing_button] gpio` (default 17), and the section should be removed.

#### Scenario: Old settings file
- **WHEN** `dlidar.toml` still has `[led]` with `gpio = 27` on line 47
- **THEN** dLidar exits with `dlidar.toml:47: section [led] is no longer supported: dLidar has no status LED any more, only the pairing button ([pairing_button] gpio, default 17); remove [led]`
