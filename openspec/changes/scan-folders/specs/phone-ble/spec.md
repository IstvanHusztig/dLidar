# Spec Delta

## MODIFIED Requirements

### Requirement: Advertised name setting
`[phone] name` SHALL be 1 to 20 printable ASCII characters (it fits the scan response); anything else stops the start with the line number, like every settings error. dLidar SHALL also give the Bluetooth adapter this name, so a connected or bonded phone shows the same name as when scanning. The same name SHALL name the recording folders (`<station>-scan-<nr>`, see recording-layout), also when `[phone] ble` is `false`. `[phone] ble` SHALL be `true` or `false`.

#### Scenario: Name too long
- **WHEN** the settings file has `name = "dLidar scanner number 1"` (23 characters) under `[phone]`
- **THEN** dLidar stops at start with the file name, the line number and the reason

#### Scenario: Name used without Bluetooth
- **WHEN** the settings file has `ble = false` and `name = "Unit2"` under `[phone]`
- **THEN** recordings go into `Unit2-scan-<nr>` folders
