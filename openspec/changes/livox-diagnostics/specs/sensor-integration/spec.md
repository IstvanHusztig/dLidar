# Spec Delta

## MODIFIED Requirements

### Requirement: Optional identity, health and diagnostics
A sensor SHALL provide identity and version strings for the recording metadata. It MAY provide a lens-dirtiness reading, per-packet diagnostic rows with a header, a health reading (whether the sensor reports a fault or a warning of its own, with a human-readable description), and the reason for its last failed start. Each reading SHALL be cached and non-blocking. The health reading and the start failure reason SHALL stay readable after a failed start. The core SHALL record and report whatever is provided, and skip the rest.

#### Scenario: Sensor without diagnostics
- **WHEN** a sensor provides no dirtiness reading, no diagnostics and no health reading
- **THEN** the recording completes without errors, there is no dirtiness or fault warning, and no packet state file is written

#### Scenario: Health after a failed start
- **WHEN** a sensor reports a fault and its start fails
- **THEN** the core can still read the fault to name it in the start error
