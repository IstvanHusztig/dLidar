## ADDED Requirements

### Requirement: Livox confidence policy
The capture SHALL retain legacy boolean behavior unless a new policy is selected.
The low policy SHALL reject low confidence in any published confidence field;
strict SHALL additionally reject medium. Disabled filtering SHALL retain all
range-valid points. Retained point times and indices SHALL remain original.

#### Scenario: Filtered packet
- WHEN low-confidence points are removed
- THEN surviving samples keep their original indices and acquisition timestamps
- AND diagnostics preserve the packet's original tags and rejection counts

### Requirement: Capture timeline integrity
The recording SHALL initialize its common zero exactly once, including zero-valued
sensor stamps. Point reversals up to 50 ms SHALL be logged without emitting points;
larger reversals SHALL fail capture. An active sensor-mode IMU clock reversal over
50 ms SHALL also fail. Valid partial data SHALL be finalized on capture failure.

#### Scenario: Clock reset
- WHEN a point clock moves backward by more than 50 ms
- THEN the invalid packet does not contribute points
- AND buffered valid data is finalized and the recording ends in Error

#### Scenario: All points rejected
- WHEN confidence or range filtering removes every point
- THEN packet diagnostics and IMU buffers are flushed in bounded chunks
