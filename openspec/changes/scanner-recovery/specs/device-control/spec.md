## ADDED Requirements

### Requirement: Stop clears an error
A stop command while the device is in Error, with no start pending, SHALL return the device to Idle and be accepted; every output channel SHALL receive the Idle state. A start from Error SHALL stay allowed.

#### Scenario: Phone stops in error
- **WHEN** the device is in Error after a failed start and the phone sends `recording.stop`
- **THEN** the answer is `accepted: true`, and a `state` event `idle` follows

#### Scenario: Stop while a start is pending
- **WHEN** a start was accepted and its recording has not yet reported its state
- **THEN** a stop is handled as a stop of that recording, not as clearing the error
