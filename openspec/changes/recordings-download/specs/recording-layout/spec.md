# Spec Delta

## ADDED Requirements

### Requirement: Raw points are kept until the recording is on the card
When a recording is saved or recovered, its raw points file SHALL be deleted only after the recording's files are stored on the card, not merely handed to the system. If that cannot be confirmed, the raw points file SHALL stay, so the recording is finished again at the next start.

#### Scenario: Power cut right after saving
- **WHEN** the power is cut at any moment during or after the saving of a recording
- **THEN** after the next start the recording is complete: either its point cloud was already on the card, or it is made again from the raw points

#### Scenario: Card reports an error
- **WHEN** the card reports an error while the point cloud is being stored
- **THEN** the raw points file is kept, the recording is reported as not saved completely, and the next start tries again
