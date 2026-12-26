## Context

- The Mid-360S pushes its status about once a second. `LivoxHealthTracker` already keeps `core_temp` (0.01 °C) and prints it in the status text.
- `SameSensorStatus` decides when the `sensor` event goes out. It is used during recordings (`HealthMonitor`) and between them (the controller's watch), and it compares against the last published status.

## Decisions

1. **The number lives in the port's `SensorHealth`, as an optional value.** Any sensor can report one, and the field is empty when none is reported. Aggregate initializers in the tests keep working, because the field is last.
2. **The 1 °C rule is applied in `SameSensorStatus`, against the last published value.** That is the same rule as the `system` event's, so a slow drift is still reported. A value that appears or goes also counts. The fault, state and generation rules are unchanged.
3. **No change to the text.** The app should use the number. The text stays readable and complete for display and logs.
