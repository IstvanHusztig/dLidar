## 1. Implementation

- [x] 1.1 `SensorHealth::core_temp_c`; the Mid-360S fills it from `core_temp`
- [x] 1.2 `SameSensorStatus`: a 1 °C move from the published value counts
- [x] 1.3 Codec `core_temp_c` in `SensorFields`
- [x] 1.4 Tests: `record_session`, `livox_health`, `protocol_codec`
- [x] 1.5 Docs: phone-protocol (field, rule, examples), architecture, CLAUDE.md

## 2. Checks

- [ ] 2.1 Build, ctest, golden replay; architecture review; push and merge into main
- [ ] 2.2 Live: the service's `sensor` event carries `core_temp_c`; tell the app agent
