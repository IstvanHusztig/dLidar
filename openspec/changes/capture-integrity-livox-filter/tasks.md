# Tasks

- [x] Implement compatible confidence policies and enable low in shipped config.
- [x] Append original tags, header bytes and category/rejection counts.
- [x] Fix zero initialization and guard backward sensor timestamps.
- [x] Preserve partial capture on faults; bound all-filtered chunks.
- [x] Add regression tests and update Claude/OpenSpec/reference docs.
- [x] Complete build, CTest and base/new unfiltered replay compatibility check.
- [x] Verify all-filtered LAZ has zero points and valid zero bounds.
- [ ] Field validation: sensor header layout, SD throughput, unfiltered baseline
      and dMapper off/low/strict trajectory comparison (requires hardware/dMapper).
