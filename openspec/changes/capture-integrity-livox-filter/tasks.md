# Tasks

- [x] Implement compatible confidence policies and enable low in shipped config.
- [x] Append original tags, header bytes and category/rejection counts.
- [x] Fix zero initialization and guard backward sensor timestamps.
- [x] Preserve partial capture on faults; bound all-filtered chunks.
- [x] Add regression tests and update Claude/OpenSpec/reference docs.
- [x] Complete build, CTest and base/new unfiltered replay compatibility check.
- [x] Verify all-filtered LAZ has zero points and valid zero bounds.
- [x] Field validation, sensor header layout and SD throughput. 2026-12-26: three filtered
      recordings (105 s, 116 s, 660 s) on firmware 35.1.1.13 ran to the end, which needs
      version 0 and zero reserved bytes in every point packet; no `storage_slow` warning
      and no lost packet in 660 s.
- [ ] Field validation, unfiltered baseline: one recording with `drop_low_confidence = false`.
