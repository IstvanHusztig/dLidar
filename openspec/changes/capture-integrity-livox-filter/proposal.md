# Capture integrity and Livox confidence filtering

Prevent backward point timelines and divergent zero origins; preserve valid
buffered data on capture failure. Enable configurable Livox confidence rejection
and retain tags for future controlled replay. This addresses capture defects and
adds filtering; it does not establish a fix for the NDT bend in recording 0003.

The shipped configuration enables low-confidence rejection. Existing boolean
settings retain their legacy meaning unless a new policy is selected. LAZ/CSV
schemas and valid retained values remain compatible with dMapper. TSV gains
columns and timing JSON gains a policy key. No changes to Claude workflows,
sensor mounting, gyro calibration or Cauchy optimization are included.
