# Design

Keep confidence decoding in the Livox adapter. `drop_low_confidence` gates
`confidence_policy` (`legacy`, `low`, `strict`). Use the published three 2-bit
fields; do not reinterpret reserved values. Filter enabled with unknown packet
version/nonzero reserved header fails clearly because the SDK does not expose
the protocol's referenced tag selector. Preserve those bytes when unfiltered.
Source: https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md

Append category counts, policy rejection count and raw tag hex to the existing
packetstate rows. Retain original sample indices/timestamps and CSV/LAZ fields.
Tags identify retained points but cannot recover discarded coordinates; a future
A/B experiment must capture with filtering off. Budget about 0.5 MB/s additional
SD writes. Cap chunks at 2048 packets even with no accepted points.

A separate zero initialization flag accepts a first sensor timestamp of zero.
For point clocks, discard duplicates/reorders within 50 ms, logging their
packets; abort larger reversals. For active sensor IMU timing, abort reversals
over 50 ms. This is conservative fault handling, not clock-offset calibration.
Catch capture errors before finalization to save valid partial chunks. Leave
fallback timing, sensor identity routing and gyro values unchanged. Livox
nonfinite IMU samples stop capture before reaching the core.

Validation: exhaustive tag values, config validation, retained time/index tests,
all-filtered buffering, unsupported header and nonfinite sample tests, partial
chunk preservation on clock faults, full CTest and base/new synthetic replay.
Hardware tag-layout/SD throughput and actual dMapper trajectory A/B remain field
validation, not claims made by synthetic tests.

Verification results: full build passed. All 31 CTest tests passed (socket tests
required sandbox permission). A 10-second synthetic replay of recording 0003's
packet timing was compared against 12a41e6 for both sensors. Unitree files are
byte-identical; Livox LAZ/CSV/packet log are byte-identical, and old JSON/TSV
fields match with only the specified additions. This is an encoding/capture
compatibility check, not a replay of the actual scene or the NDT optimizer.
An added empty-cloud regression exposed extreme uninitialized bounds; the
encoder now writes zero bounds when no points survive.
