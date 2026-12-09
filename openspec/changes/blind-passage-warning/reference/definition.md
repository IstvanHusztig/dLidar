# Blind-passage advisory: the reference definition

Frozen 2026-12-09 from dMapper's change `blind-passage-reference`. Reference implementation:
`tools/blind_passage.py` in the dMapper repository, commit `a0cc9b8f`. The machine-readable values are in
`definition.json`; this page says what they mean. A port is right when it reproduces `windows_<rec>.csv` and
`events_<rec>.csv` of this folder from the same recordings (see "The check").

## What it is for

A passage is blind for the scanner when no surface faces along it: the map can then slide along the passage. The
detector needs no map, no pose and no IMU, only the points of the last second. It is an **advisory** for the
surveyor ("few features along the passage here"), not a statement that the map is wrong. The phone app owns the
wording and what it suggests (stop, look around, pass the place again, set a marker).

## Per window (one second)

Input: the points of one window in the frame the recording stores them in (origin at the sensor), with their times.
Window `k` holds the points with `floor(time / window) = k`, `time` being the point time written to the LAZ file
(seconds, as stored). A window between two others that holds no point is still written (no reading).

1. Keep the points with range (distance from the origin) between `min_range` 0.5 m and `max_range` 20 m.
2. Thin: one centroid per cube of `voxel` 0.10 m (cube index = `floor(coordinate / voxel)` per axis; the centroid is
   the mean of the cube's points).
3. For each centroid take the centroids within `radius` 0.30 m, itself included. With at least `min_neighbours` 8
   of them (itself included), compute their 3x3 covariance about their mean. The centroid is a **surface piece**
   when the smallest eigenvalue is at most `flatness_max` 0.05 times the sum of the three. Its normal is the
   eigenvector of the smallest eigenvalue (unit length; the sign does not matter).
4. Scatter `S = sum over the pieces of n n^T` (3x3). Its eigenvalues `l_min <= l_mid <= l_max` sum to the number of
   pieces.
   - `ratio = l_min / l_max`.
   - **Along count** = `l_min`: about the number of pieces that face along the weak direction.
   - **Weak axis** = the eigenvector of `l_min`, in the sensor frame, with its largest component made positive. In
     a tube it is the tube's axis.
5. A window with fewer than `min_pieces` 50 pieces has no reading (`no_reading` says `too few points` when even
   the cubes are fewer than 50, else `too few pieces`).

Every piece counts once, whatever its number of points.

## Events

The rule acts on the along count (`reading` = `l_min`), which does not shrink when more of a tube comes into range
as the ratio does. Its thresholds belong to `voxel` 0.10 m: another thinning gives other counts.

- **Start**: the along count stays below `ratio_on` **50** for `persist` **5 s** of read windows.
- **End**: it stays at or above `ratio_off` **100** for `persist` 5 s.
- Windows without a reading are skipped: they neither start, end nor interrupt a run, and add no time to it.
- **Limit**: a warning is shown for at most `limit` **30 s**, counted from the start's decision time. It then ends
  (`blind_end` with the note `limit`), and no new stretch starts until the along count has stayed at or above
  `ratio_off` for `persist` seconds. A warning the place cannot clear goes away by itself.
- An open stretch at the end of the recording is closed there (note `recording end`).

Each event has two times. `t` is the event's time in the recording: for a start and a normal end the beginning of
the first window of the run that decided it. `t_decision` is when a live recorder knows it: the end of the window
that completes the run. A live recorder emits the event at `t_decision`. For an end by the limit both are the end
of the window in which the limit is reached.

Columns of `events_<rec>.csv`: `event` (`blind_start` | `blind_end`), `t`, `t_decision`, `ratio` (the mean of the
reading the rule acts on, here the along count: over the deciding run for a start, over the stretch for an end),
`weak_x/y/z` (the mean axis over the same windows: the largest eigenvector of the sum of `a a^T`, largest component
positive), `duration` (end only: `t` minus the start's `t`), `note`.

All thresholds and times should be settings of the recorder, not constants: the first cave recordings will revise
them.

## What should be recorded

- The per-window table (`windows_<rec>.csv` columns: `window, t_begin, t_end, points, voxels, pieces, ratio, l_min,
  l_mid, l_max, weak_x, weak_y, weak_z, no_reading`), every second, whether a warning is shown or not. dMapper's
  recording check reads it, and thresholds can be set again from it without the recorder.
- The events, with both times.

Numbers are written with 9 significant digits.

## How it did on three recordings

Against dMapper's own blind stretches (one long stretch per recording), with the rule above and no limit:

| | recording 9 | Livox 3 | Livox 4 |
|---|---|---|---|
| start after dMapper's stretch begins (`t`) | +0.7 s | +0.3 s | +0.5 s |
| share of the stretch covered | 93 % | 95 % | 95 % |
| extra warnings | 1 (26 s after the corridor) | 2 | 4 |
| axis against dMapper's weak axis, median | 6.1 deg | 4.3 deg | 3.2 deg |

The extra warnings are mostly walks down stairs (the steps are too small for pieces of 0.3 m) and places dMapper
reads as weak too; one is a turn in a small space. Expect 1 to 3 extra warnings per walk of 4 to 6 minutes in
buildings. Caves are not measured. No setting of the calibration (240 tried) both caught every stretch and stayed
below 1 extra warning per 10 minutes; the user accepted that (2026-12-09).

With the limit of 30 s only recording 9's corridor changes: its warning is shown from 42 s to 72 s instead of to
176 s, and the second one from 191 s to 221 s.

## Cost (per window of one second, from `definition.json`)

| | recording 9 | Livox 3 | Livox 4 |
|---|---|---|---|
| points, median / largest | 144,605 / 168,074 | 166,512 / 194,282 | 168,969 / 195,778 |
| cubes (centroids), median / largest | 6,444 / 28,416 | 16,386 / 45,771 | 14,899 / 66,275 |
| pieces, median / largest | 1,075 / 3,736 | 2,539 / 8,470 | 2,262 / 10,229 |

The neighbour search over the centroids (radius 0.30 m) is the expensive step. The Python reference needs 0.25 to
0.4 s per window on a desktop PC.

## The check

`python tools/blind_passage.py check <this folder> <recording folder> <rec9 | rec3 | rec4>` reruns the tool on the
recording and compares both tables row for row (exit 0 when equal). `definition.json` holds the recordings' file
names, sizes and SHA256. A port in another language will differ in the last digits; compare `pieces` exactly and the
readings to about 1e-6, and the events' times exactly.
