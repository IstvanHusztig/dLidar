# Livox Mid-360S in dLidar

How dLidar records the Livox Mid-360S, the second supported sensor next to the Unitree L2. To select it, set `sensor = "livox_mid360s"` in the settings file (`docs/manual.html`, "Settings"). The recording files are the same as for the L2, and their fields are described in `docs/recording-format.md`.

**Status:** connected and recording since 2026-11-09 (firmware 35.1.1.13 since the upgrade the same day, bring-up step 1 done, IMU at 500 Hz). Of the bring-up checklist at the end, axes and timing are confirmed on recordings (2026-12-26); the live memory and CPU use (step 4) is still to be measured.

## The sensor

| Item | Value | Source |
|---|---|---|
| Range | 0.1 m blind zone (0.1–0.2 m reference only), 40 m at 10 % reflectivity, 100 m cut-off | Mid-360S spec sheet |
| FoV | 360° horizontal, −7°…52° vertical (from the sensor's XY plane, +Z up) | user manual p. 11 |
| Points | 200,000 points/s, first return, 10 Hz frames; 96 points per UDP packet (~2,083 packets/s) | spec sheet, Livox protocol |
| IMU | ICM40609, 200 Hz at power-on (50/100/200/500 Hz settable since firmware 35.1.1.13; dLidar sets 500 Hz); gyro rad/s, accel g | user manual p. 22 (200 Hz at power-on); the rest: Livox-SDK2 `SetLivoxLidarImuRange`, Livox protocol |
| Time | Packet stamp in ns, `time_type` 0: since power-on, 1: PTP, 2: GPS. dLidar uses the stamps as they come (no sync needed: IMU and points share the clock). | protocol |
| Network | Sensor 192.168.1.1XX (XX: last two digits of the serial number), host 192.168.1.50 by default; ports 56100–56500, host ports 56101–56501 | user manual p. 17 (addresses); Livox-SDK2 sample configs (ports) |
| Power | 6.5 W typical, up to 14 W self-heating (−20…0 °C), 9–27 V | spec sheet |

## How dLidar reads it

`src/adapters/livox_mid360s/` (CMake `dlidar_livox`) is the only code that sees Livox-SDK2:

- **`LiveLivoxSource`** (`live_livox_source.cpp`), the only user of the SDK library:
  - **Bridge:** the SDK calls the point and IMU callbacks on its data thread. Each callback stamps the host arrival time first and copies the packet into a `LivoxPacketPool` (`livox_packet_pool.h`), which the capture thread reads in arrival order.
  - **The pool never drops:** it starts with 8,192 slots (~12 MB, ~4 s) and grows by 1,024 if the capture falls behind, with one console warning.
  - **Start-up (`Prepare`):**
    1. Wait up to 10 s for the sensor to announce itself. Device type 35 is the Mid-360S; a plain Mid-360 (type 9) is accepted with a warning.
    2. Set work mode normal, IMU on and point type Cartesian high, and query the firmware version.
    3. Wait for Cartesian point packets: no packet for 10 s, or no points within 60 s, fails.
    4. Drop the backlog for 2 s.
  - **Warnings name the sensor's answer:** a refused command prints the protocol's return code (`it answered 0x20, parameter not supported`), a command without an answer its SDK status.
  - **Commands are best effort:** Livox-SDK2 issue #125 reports that commands time out on a Mid-360S while data still flows. A command without an answer only prints a warning, and only "no data" fails the start. After power-on the sensor samples with the IMU on.
  - **IMU:** `SetLivoxLidarImuRange` sets the IMU at every start-up, default 500 Hz, ±8 g, ±2000 °/s (`imu_rate_hz`, `imu_accel_range_g`, `imu_gyro_range_dps`). It needs firmware V35.1.0112+; otherwise the sensor keeps its rate (200 Hz from the factory) and a warning says so. Firmware 35.1.1.8 (the first unit, 2026-11-09) answers `0x20` (parameter not supported) and runs at 200 Hz. A new rate takes effect only after the sensor's next power-up: the firmware stores it and answers success at once, but keeps its old rate until then (35.1.1.13, 2026-11-09). So the first recording after changing `imu_rate_hz` runs at the old rate; power-cycle the sensor once.
  - **`Stop`** sets work mode IDLE (0x02, best effort): the Mid-360S has no sleep mode (0x03 is HAP only; it answers `0x02`, not permitted) and sends no points or IMU while idle. Waking from IDLE takes about 8 s before points arrive, against about 2 s when it was still sampling. Between recordings the source stays open, but its packets are dropped (`LivoxPacketPool::SetAccepting`), so the pool cannot grow while the service waits; each recording runs the start-up again (the search is skipped once the sensor is known).
  - **SDK configuration:** written from the settings as JSON to `$XDG_RUNTIME_DIR` (or `/tmp`) and passed by path; `LivoxLidarSdkInit(nullptr, ...)` crashes (issue #135).
  - **Ctrl-C:** during the start-up it stops the start within ~10 ms, but `LivoxLidarSdkUninit` takes another ~1.1 s while the SDK joins its threads.
- **`LivoxMid360sSensor`** (`livox_mid360s_sensor.cpp`) is the `LidarSensor`:
  - IMU packets give one sample each. The 16-bit `udp_cnt` of the IMU packets is widened to a 32-bit seq, so lost IMU packets are counted.
  - Cartesian high point packets give points. Point packets of other data types are logged without points, and packets cut short or of an unknown type are skipped; both are counted.
- **`livox_conversion.cpp`:** the packet math, using only the packed structs of `livox_lidar_def.h`.
  - **Units:** xyz in m from the int32 mm values, intensity = reflectivity (0–255).
  - **Point time:** point i is at `stamp + i · time_interval · 100 ns / (dot_num − 1)`. *To confirm:* the Livox ROS driver divides by `dot_num`, while the protocol page defines `time_interval` as first-to-last point. The difference is < 1 % of 5 µs.
  - **Accel:** IMU acceleration g × 9.80665 → m/s², because the port is SI; the core converts back to g.
- **`SyntheticLivoxSource`:** replays a `packetsNNNN.bin` as Mid-360S packets (`bin/replay_capture LOG OUT 60 --sensor=livox_mid360s`).

### Frames and the IMU position

- **Axes** (user manual p. 18–19, figure): right-handed, origin O on the dome's axis; **+Z up out of the dome** (with the sensor on its bottom face), **+X away from the M12 connector** (the connector is on the −X side), +Y 90° to the left of +X seen from above.
- **Shared axes:** points and IMU share that frame (p. 22). The IMU sits at **(+11.0, +23.29, −44.12) mm** from the LiDAR origin in that frame (p. 22). dLidar writes it, mapped through the mount, as `imu_position_m` in `timingNNNN.json`. Neither the sensor nor dLidar applies a lever arm to the data.
- **Mount:** the default `mount = "+Z +X +Y"` is the handheld's (2026-11-09): the dome faces forward (the sensor's +Z to the front), its +X to the left and +Y up, so the M12 connector points right. The view is a cone around the walking direction: floor, walls and ceiling ahead, blind within ~38° of straight ahead (90° − 52°) and within ~83° of straight behind (90° − 7°). Lying flat on its bottom face with the connector at the back it is `"+X +Y +Z"`; the L2's `"+Z +Y -X"` would point the connector up. The mount can only be a multiple of 90° (`AxisMap`); a tilted mount is not supported.

### Tag filter

Each point has a tag byte with three 2-bit confidence fields: bits 0–1 glued objects, bits 2–3 rain/fog/dust, bits 4–5 other (0 high, 1 medium, 2 low). Built-in defaults keep every point; the shipped `dlidar.toml` enables `drop_low_confidence = true` with `confidence_policy = "low"`. The boolean gates filtering. Policies: `legacy` (the default for old configurations) rejects low glue/dust only; `low` rejects low in any of the three fields; `strict` also rejects medium in any field. Reserved field value 3 and bits 6–7 are not treated as confidence levels. Filtering preserves each retained point's original sample index and time. This is application-side filtering, not a command changing the sensor's output.

**Blind passages.** The blind-passage detector (`[blind_passage]` in the settings, `docs/manual.html`; files in `docs/recording-format.md`) reads the points after this filter, as written to the LAZ, in the mounted frame. On the dev board a Mid-360S second takes 80 to 155 ms (median; the longest of 884 windows 225 ms, replayed from recordings of 2026-12), in a library that is always built `-O2` (`dlidar_passage`). Before 2026-12-26 it ran at `-O0`: 0.7 to 1.2 s live, so long recordings of that time have `dropped` windows.

Filtering accepts only version 0 packets with zero reserved header bytes. The pinned SDK calls bytes 12–23 reserved, while the protocol text mentions `pack_info.tag_type` without a field layout in its table. We do not guess its offset: a nonzero reserved header or unknown version stops filtered recording with an explicit unsupported-format error. Unfiltered recording still captures the raw header bytes and tags for investigation. Firmware 35.1.1.13 sends version 0 and zero reserved bytes (recordings up to 11 min, 2026-12); check again after a firmware upgrade.

Packet diagnostics append counts and raw tags (see `docs/recording-format.md`). These add roughly 0.5 MB/s at 200k points/s, including hex tags and counters. Capture with filtering **off** to collect a baseline for offline off/low/strict comparisons: tags alone cannot reconstruct the coordinates of points already discarded. Recording 0003 has no individual tags and cannot supply this comparison. No claim that filtering fixes its trajectory bend has been validated.

### `packetstateNNNN.tsv` columns

| Column | Meaning |
|---|---|
| `stamp_ns` | packet stamp − recording zero (same clock and zero as the LAZ `gps_time` and the IMU `timestamp`) |
| `livox_stamp_ns` | packet stamp as sent, absolute sensor clock |
| `time_type` | 0 since power-on, 1 PTP, 2 GPS; a change shows a lost or gained sync |
| `data_type` | 1 Cartesian high (recorded); 2, 3 are logged without points |
| `frame_cnt`, `udp_cnt` | as sent (`packet_seq` = `frame_cnt << 16 | udp_cnt`) |
| `dot_num` | points in the packet (96) |
| `time_interval_100ns` | first to last point, 0.1 µs |
| `low_confidence` | points tagged low confidence (glued objects or rain/fog/dust) |

From recording format 4 nine columns follow: the confidence counts, the reserved header bytes and the raw tags (`docs/recording-format.md`, `packetstateNNNN.tsv`).

## The sensor's own status (openspec `livox-diagnostics`)

The Mid-360S sends its status about once a second (command 0x0102, from port 56200 to the host's `push_msg_port` 56201), in every state, including when it sends no points. Livox-SDK2 turns it into a JSON text and hands it to `SetLivoxLidarInfoCallback`. `LiveLivoxSource::OnStatus` parses it with `ParseStatusJson` (`src/adapters/livox_mid360s/livox_health.cpp`, pure and tested without the sensor) and keeps it in a `LivoxHealthTracker`.

| Key | JSON name | Meaning |
|---|---|---|
| 0x8006 | `cur_work_state` | 0x01 sampling, 0x02 idle, 0x04 error, 0x05 self-check, 0x06 motor start-up, 0x08 upgrade, 0x09 ready (Mid-360 protocol, "LiDAR Working Status"; the SDK's enum uses HAP names for the same numbers) |
| 0x8007 | `core_temp` | 0.01 °C |
| 0x800E | `lidar_diag_status` | 4 bits per module (system, scan, ranging, communication): 0 normal, 1 warning, 2 error, 3 safety error |
| 0x8011 | `hms_code` | 8 fault codes, 0 = none: abnormal ID in bytes 3–2, level in byte 0 (1 info, 2 warning, 3 error, 4 fatal) |

Every change of the state or the codes (and the first status of a connection) is one journal line: the state, the core temperature, and each code with Livox's meaning and remedy (the table in `livox_health.cpp`, from Livox's [Mid-360 HMS page](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/hms_code_mid360.html); unknown IDs say "not in Livox's table"). A held error or fatal code or the error state gives `ERROR:`; a warning code gives `WARNING:` on the line where it appears only (the Mid-360S keeps `0x0401` until its next power-up, so every normal state change of a recording would otherwise be a warning). An error or fatal code or the error state is also a fault: `Health()` reports it, the core raises the phone warning `sensor_fault` once per new fault, and the start error (`sensor_failed`) and the silence error (`sensor_silent`) end with it. A warning code other than `0x0401` is `sensor_warning` for the phone (once per recording per newly reported code; `0x0401` "link was down, now recovered" stays journal-only because the sensor keeps it from every power-up). If a start fails before any status came, dLidar asks once with `QueryLivoxLidarInternalInfo` (2 s). A failed start names its cause in `sensor_failed` (`StartFailure()`): not found, not a Mid-360S, no packet, no points, or, when the SDK cannot bind because no interface has `host_ip`, "this computer has no address … on the sensor's network: is the sensor's Ethernet cable plugged in?" (NetworkManager removes the address when the link goes down; the SDK itself only prints "bind failed"). Replays have no status, so the recordings are unchanged.

Between recordings (openspec `scanner-recovery`) the service keeps the SDK connection open and watches the sensor about once a second: its state goes to the phone (the `sensor` event and `status.get`'s `sensor`); a status older than 5 s counts as none (cable out, power off), and the connection is then reopened every 15 s. A Mid-360S found sampling or starting its motor in 3 checks in a row while no recording runs is set back to idle with `WARNING: the Mid-360S was sampling while no recording runs; setting it to idle.` That covers a stop whose idle command was lost (cable out at the stop) and the sensor's own power-up default. While the service runs, Livox Viewer cannot keep the sensor sampling: stop the service first.

### Troubleshooting

- **2026-12-09, nearly empty battery:** the sensor answered pings and sent its status but no points; dLidar logged only "sent no packet for 10 s". The status held state error and `0x01160004` (fatal, abnormal external voltage), `0x02160003` and `0x02100003` (error, scan module abnormal, trying to recover) and `0x04010002` (warning, link down and recovered). After the battery swap: idle with only `0x04010002` (left from the restart). With `livox-diagnostics` the journal and the phone name the voltage fault.
- `0x0104` (window dirty) is the sensor's own dirty-window warning: clean the dome. It reaches the phone as `sensor_warning`.
- The sensor's own log (`LivoxLidarStartLogger`) is not used: Livox-SDK2 1.5.2 supports only its real-time log, written by the SDK as binary `.dat` files for Livox support.

## What the recordings contain

- **Files and units:** the same files, units, axes and timestamp rules as the L2 (`docs/recording-format.md`), with `sensor_model` `livox_mid360s` and the LAS system identifier `Livox Mid-360S`.
- **IMU:** 500 Hz in the IMU CSV (200 Hz if the firmware ignores the setting, as 35.1.1.8 did), against about 890 Hz on the L2.
- **Points:** ring (`user_data`) is always 1. The extra bytes hold the distance, the azimuth/elevation and the packet's frame/udp counters.
- **Default filter:** 0.1 m to 100 m, no intensity floor (`livox::kDefaultFilter`); tune it at bring-up.
- **Recording length:** no limit; a recording ends on a stop (from the phone or a signal), a failure or low disk space. Finalization takes about 0.32× the recording length (measured below).
- **Load:** the temp file grows by about 9.6 MB/s, about 3× the L2.

## Build

- **The SDK:** Livox-SDK2 (MIT) is the submodule `external/Livox-SDK2`, pinned to `c0796f0` (master of 2026-09-21, SDK 1.5.2; Mid-360S support is past tag v1.3.1). `git submodule update --init --recursive` fetches it.
- **Targets:** CMake builds only its `sdk_core` static library (`livox_lidar_sdk_static`, warnings off, into `build/lib`), linked privately into `dlidar_livox`.
- **Compiler:** GCC 12 (Debian 12 on the Pi 5) builds it. GCC 13+ needs `<cstdint>` includes the SDK lacks (issue #131).
- **Updating:** update the pin deliberately and re-run the tests. The adapter uses only the packet structs and about ten API calls.

## Resources (measured without the sensor)

`bin/replay_capture LOG OUT 1e9 100000 --sensor=livox_mid360s` on the dev Pi 5 (4 GB), writing to its SD card, with a generated 300 s packet log at Mid-360S rates (2,083 point packets/s, 200 Hz IMU), under `systemd-run --user --scope -p MemoryMax=900M`:

| Measured (2026-10-27) | Value |
|---|---|
| Points | 58.8 million (300 s) |
| Capture | 39.8 s of CPU-bound work for 300 s of data (7.5× real time; the adapter and storage are built `-O0` as in `bin/dLidar`) |
| Finalization | 95.5 s for the 300 s recording; `lidar0001.laz` 1.07 GB (temp file 2.8 GB) |
| Peak RSS | 529 MB, reached during capture, ~430 MB during finalization |
| SD card sustained write (`dd ... conv=fdatasync`) | 51.7 MB/s, 5× the Mid-360S's 9.6 MB/s |

The replay is not paced: it produces the 300 s of data in 40 s, faster than the card takes it, so the chunk queue backs up. That queue is the 529 MB, an upper bound. A live capture produces 9.6 MB/s, which the card writes with room to spare, so its queue stays short. Peak RSS of a live recording is measured at bring-up (checklist step 4).

## Network setup

Give the Pi an address in 192.168.1.0/24 on the Mid-360S's Ethernet link (default `host_ip = "192.168.1.50"`). The L2 stays on 192.168.0.x. If the Pi's Wi-Fi is also on 192.168.1.0/24, the SDK's discovery also reaches that network; use another subnet on one of the two links to avoid that.

The sensor's address is 192.168.1.1xx (the last two digits of its serial number), and it sends to the host address stored in it, which need not be `.50`: `sudo tcpdump -i eth0 -n` shows both (its status broadcasts from `192.168.1.1xx.56200`, and ARP requests "who-has HOST tell 192.168.1.1xx").

**Next to a Wi-Fi on 192.168.1.0/24** (the dev board, 2026-11-09: the sensor at `.109` sending to `.5`): give the Ethernet profile the host address as a single address and a route to the sensor's one address, so the Wi-Fi network keeps its route:

```bash
sudo nmcli con modify lidar +ipv4.addresses 192.168.1.5/32 +ipv4.routes "192.168.1.109/32 src=192.168.1.5"
sudo nmcli dev reapply eth0
```

and in `dlidar.toml`: `lidar_ip = "192.168.1.109"`, `host_ip = "192.168.1.5"`.

## Firmware upgrade

The Pi can flash the sensor with Livox-SDK2's own sample, built against the SDK library dLidar already builds (`build/lib/liblivox_lidar_sdk_static.a`):

```bash
g++-12 -std=c++17 -O1 -o build/multi_lidars_upgrade external/Livox-SDK2/samples/multi_lidars_upgrade/main.cpp \
    -Iexternal/Livox-SDK2/include build/lib/liblivox_lidar_sdk_static.a -lpthread
sudo systemctl stop dlidar          # one program talks to the sensor at a time
build/multi_lidars_upgrade external/Livox-SDK2/samples/multi_lidars_upgrade/mid360s_config.json ~/LIVOX_MID360S_FW_35.01.0113.bin
```

The sample's config uses host `192.168.1.5` and the default ports; it finds the sensor by its broadcast and flashes one sensor. Progress goes to 100 % and it prints "upgrade successfully" (about a minute), then keeps running: stop it with Ctrl-C, then `sudo systemctl start dlidar`. Keep the sensor's power and cable in during the upgrade. Use the firmware file for the **Mid-360S** (not the Mid-360) from Livox's download page. Done on the first unit on 2026-11-09: 35.1.1.8 → 35.1.1.13 (`LIVOX_MID360S_FW_35.01.0113.bin`, SHA-256 `61ac7d66cbb488ea17410be756faf8b00b42c7e7f08be356230ecc2fd2b93b9b`), which added the IMU rate setting.

## Bring-up checklist (when the sensor is connected)

1. **Network:**
   - `./bin/dLidar` with `sensor = "livox_mid360s"` prints "found Livox device type 35", the firmware (or a warning) and "Mid-360S streaming".
   - Write down which commands printed a "did not confirm" warning (issue #125).
2. **Frame and mount:**
   - With the device level, `imuNNNN.csv` shows accZ ≈ +1 g and accX, accY ≈ 0.
   - Nose down gives the expected accX sign, and left side down the expected accY sign.
   - A wall in front of the device appears at +X in the LAZ.
   - Set `mount` in the settings (and the default in `src/app/device_config.h` if it differs), then repeat.
3. **Timing:**
   - `timingNNNN.json` shows `imu_time_source` `sensor`, the auto checks passed, and `imu_period_ns_l2` ≈ 2,000,000 (500 Hz), or ≈ 5,000,000 with a "did not confirm the IMU setting" warning (older firmware: note it here).
   - In `packetstateNNNN.tsv`, the stamp of packet k+1 minus that of packet k ≈ `time_interval_100ns · 100 · 96 / 95` ns (within ~1 µs): this confirms the per-point time formula.
   - `bin/replay_packets packetsNNNN.bin` shows no unexpected gaps.
4. **Resources:** over a 5 min recording on a 2 GB Pi 5 (or the dev Pi 5 under `systemd-run --scope -p MemoryMax=1900M`), record peak RSS (`/usr/bin/time -v`), CPU, and any backlog or "packet buffer grew" warnings here.

| Measured | Value |
|---|---|
| Commands without an answer (#125) | none (firmware 35.1.1.8 and 35.1.1.13, 2026-11-09). 35.1.1.8 refused the IMU setting (`0x20`, parameter not supported: 200 Hz stays); 35.1.1.13 accepts it |
| IMU rate | 500 Hz (period 2.000 ms) on 35.1.1.13, after one power cycle |
| Mount | `"+Z +X +Y"` on the handheld (dome forward, connector right); axes from the user manual's figure, no wall test |
| Level check | acc (0.04, −0.02, 1.00) g with the handheld held level (2026-12-26) |
| Point packet spacing | 480 µs (96 points, 5 µs each) for 98.8% of the packets; about every 80th comes 20 µs later (sensor stamps, 2026-12-26) |
| Peak RSS / CPU, 5 min | — |
| Finalization time | 4 min 29 s for a recording of 11 min (2026-12-15) |
