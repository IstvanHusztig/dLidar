# dLidar phone protocol, version 1

The contract between dLidar (the scanner) and a client such as the Android app. It is the same over every transport: the local Unix socket and Bluetooth LE. The requirements are in `openspec/specs/phone-api/spec.md` and its neighbours `phone-*`; this document explains them for client authors.

Version 1 lets a client query and watch the scanner, start and stop recordings, put the scanner on a Wi-Fi network, and read its log.

## Framing

- Every message is one compact UTF-8 JSON object followed by `\n`. There is no raw newline inside a message (newlines in text are escaped as `\n` by JSON).
- A message from a client is at most **4096 bytes including the `\n`**. A message from dLidar is at most **16384 bytes including the `\n`**.
- dLidar treats everything a client writes on one connection as one byte stream: a write may hold several messages or part of one. Collect bytes until `\n`, then parse.
- A client line over 4096 bytes is answered with error `too_large` (`"id":null`); dLidar discards it up to the next `\n` and keeps the connection open.

## Messages

In the examples, `→` is a message from the client and `←` one from dLidar.

**Request:** `v` (protocol version, required), `id` (an integer 0 to 2147483647 chosen by the client), `cmd`, and optional `args` (an object).

```
→ {"v":1,"id":7,"cmd":"status.get"}
```

**Response:** exactly one per request, with the same `id`. `ok:true` always has a `result` object (possibly empty).

```
← {"id":7,"ok":true,"result":{"state":"idle","chunks":0,"points":0,"last_ok":true,"location":"/home/pi/PointCloudDump/","free_bytes":61203456000,"warnings":[],"summary":null,"rec_t":null,"blind_passage":null,"blind_passage_monitor":false,"sensor":{"connected":true,"state":"idle","fault":false,"warning":false,"text":"Mid-360S state idle, core 38.10 C; no fault codes","core_temp_c":38.1,"cause":null},"system":{"cpu_temp_c":47.9,"fan_percent":29,"fan_rpm":3180,"fan_stopped":false}}}
← {"id":8,"ok":false,"error":{"code":"unknown_command","message":"unknown command \"reboot\""}}
```

**Event:** pushed without a request. `seq` counts the events sent on this connection from 1; `dropped`, when present, is the number of events left out just before this one. `data` is always an object.

```
← {"event":"progress","seq":5,"data":{"chunks":12,"points":168000,"rec_t":11.98}}
← {"event":"state","seq":9,"dropped":3,"data":{"state":"idle","chunks":40,"points":560000,"last_ok":true,"location":"/home/pi/PointCloudDump/dLidar-scan-0007"}}
```

## Ordering and ids

- dLidar handles a connection's requests one at a time, and responses come in request order. Several requests may be in flight.
- No command waits for the device: every response comes within milliseconds unless the link stalls. A timeout of about 5 s is right; after a timeout, call `status.get` rather than reconnect. A response that arrives after its timeout can be dropped.
- Ids are scoped to the connection, and dLidar never checks them for reuse. Counting from 1 on each connection and wrapping is fine.
- An error with `"id":null` caused by a line (`too_large`, or `bad_request` when no valid id could be read) takes that line's place in the response order: the client may complete its **oldest pending request** with it. `too_many_clients` belongs to no request.

```
→ {"v":1,"id":5,"cmd":"info.get"}
→ this is not JSON
→ {"v":1,"id":6,"cmd":"hello"}
← {"id":5,"ok":true,"result":{"version":"0e1e413","sensor":"unitree_l2","sensor_model":"unitree_l2","recording_format":6,"protocol":1}}
← {"id":null,"ok":false,"error":{"code":"bad_request","message":"not valid JSON"}}
← {"id":6,"ok":true,"result":{"protocol":1,"server":"dLidar","commands":["hello","status.get","info.get","recording.start","recording.stop","system.shutdown","wifi.connect","wifi.status","log.get","scans.list","scans.rename","scans.delete","scans.summary"],"events":["state","warning","progress","summary","sensor","system"],"limits":{"max_request_bytes":4096,"max_message_bytes":16384}}}
```

## Events and gaps

- Nothing is sent when a connection opens; the first event is `seq:1`, sent at the next change. **Call `status.get` after every (re)connect.**
- Over BLE a connection opens when the client turns on TX notifications; events before that are neither sent nor counted.
- `seq` never jumps: events that are left out get no `seq`. `dropped` on the next event is the loss signal; then call `status.get`. dLidar always keeps a client's latest state, latest progress and latest sensor status, so the next events after a gap are current.
- `progress` comes at most once per second. The last `progress` of a recording comes before the `finalizing` state; none comes after it. The recording's totals (its last, partial chunk included) are in the final `idle` or `error` state.

## Errors

| Code | When | `id` |
|---|---|---|
| `bad_request` | not JSON, not an object, `v`/`id`/`cmd` missing or of the wrong type or range, `args` not an object, an argument the command does not define (the message names it) | the request's id, or `null` if none could be read |
| `unknown_command` | `cmd` is not a command of this server | the request's id |
| `unsupported_version` | `v` is not 1; the error carries `"supported":[1]` | the request's id |
| `busy` | not now: `recording.start` while the last recording is still being saved (`finalizing`), try again once the state is `idle`; `wifi.connect` while another Wi-Fi join is running, try again after its result; `scans.rename` / `scans.delete` / `scans.summary` of the scan being recorded or saved | the request's id |
| `unavailable` | `log.get`: the scanner's log cannot be read; `scans.rename` / `scans.delete`: the file system refused (the message says why) | the request's id |
| `not_found` | `scans.rename` / `scans.delete` / `scans.summary`: no scan folder with that name | the request's id |
| `exists` | `scans.rename`: the new name is taken | the request's id |
| `too_large` | a line over 4096 bytes | `null` |
| `too_many_clients` | another client is already connected; the connection is then closed | `null` |

```
→ {"v":2,"id":3,"cmd":"hello"}
← {"id":3,"ok":false,"error":{"code":"unsupported_version","message":"protocol version 2 is not supported","supported":[1]}}
→ {"v":1,"id":4,"cmd":"status.get","args":{"verbose":true}}
← {"id":4,"ok":false,"error":{"code":"bad_request","message":"unknown argument \"verbose\" for status.get"}}
← {"id":null,"ok":false,"error":{"code":"too_many_clients","message":"another client is connected"}}
```

`supported` lists every version the scanner speaks. If the client's version is above the highest, tell the user to update the scanner; if it is below the lowest, to update the app.

## Commands

### `hello`

Optional; a client is never required to send it first. Lists the server's commands and events and its limits.

```
→ {"v":1,"id":1,"cmd":"hello"}
← {"id":1,"ok":true,"result":{"protocol":1,"server":"dLidar","commands":["hello","status.get","info.get","recording.start","recording.stop","system.shutdown","wifi.connect","wifi.status","log.get","scans.list","scans.rename","scans.delete","scans.summary"],"events":["state","warning","progress","summary","sensor","system"],"limits":{"max_request_bytes":4096,"max_message_bytes":16384}}}
```

### `status.get`

| Field | Meaning |
|---|---|
| `state` | `idle`, `preparing` (sensor start-up), `recording`, `finalizing` (files being finished) or `error`. `error` lasts until the next recording starts or a `recording.stop` clears it; a start is accepted in `error` as in `idle`. |
| `chunks`, `points` | of the current or last recording (unsigned 64-bit for `points`) |
| `last_ok` | the last finished recording was saved completely; `true` before the first recording |
| `location` | an absolute path, never empty: the scan folder of the current recording from Recording on, and of the last one afterwards (`/home/pi/PointCloudDump/dLidar-scan-0007`); the output directory before the first recording since dLidar started |
| `free_bytes` | free space there, or `null` if it cannot be read |
| `warnings` | the current or last recording's warnings (`kind`, `text`), at most the 16 newest, emptied when a recording starts. The reason for `error` is among them. |
| `summary` | the last recording's summary (as in the `summary` event), or `null` |
| `rec_t` | the recording time (s, the clock of the LAZ point times: 0 at the recording's first point) of the newest point written in the current or last recording, or `null` before it has points |
| `blind_passage` | the open blind passage of the current recording: the `passage` object of its `blind_passage` warning (see "Blind passages"), or `null` |
| `blind_passage_monitor` | `true` while the scanner can report blind passages (the detector is on with its thresholds set, and has not failed during the current recording), otherwise `false`. A scanner without the field (before recording format 5) cannot report them. |
| `sensor` | the sensor's latest status, as in the `sensor` event, or `null` before the first one (and from a scanner without the field). |
| `system` | the scanner computer's latest temperature and fan, as in the `system` event, or `null` before the first reading (and from a scanner without the field). |

The state is never older than a `state` event the client already received.

```
→ {"v":1,"id":2,"cmd":"status.get"}
← {"id":2,"ok":true,"result":{"state":"error","chunks":0,"points":0,"last_ok":false,"location":"/home/pi/PointCloudDump/","free_bytes":null,"warnings":[{"kind":"sensor_failed","text":"The sensor did not start."}],"summary":null,"rec_t":null,"blind_passage":null,"blind_passage_monitor":false,"sensor":{"connected":false,"state":null,"fault":false,"warning":false,"text":null,"core_temp_c":null,"cause":"this computer has no address 192.168.1.50 on the sensor's network: is the sensor's Ethernet cable plugged in?"},"system":{"cpu_temp_c":52.4,"fan_percent":49,"fan_rpm":5520,"fan_stopped":false}}}
```

### `info.get`

| Field | Meaning |
|---|---|
| `version` | the dLidar build (`git describe`) |
| `sensor` | the configured sensor: `unitree_l2` or `livox_mid360s` |
| `sensor_model` | the sensor model, as in `timingNNNN.json`: `unitree_l2`, `livox_mid360s` (today the same as `sensor`; a model name may differ from the sensor id later) |
| `recording_format` | the recording format version (3) |
| `protocol` | 1 |
| `hostname` | the scanner's short host name (`gethostname()` up to the first `.`), e.g. `dlidar-01`. Optional: older builds leave it out, and it is left out when the name cannot be read. |

```
→ {"v":1,"id":3,"cmd":"info.get"}
← {"id":3,"ok":true,"result":{"version":"0e1e413-dirty","sensor":"livox_mid360s","sensor_model":"livox_mid360s","recording_format":6,"protocol":1,"hostname":"dlidar-01"}}
```

### `recording.start`

Starts a recording in `idle` or `error`. No arguments. The answer comes at once and carries `accepted` and `state`, the state the command saw:

| Answer | When |
|---|---|
| `accepted:true` | the state was `idle` or `error`; a recording starts, and the `state` events `preparing`, `recording`, … follow |
| `accepted:false` | nothing to do: a recording is already `preparing` or `recording`, and goes on unaffected |
| error `busy` | the last recording is still `finalizing`; nothing starts. Try again once the state is `idle`. |

```
→ {"v":1,"id":5,"cmd":"recording.start"}
← {"id":5,"ok":true,"result":{"accepted":true,"state":"idle"}}
→ {"v":1,"id":6,"cmd":"recording.start"}
← {"id":6,"ok":true,"result":{"accepted":false,"state":"recording"}}
→ {"v":1,"id":9,"cmd":"recording.start"}
← {"id":9,"ok":false,"error":{"code":"busy","message":"the last recording is still being saved; try again when it is idle"}}
```

A start from `error` answers `{"accepted":true,"state":"error"}`. Whether the sensor started is told by the events (`recording`, or `error` with a `sensor_failed` warning), not by the answer.

### `recording.stop`

Stops the running recording in `preparing` or `recording`: the files are saved normally. In `error` it clears the error: the state goes back to `idle` (openspec `scanner-recovery`). No arguments.

| Answer | When |
|---|---|
| `accepted:true` | the state was `recording` (then `finalizing` and `idle` follow), `preparing` (the start-up is abandoned, no files are written, and `idle` follows) or `error` (the user has seen the error: the `idle` state event follows; `last_ok` and `warnings` stay until the next start) |
| `accepted:false` | nothing to do: the state was `idle` or `finalizing` |

```
→ {"v":1,"id":7,"cmd":"recording.stop"}
← {"id":7,"ok":true,"result":{"accepted":true,"state":"recording"}}
→ {"v":1,"id":8,"cmd":"recording.stop"}
← {"id":8,"ok":true,"result":{"accepted":false,"state":"idle"}}
```

Every client may send both commands: the bonded phone over BLE and a local socket client. They are handled one at a time, so a stop from the phone and one from a socket client at the same moment save the recording once. dLidar prints one line per command (`phone: start`, `local client: stop ignored, idle`).

### `system.shutdown`

Powers the scanner off: any recording is saved first. No arguments. Listed in `hello` only when the scanner can power off (the device; not in tests or tools without power control); otherwise it is an `unknown_command`.

A recording that is `preparing`, `recording` or `finalizing` is not refused: it is stopped (a start-up abandoned) and saved completely first, and its `state` events (`finalizing`, `idle`) are still sent. The power-off follows at least 2 s after the answer, so the answer leaves over BLE before the link goes down; with a long save, it follows once the recording is saved. No event follows for the shutdown itself; the link simply ends.

| Answer | When |
|---|---|
| `accepted:true` | the shutdown starts |
| `accepted:false` | a shutdown is already under way; nothing new starts |

```
→ {"v":1,"id":9,"cmd":"system.shutdown"}
← {"id":9,"ok":true,"result":{"accepted":true}}
```

When the system refuses the power-off (the polkit rule `systemd/50-dlidar-poweroff.rules` is not installed), dLidar prints a warning to its log (`log.get`) and keeps running, and a later `system.shutdown` is accepted again. dLidar prints `phone: shutdown, saving any recording and powering down`. Once the Pi has halted, its own green activity LED stops flashing; then the power can be cut.

### `wifi.connect`

Puts the scanner on a Wi-Fi network that the phone found by its own scan: the scanner never scans. Arguments:

| Argument | |
|---|---|
| `ssid` | the network name, 1 to 32 bytes of UTF-8 (hidden networks and names that are not UTF-8 are not supported) |
| `security` | `wpa2-psk` (also for a WPA2/WPA3 transition network), `wpa3-sae` or `open` |
| `psk` | the password: 8 to 63 printable ASCII characters, or 64 hexadecimal digits. Required for `wpa2-psk` and `wpa3-sae`; leave it out for `open`. |

The answer comes at once: `{"accepted":true,"timeout_s":60}`. The outcome follows as one `result` event ("Results that come later"), within `timeout_s` seconds:

| Result | When |
|---|---|
| `ok:true`, `result` `{"ssid","ip"}` | the scanner joined; `ip` is its IPv4 address there (`null` if it got none) |
| error `wrong_password` | the network rejected the password |
| error `not_found` | the network is not in range. The scanner relies on its last periodic scan, so a network that is not there may also end in `timeout`. |
| error `timeout` | no outcome within `timeout_s` |
| error `failed` | any other reason; the message says which (for example the polkit rule missing on the scanner, NetworkManager not running, no Wi-Fi device). Show it as it is. |

```
→ {"v":1,"id":20,"cmd":"wifi.connect","args":{"ssid":"Home","security":"wpa2-psk","psk":"secret123"}}
← {"id":20,"ok":true,"result":{"accepted":true,"timeout_s":60}}
← {"event":"result","seq":4,"op":20,"ok":true,"result":{"ssid":"Home","ip":"192.168.1.50"}}
→ {"v":1,"id":21,"cmd":"wifi.connect","args":{"ssid":"Site","security":"open"}}
← {"id":21,"ok":false,"error":{"code":"busy","message":"another Wi-Fi join is still running; try again when it has ended"}}
→ {"v":1,"id":22,"cmd":"wifi.connect","args":{"ssid":"Home","security":"wpa2-psk","psk":"short"}}
← {"id":22,"ok":false,"error":{"code":"bad_request","message":"\"psk\" must be 8 to 63 printable ASCII characters or 64 hexadecimal digits"}}
```

Other `bad_request` cases name the argument the same way: `ssid` missing, empty or over 32 bytes; `security` missing or unknown; `psk` missing for a secured network or given for an open one; an argument that is not a string. The message never contains the password.

What the scanner does with the network:
- It saves the network only when the join succeeded, next to the networks it already knows, and joins whichever saved network is in range after a reboot. A network sent again under the same name replaces the saved one: this is how its password is changed.
- After any error nothing is saved, the saved networks are unchanged, and the scanner rejoins the network it was on before, all within `timeout_s`. A wrong password therefore never cuts off a scanner that is reached over Wi-Fi.
- The network the scanner is already on is joined again in full, with a short Wi-Fi drop.
- It never touches the sensor's Ethernet connection, so a join during a recording is allowed.
- The password appears in no log line, no message and no event.
- Bluetooth and Wi-Fi share the Pi's radio: the BLE link may drop while the scanner joins. Reconnect through the bond and send `wifi.status`: `last` gives the outcome of the lost `result` event.

dLidar prints one line for the request (`phone: wifi.connect Home (wpa2-psk)`) and one for the outcome (`Wi-Fi: connected to Home, 192.168.1.50`, `Wi-Fi: Home: wrong password`).

### `wifi.status`

No arguments; the answer comes at once.

| Field | Meaning |
|---|---|
| `state` | `connected`, `connecting` (a `wifi.connect` is running, or the scanner is joining a saved network by itself), `disconnected` or `unavailable` (no Wi-Fi device, or NetworkManager is not running: do not offer Wi-Fi setup) |
| `ssid`, `ip` | the network and the scanner's IPv4 address on it; while a `wifi.connect` runs, `ssid` is the network being joined. `null` when there is none. |
| `last` | the most recent `wifi.connect` since dLidar started: `ssid` and `result`, which is `pending` while it runs, then `connected` or the result's error code. `null` if there was none. |

```
→ {"v":1,"id":23,"cmd":"wifi.status"}
← {"id":23,"ok":true,"result":{"state":"connecting","ssid":"Home","ip":null,"last":{"ssid":"Home","result":"pending"}}}
→ {"v":1,"id":24,"cmd":"wifi.status"}
← {"id":24,"ok":true,"result":{"state":"connected","ssid":"Home","ip":"192.168.1.50","last":{"ssid":"Home","result":"connected"}}}
```

### `log.get`

Reads the scanner's log: the lines of the dLidar service, and systemd's lines about it (started, stopped, exited, crashed, restarted), newest first, one page per request. Nothing else from the system is ever included. Lines of a dLidar started by hand (over SSH) go to its terminal and are not in the log.

| Argument | Meaning |
|---|---|
| `before` | optional: the `more` of an earlier answer; the page then starts just older than that page's last line. Without it the page starts at the newest line. |
| `limit` | optional: at most this many lines, an integer 1–200, default 50 |
| `level` | optional: the lowest level returned, `info` (default, every line), `warning` (warnings and errors) or `error` |

The answer has `entries` and `more`. Each entry:

| Field | Meaning |
|---|---|
| `t` | the time in Unix milliseconds, from the scanner's clock. The Pi has no battery-backed clock, so offline the time can be wrong or jump at a reboot: order lines by their position, not by `t`. |
| `boot` | a short id of the boot the line was written in; it changes at each reboot, so a client can mark restarts |
| `level` | `info`, `warning` (dLidar's lines starting `WARNING:`, systemd's warnings) or `error` (dLidar's `ERROR:` lines, systemd's errors) |
| `source` | `dlidar` (the service's own lines) or `system` (systemd's lines about the service) |
| `text` | the line, at most 1024 bytes of UTF-8 |

`more` is the cursor for the next, older page, an opaque string (about 130 characters), or `null` at the start of the log. Pages do not shift while new lines arrive: paging with `before` until `more` is `null` returns every line once. To see new lines, ask again without `before` and drop the lines you already hold.

A page always fits the 16384-byte message limit, and one request reads a bounded part of the log. So a page may hold fewer lines than `limit`, even none (a rare `level` over a long stretch), while `more` is not `null`: keep paging. A `before` that is not in the form of a cursor answers `bad_request`; a cursor whose line was removed by the log's rotation continues at the newest remaining older line.

```
→ {"v":1,"id":30,"cmd":"log.get","args":{"limit":3}}
← {"id":30,"ok":true,"result":{"entries":[{"t":1793781326123,"boot":"36276c97","level":"info","source":"dlidar","text":"Ready: start and stop recordings from the phone."},{"t":1793781325870,"boot":"36276c97","level":"warning","source":"dlidar","text":"WARNING: Bluetooth (bluetoothd) is gone; the phone link waits for it"},{"t":1793781320410,"boot":"36276c97","level":"info","source":"system","text":"Started dlidar.service - dLidar LiDAR scanner (phone link, pairing button)."}],"more":"s=3e6faae9ca9e45fb808bd1e603aa7e2d;i=3fa91;b=36276c9730b3433b91d86044fa35fc8a;m=8f1e2a;t=65f6ee2e1c4a2;x=7d1c0e5f3a9b2c44"}}
→ {"v":1,"id":31,"cmd":"log.get","args":{"before":"s=3e6faae9ca9e45fb808bd1e603aa7e2d;i=3fa91;b=36276c9730b3433b91d86044fa35fc8a;m=8f1e2a;t=65f6ee2e1c4a2;x=7d1c0e5f3a9b2c44","limit":2}}
← {"id":31,"ok":true,"result":{"entries":[{"t":1793781315402,"boot":"36276c97","level":"info","source":"system","text":"dlidar.service: Scheduled restart job, restart counter is at 1."},{"t":1793781310398,"boot":"36276c97","level":"warning","source":"system","text":"dlidar.service: Failed with result 'signal'."}],"more":"s=3e6faae9ca9e45fb808bd1e603aa7e2d;i=3fa8e;b=36276c9730b3433b91d86044fa35fc8a;m=8b0c11;t=65f6ee2d4f8a0;x=1a2b3c4d5e6f7081"}}
→ {"v":1,"id":32,"cmd":"log.get","args":{"level":"warning","limit":1}}
← {"id":32,"ok":true,"result":{"entries":[{"t":1793781325870,"boot":"36276c97","level":"warning","source":"dlidar","text":"WARNING: Bluetooth (bluetoothd) is gone; the phone link waits for it"}],"more":"s=3e6faae9ca9e45fb808bd1e603aa7e2d;i=3fac7;b=36276c9730b3433b91d86044fa35fc8a;m=c1efbf;t=65f6ee330bd6f;x=22fe7aa7b597862e"}}
→ {"v":1,"id":33,"cmd":"log.get","args":{"limit":500}}
← {"id":33,"ok":false,"error":{"code":"bad_request","message":"\"limit\" must be an integer from 1 to 200"}}
→ {"v":1,"id":34,"cmd":"log.get"}
← {"id":34,"ok":false,"error":{"code":"unavailable","message":"cannot open the journal: Permission denied"}}
```

dLidar prints nothing for `log.get`, so reading the log adds no lines to it.

### `scans.list`

The recordings on the scanner: every folder directly in the output directory (`~/PointCloudDump/`) whose name does not start with `.`. That is every scan folder (`<station>-scan-<nr>`, renamed or not) and the `recovered_<time>` folders of older builds; never files. Newest first: by `modified` (the folder's modification time, which changes while its files are written), then by name. Arguments, both optional: `limit` (1 to 50, default 20) and `before` (a page's `more`, to read the next page). An answer is at most 16 KiB; it may hold fewer than `limit` entries (long names), and then `more` continues where it stopped. `more` is `null` on the last page. A cursor stays valid when scans are renamed or deleted in between.

| Field | |
|---|---|
| `name` | the folder's name, the argument for `scans.rename` and `scans.delete` |
| `modified` | the folder's modification time, Unix seconds (the Pi's clock) |
| `bytes` | the size of the files in it |
| `recording` | `true` for the scan being recorded or saved (state `recording` or `finalizing`); it cannot be renamed or deleted then |

```
→ {"v":1,"id":20,"cmd":"scans.list","args":{"limit":2}}
← {"id":20,"ok":true,"result":{"scans":[{"name":"dLidar-scan-0004","modified":1796640423,"bytes":50245586,"recording":true},{"name":"Cave entrance","modified":1796640401,"bytes":18600088,"recording":false}],"more":"1796640401/Cave entrance"}}
→ {"v":1,"id":21,"cmd":"scans.list","args":{"before":"1796640401/Cave entrance","limit":2}}
← {"id":21,"ok":true,"result":{"scans":[{"name":"dLidar-scan-0002","modified":1796640375,"bytes":43239561,"recording":false}],"more":null}}
```

### `scans.rename`

Renames a scan folder: arguments `name` (as listed) and `new_name`, both required. Only the folder is renamed; the files in it keep their names (`lidar0007.laz`, …). `new_name` is 1 to 255 bytes of UTF-8 (the app sends NFC), without `/`, without control characters (U+0000–U+001F, U+007F–U+009F) and not starting with `.`; everything else is allowed, spaces, emoji and `: * ? " < > | \` included, and is used as it is (no trimming). The name goes to the file system as it is, never through a shell, and the log line replaces control characters with `?`. The scanner numbers new scans only by folders named `<anything>-scan-<digits>`, so a folder renamed to another name no longer counts, and a later scan may get its number again (the folder names stay distinct). The answer is `{}` once the folder is renamed. Errors: `not_found`, `exists`, `bad_request` (a name not allowed, or one that would leave the output directory), `busy` (the scan is being recorded or saved; written to the log as a warning).

```
→ {"v":1,"id":22,"cmd":"scans.rename","args":{"name":"dLidar-scan-0003","new_name":"Cave entrance"}}
← {"id":22,"ok":true,"result":{}}
→ {"v":1,"id":23,"cmd":"scans.rename","args":{"name":"dLidar-scan-0002","new_name":"Cave entrance"}}
← {"id":23,"ok":false,"error":{"code":"exists","message":"a scan with that name exists"}}
```

### `scans.delete`

Deletes a scan folder with everything in it, permanently: argument `name`, required. The answer is `{}` once the folder is gone (milliseconds; up to about a second for a large point cloud on the SD card). Errors: `not_found`, `bad_request` (a name that would leave the output directory), `busy` (the scan is being recorded or saved; written to the log as a warning), `unavailable` (the file system refused). dLidar prints `phone: delete <name>` (and `phone: rename <name> -> <new name>`).

```
→ {"v":1,"id":24,"cmd":"scans.delete","args":{"name":"dLidar-scan-0004"}}
← {"id":24,"ok":false,"error":{"code":"busy","message":"dLidar-scan-0004 is being recorded or saved; try again when it is idle"}}
→ {"v":1,"id":25,"cmd":"scans.delete","args":{"name":"dLidar-scan-0002"}}
← {"id":25,"ok":true,"result":{}}
```

### `scans.summary`

What a scan keeps about its recording (openspec `scans-summary`): argument `name`, required, as `scans.list` gives it. The scanner reads the scan's `summaryNNNN.json`, written when the recording was saved (or by the start-up recovery of an interrupted one). A scan from an older build has no summary file and is answered from its `timingNNNN.json` and `eventsNNNN.tsv`. Read on the spot; dLidar prints nothing.

| Field | |
|---|---|
| `summary` | the recording's summary: the fields of `status.get`'s `summary` (`imu_mode`, `decision`, `imu_in`, `imu_out`, `lost_samples`), or `null` when the scan has none (no timing file: a recording that failed before it was saved). `imu_mode` may also be `undecided`. |
| `events` | the warnings and errors raised during the recording, in the order raised. Each is `{t, level, kind, text}`. `t` is the recording time in s (the newest point's time when it was raised), `null` before the first point. `kind` and `text` are those of the live `warning` event. A blind passage is one entry, `kind` `blind_passage`, at its start, with a `passage` object: the start's fields (`t`, `decided_t`, `since`, `axis`, `reading`, `value`, `l_min`, `ratio`), `duration` from its end, or `null` when the recording has no end for it (power loss), and `note` when the end has one. |
| `events_recorded` | `true` when the scan kept every warning (recording format 6 and later). `false` for older scans: format 5 scans give only their blind passages, older ones none. |
| `truncated` | only when the events do not all fit into the 16 KiB answer: how many were left out at the end. |

Levels: `error` for `storage_failed`, `sensor_failed`, `sensor_silent`, `recording_failed`, `blind_passage_failed` and `sensor_fault`; `warning` for `lens_dirty`, `storage_slow`, `storage_low_space`, `blind_passage` and `sensor_warning`. Errors: `not_found`, `bad_request` (a name that would leave the output directory), `busy` (the scan is being recorded or saved).

```
→ {"v":1,"id":26,"cmd":"scans.summary","args":{"name":"dLidar-scan-0002"}}
← {"id":26,"ok":true,"result":{"summary":{"imu_mode":"sensor","decision":"sensor stamps accepted","imu_in":6934,"imu_out":6934,"lost_samples":0},"events":[{"t":12.0,"level":"warning","kind":"lens_dirty","text":"WARNING: lens dirty percentage = 7.5 % (threshold 5 %) - clean the sensor housing, points may be degraded."},{"t":30.0,"level":"warning","kind":"blind_passage","text":"WARNING: blind passage along (0.98, 0.10, 0.05) since 30.0 s","passage":{"t":30.0,"decided_t":33.0,"since":30.0,"axis":[0.98,0.1,0.05],"reading":"l_min","value":3.25,"l_min":3.25,"ratio":0.004,"duration":11.0,"note":"recording_end"}}],"events_recorded":true}}
```

## Events

| Event | `data` |
|---|---|
| `state` | each state change: `state`, `chunks`, `points`, `last_ok`, `location` |
| `warning` | `kind` and `text`: show the text as it is, it is complete and readable; `blind_passage` and `blind_passage_end` also carry `passage` |
| `progress` | `chunks`, `points` and `rec_t` (as in `status.get`), at most once per second |
| `sensor` | the sensor's status changed (see below): `connected`, `state`, `fault`, `warning`, `text`, `core_temp_c`, `cause` |
| `system` | the scanner computer's temperature or fan changed (see below): `cpu_temp_c`, `fan_percent`, `fan_rpm`, `fan_stopped` |
| `summary` | at the end of a recording: `imu_mode` (`sensor` = IMU times from the sensor's clock, the normal case; `host_aligned` = rebuilt from arrival times, a fallback; `auto` = too short to decide), `decision` (a readable reason, show as it is), `imu_in`, `imu_out`, `lost_samples` |

Warning kinds: `lens_dirty`, `storage_failed`, `storage_slow`, `storage_low_space`, `sensor_failed`, `sensor_silent`, `recording_failed`, `blind_passage`, `blind_passage_end`, `sensor_fault`, `sensor_warning`. Warnings report events, not conditions: there is no "cleared" event, except that `blind_passage_end` ends what `blind_passage` started (see "Blind passages"). A client must accept kinds it does not know (new ones may be added within protocol 1).

`sensor_fault` (openspec `livox-diagnostics`): the sensor reports a fault of its own. On the Mid-360S that is an error or fatal fault (HMS) code, or its error state. It is sent once per new fault, during a recording or before `sensor_failed` at a failed start (a held warning code at a failed start gives `sensor_warning` there instead), and is never left out (`dropped`), like the blind-passage warnings. The text names the sensor's state and codes, with Livox's meaning and remedy: `ERROR: the sensor reports a fault: Mid-360S state error, core 55.86 C; fatal 0x0116 abnormal external voltage: check the external voltage (battery, cable); …`. The recording goes on; when the sensor then stops sending, `sensor_silent` follows, and `sensor_failed` and `sensor_silent` texts end with ` The sensor reports: …` when the sensor reports a fault. Warning codes go out as `sensor_warning` (below); info codes are only logged (`log.get`).

`sensor_warning` (openspec `livox-diagnostics`): the sensor reports a warning of its own, sent once per recording for each warning code it newly reports (Mid-360S examples: `0x0104` window dirty, `0x0102`/`0x0103`/`0x0201` temperature, the time-sync codes; not `0x0401` "link was down, now recovered", which the sensor keeps from every power-up). It is not sent with a `sensor_fault` for the same report, whose text already holds every code. Text: `WARNING: the sensor reports: Mid-360S state sampling, core 41.20 C; warning 0x0104 window dirty, point cloud less reliable: clean the window`. Level `warning`; like other warnings it may be left out when a client falls behind (`dropped`), and it stays in `status.get`'s `warnings` and the scan's events.

`sensor_failed` names the cause when the sensor gives one: `ERROR: the sensor did not start: ` followed by it, for example `this computer has no address 192.168.1.5 on the sensor's network: is the sensor's Ethernet cable plugged in?`, `no Mid-360S found within 10 s; check its power, the network and that this computer has 192.168.1.5.` or `the Mid-360S sent no packet for 10 s.`; without one it is `ERROR: the sensor did not start.`

### Sensor status

The `sensor` event (openspec `scanner-recovery`) says what the sensor itself is doing, which the device's `state` does not: the device can be `idle` while the sensor is unplugged or in error. The scanner watches the sensor between recordings too (about once a second) and sends the event whenever something a user would see changes: connected or not, the cause, the sensor's state, `fault` or `warning`, a new fault or warning code, or the core temperature (`core_temp_c`) moving by 1 °C or more from the value last sent (openspec `sensor-core-temperature`). The latest is also `status.get`'s `sensor`; a client that fell behind gets the latest when it reads again.

| Field | Meaning |
|---|---|
| `connected` | the scanner gets the sensor's status reports. `false`: unplugged, powered off, or not reachable; then `cause` says why. A sensor that reports no status of its own (the Unitree L2) is never sent. |
| `state` | the sensor's own work state, or `null` when unknown. Mid-360S: `idle` (not spinning, the normal state between recordings), `motor start-up`, `ready`, `sampling` (measuring: during a recording), `self-check`, `error`, `upgrade`; other values may come (`state 7`). |
| `fault` | the sensor reports a fault (an error or fatal code, or its error state): it will not record properly. The text says which and what to do. |
| `warning` | the sensor reports a warning code worth showing (as `sensor_warning`). |
| `text` | the whole status in one readable line, show as it is: `Mid-360S state error, core 55.86 C; fatal 0x0116 abnormal external voltage: check the external voltage (battery, cable); …`, or `null` when not connected. |
| `core_temp_c` | the sensor's own core temperature in °C (Mid-360S: 0.01 °C steps, from its status report), or `null` when the sensor does not report one (the L2, not connected). Use it instead of reading the number out of `text`. |
| `cause` | when not connected, why, show as it is: `this computer has no address 192.168.1.50 on the sensor's network: is the sensor's Ethernet cable plugged in?` or `the sensor sends no status: check its power and its Ethernet cable.`; otherwise `null`. |

A Mid-360S found sampling while no recording runs (a stop whose idle command was lost, or its own power-up default) is set back to idle within about 3 s; its `state` then goes `sampling` → `idle`.

```
← {"event":"sensor","seq":9,"data":{"connected":false,"state":null,"fault":false,"warning":false,"text":null,"core_temp_c":null,"cause":"the sensor sends no status: check its power and its Ethernet cable."}}
← {"event":"sensor","seq":10,"data":{"connected":true,"state":"idle","fault":false,"warning":false,"text":"Mid-360S state idle, core 38.10 C; warning 0x0401 communication link was down, now recovered: check the communication link","core_temp_c":38.1,"cause":null}}
```

### System health

The `system` event (openspec `system-health`) gives the scanner computer's own temperature and cooling fan (Raspberry Pi 5), read every 5 s whether or not a recording runs. It is sent on the first reading after the start and then whenever the temperature has moved by 1 °C or more from the value last sent, the fan's duty changes, the fan stops or turns again (`fan_stopped`), or a value appears or goes; the rpm alone never sends it. The latest is also `status.get`'s `system`; a client that fell behind gets the latest when it reads again. It is no warning: how to show it, and what to make of a high temperature, is the app's.

| Field | Meaning |
|---|---|
| `cpu_temp_c` | the CPU temperature in °C, 0.1 °C steps, or `null` if the computer does not offer it. The Pi 5 slows itself down from about 80 °C and harder at 85 °C. |
| `fan_percent` | the fan's drive, 0 to 100 % (the Pi 5 sets it in steps from the temperature: 0, 29, 49, 69, 98 % with the Active Cooler), or `null` without a fan. |
| `fan_rpm` | the fan's measured speed in revolutions per minute, or `null` without a tachometer. It may read 0 for one reading while the fan spins up; use `fan_stopped` to tell a stuck fan. |
| `fan_stopped` | `true`: the fan is driven (`fan_percent` above 0) but turned at 0 rpm in two readings in a row, 5 s apart (so it is reported 5 to 10 s after the fan stops): stuck or unplugged. `false` otherwise; `false` again (with an event) as soon as it turns. `null` when the percentage or the rpm is unknown. |

```
← {"event":"system","seq":11,"data":{"cpu_temp_c":47.9,"fan_percent":29,"fan_rpm":3180,"fan_stopped":false}}
← {"event":"system","seq":12,"data":{"cpu_temp_c":61.2,"fan_percent":49,"fan_rpm":5520,"fan_stopped":false}}
```

### Blind passages

In a smooth tunnel or a straight corridor no surface faces along the passage, and dMapper cannot hold its position along it; a stretch walked only once cannot be repaired afterwards. While recording, the scanner checks every second of recording time whether the surfaces in range constrain every direction (openspec `blind-passage-warning`, docs/recording-format.md). When the weakest direction stays weak for `persist` seconds (5 by default), it sends the warning `blind_passage`; when it stays strong again for `persist` seconds, `blind_passage_end`. A passage is shown for at most `limit` seconds (30 by default) from its decision: then `blind_passage_end` comes with note `limit`, and no new passage starts until the surfaces have been strong again for `persist` seconds (a stretch the place cannot clear goes away by itself). The rule is dMapper's (its `tools/blind_passage.py`), and matches its output exactly. dMapper suggests showing it as an advisory ("few features along the passage here"), not as an error. What the app does with them is the app's decision.

- Every connected client gets both within 1 s of `decided_t`, over Bluetooth and the socket. They are never left out, even when other events are (`dropped`).
- Blind passages are not in `status.get`'s `warnings`; `status.get`'s `blind_passage` gives the open one, so after a reconnect or a `dropped` count the client learns whether one is open.
- The shipped thresholds are dMapper's frozen rule (`l_min` below 50 for 5 s starts, at or above 100 for 5 s ends). With the detector off (`enabled = false`), no blind passage is reported and `blind_passage_monitor` is `false`.

`passage`:

| Field | Meaning |
|---|---|
| `t` | s, recording time: the start of the first second of the persisting run. On `blind_passage` the stretch's start, on `blind_passage_end` the start of the recovered run |
| `decided_t` | s, recording time when the scanner decided (the end of the second that completed the persistence) |
| `since` | s, the stretch's start: on `blind_passage` equal to `t`, on `blind_passage_end` the `t` of its `blind_passage`. Pairs an end with its start. |
| `axis` | `[x, y, z]`, unit vector of the passage's direction in the scanner's mounted frame (the LAZ frame: +X front, +Y left, +Z up), its largest component positive: the mean over the same seconds as `value` |
| `reading` | the deciding reading: `l_min` (the smallest eigenvalue of the flat surfaces' normal scatter) or `ratio` (`l_min / l_max`); no other values |
| `value` | the deciding reading's mean: on `blind_passage` over the seconds of the deciding run, on `blind_passage_end` over the stretch (the seconds before the recovered run; with note `limit` or `recording_end`, the whole stretch) |
| `l_min`, `ratio` | both readings of the second that decided it |
| `duration` | `blind_passage_end` only: s, `t - since` |
| `note` | `blind_passage_end` only, when it ended without the surfaces coming back: `limit` (shown for `limit` seconds; `t` = `decided_t` = the end of that second), `recording_end` (the recording stopped during the stretch) or `detector_stopped` (the detector failed; `blind_passage_monitor` is then `false` until the next recording); no other values |

```
← {"event":"warning","seq":31,"data":{"kind":"blind_passage","text":"WARNING: blind passage along (0.98, 0.10, 0.05) since 12.0 s","passage":{"t":12.0,"decided_t":15.0,"since":12.0,"axis":[0.98,0.1,0.05],"reading":"l_min","value":3.2,"l_min":3.2,"ratio":0.004}}}
← {"event":"warning","seq":40,"data":{"kind":"blind_passage_end","text":"blind passage ended after 8.0 s","passage":{"t":20.0,"decided_t":23.0,"since":12.0,"axis":[0.97,0.2,0.05],"reading":"l_min","value":2.8,"l_min":141.0,"ratio":0.12,"duration":8.0}}}
← {"event":"warning","seq":52,"data":{"kind":"blind_passage_end","text":"blind passage ended after 6.0 s (recording_end)","passage":{"t":31.0,"decided_t":31.0,"since":25.0,"axis":[0.99,0.1,0.0],"reading":"l_min","value":2.1,"l_min":2.1,"ratio":0.003,"duration":6.0,"note":"recording_end"}}}
```

**Testing an app without a tunnel:** in `dlidar.toml`, `[blind_passage]` `on = 1000000000`, `off = 2000000000` and `limit = 0` make every second with enough surfaces count as blind, so any recording sends `blind_passage` about `persist` seconds after the start and `blind_passage_end` with `note` `recording_end` when it stops. Without `limit = 0`, `blind_passage_end` comes with `note` `limit` 30 s after the decision, and nothing more (the reading never reaches `off`).

A whole recording, as a connected client sees it:

```
← {"event":"state","seq":1,"data":{"state":"preparing","chunks":0,"points":0,"last_ok":true,"location":"/home/pi/PointCloudDump/"}}
← {"event":"state","seq":2,"data":{"state":"recording","chunks":0,"points":0,"last_ok":true,"location":"/home/pi/PointCloudDump/dLidar-scan-0007"}}
← {"event":"progress","seq":3,"data":{"chunks":14,"points":196000,"rec_t":13.97}}
← {"event":"warning","seq":4,"data":{"kind":"lens_dirty","text":"The lens is 7% dirty; clean it."}}
← {"event":"progress","seq":5,"data":{"chunks":28,"points":392000,"rec_t":27.96}}
← {"event":"state","seq":6,"data":{"state":"finalizing","chunks":28,"points":392000,"last_ok":true,"location":"/home/pi/PointCloudDump/dLidar-scan-0007"}}
← {"event":"summary","seq":7,"data":{"imu_mode":"sensor","decision":"sensor stamps increase, evenly spaced, host rate","imu_in":10000,"imu_out":10000,"lost_samples":0}}
← {"event":"state","seq":8,"data":{"state":"idle","chunks":28,"points":392000,"last_ok":true,"location":"/home/pi/PointCloudDump/dLidar-scan-0007"}}
```

## Results that come later

Used by `wifi.connect`. `recording.start`, `recording.stop` and `system.shutdown` are not of this kind: their answer is final, and the `state` events show what follows. A command whose result takes time answers `{"accepted":true}` at once; the result comes later as event `result`, with `op` (that request's id) at the top level and `ok` plus `result` or `error` as in a response, and no `data`. It goes only to the connection that sent the request and is never left out; if that connection is lost first, the result is lost, and the command's status query gives the outcome.

```
→ {"v":1,"id":12,"cmd":"wifi.connect","args":{"ssid":"Home","psk":"secret123","security":"wpa2-psk"}}
← {"id":12,"ok":true,"result":{"accepted":true,"timeout_s":60}}
← {"event":"result","seq":14,"op":12,"ok":false,"error":{"code":"wrong_password","message":"the network rejected the password"}}
```

## Evolution rules for clients

Within protocol version 1, dLidar only adds: commands, events, result fields, enum values and error codes. Nothing is removed, renamed or changed in meaning or unit. So a client must:

- ignore unknown fields and unknown events;
- treat an unknown `state` or warning `kind` as a generic one, and an unknown error code as a generic error;
- never send arguments the scanner did not document: an unknown argument is rejected with `bad_request`, so an older scanner never silently ignores an option a newer app relies on.

## Transports

**Local socket.** A Unix stream socket `dlidar.sock` in the service's runtime directory (`/run/dlidar/dlidar.sock` under systemd), else in `$XDG_RUNTIME_DIR`, mode 0600, at most 4 clients. `tools/phone_client.py` is a command-line client:

```bash
tools/phone_client.py status.get
tools/phone_client.py --follow            # print events
```

**Bluetooth LE.** dLidar advertises while it runs and no phone is connected (`[phone] ble`, on by default). The 128-bit service UUID is in the advertisement data; the name (`[phone] name`, default `dLidar`) is in the scan response. **Match the scanner by the UUID.** Once bonded, the phone shows the same name: dLidar gives the Pi's Bluetooth adapter that name too.

| | UUID | |
|---|---|---|
| Service | `b06b0001-1294-4457-85c4-ef6a46d0c127` | |
| RX | `b06b0002-1294-4457-85c4-ef6a46d0c127` | the client writes here (write; write-without-response is handled the same); encrypted link only |
| TX | `b06b0003-1294-4457-85c4-ef6a46d0c127` | dLidar notifies here; encrypted link only |

- **Every request and every event needs the bond.** RX and TX both require an encrypted link. An unbonded phone gets an ATT security error, and Android shows its pairing prompt by itself (already when subscribing to TX). Pairing (Just Works, no PIN) only succeeds while the scanner's pairing window is open: the pairing button, and until it is mounted `tools/pair.sh` on the Pi (the signal `SIGUSR1`), which opens it for 2 minutes. A phone that was unpaired on the phone can pair again inside the window.
- **One phone at a time.** Advertising stops while a phone is connected and resumes within 0.5 s after it leaves. A second phone that connects anyway (by a cached address) is disconnected. Over BLE it does **not** get `too_many_clients`: a notification would also reach the first phone.
- **Subscribe first.** Turn on TX notifications before the first write. A connection opens when notifications go on, and `seq` counts from 1 on every new connection. A write while notifications are off is rejected (ATT error). A connected phone that has not turned on notifications within 30 s is disconnected, so a leftover link never hides the scanner.
- **Pieces.** dLidar splits each message into notifications of at most MTU−3 bytes of this connection, and never more than 512 bytes (the longest value Android delivers, also at MTU 517), and a message always starts in a fresh notification. Until the phone's first write reports the MTU, dLidar assumes 23. It sets no MTU limit of its own (Android 14+ asks for 517). The client splits its writes the same way, also at most 512 bytes; long writes (an offset) are rejected.
- **Pace.** dLidar sends at most 24 KiB/s (measured: 54 KiB/s over the air at MTU 517, no loss). A phone that does not take its notifications gets no events until it does (its latest state and progress kept, the rest counted in `dropped`), and is disconnected past 64 KiB of unsent bytes.
- There is no idle timeout once subscribed and no keep-alive; BLE's supervision timeout detects a lost link. Reconnect through the bond. When bluetoothd restarts, dLidar registers again at once.
