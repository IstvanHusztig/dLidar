// RecordSession and EventHub with fakes only (no L2, no files): a complete
// recording from FakeSensor into MemoryStorage, output channels that block
// or throw do not change it, the silent-sensor watchdog and the lens
// dirtiness warning interval.
#include "application/capture/record_session.h"
#include "application/device/event_hub.h"
#include "fake_sensor.h"
#include "memory_storage.h"
#include "recording_events.h"
#include "../check.h"

#include <array>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
#include <thread>

using namespace dlidar;
using namespace dlidar::test;

namespace
{
const int64_t kS0 = 1790000000000000000LL;

SessionConfig Config(int target_chunks = 1000)
{
    SessionConfig c;
    c.timing.mode = ImuTimeline::Mode::Sensor;
    c.timing.log = false;
    c.timing.host.log = false;
    c.target_chunks = target_chunks;
    return c;
}

// 120 point packets of 300 points (36000 points: two full chunks and a rest)
// with an IMU sample before each.
void Script(FakeSensor &s)
{
    for (int i = 0; i < 120; i++)
    {
        int64_t t = i * 3000000LL;
        s.AddImu(10 + t, kS0 + t + 2000, (uint32_t)i, 9.80665f, 0.01f * i);
        s.AddPoints(20 + t, kS0 + t + 1000, (uint32_t)i, 300);
    }
}

bool SameChunks(const std::vector<SensorChunk> &a, const std::vector<SensorChunk> &b)
{
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); i++)
    {
        const SensorChunk &x = a[i], &y = b[i];
        if (x.chunk_index != y.chunk_index || x.points.size() != y.points.size() || x.imu_data.size() != y.imu_data.size() ||
            x.packets.size() != y.packets.size() || x.timing_report != y.timing_report ||
            x.packet_state_rows != y.packet_state_rows)
            return false;
        if (memcmp(x.points.data(), y.points.data(), x.points.size() * sizeof(PointRecord)) ||
            memcmp(x.imu_data.data(), y.imu_data.data(), x.imu_data.size() * sizeof(ImuSample)) ||
            memcmp(x.packets.data(), y.packets.data(), x.packets.size() * sizeof(PacketTiming)))
            return false;
    }
    return true;
}

void TestFullRecording()
{
    printf("a full recording from FakeSensor into MemoryStorage\n");
    FakeSensor sensor;
    sensor.with_diagnostics = true;
    Script(sensor);
    MemoryStorage storage;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config());
    CHECK(session.Run(StopToken()), "run failed");

    CHECK(sensor.prepared && sensor.stopped, "sensor prepared %d stopped %d", sensor.prepared, sensor.stopped);
    CHECK(storage.opens == 1 && storage.closes == 1, "storage opened %d closed %d", storage.opens, storage.closes);
    size_t points = 0, packets = 0, imu = 0, rows = 0;
    for (const SensorChunk &c : storage.chunks)
    {
        points += c.points.size();
        packets += c.packets.size();
        imu += c.imu_data.size();
        rows += std::count(c.packet_state_rows.begin(), c.packet_state_rows.end(), '\n');
    }
    CHECK(storage.chunks.size() == 3 && points == 36000 && packets == 240 && rows == 120, "%zu chunks, %zu points, %zu packets, %zu rows",
          storage.chunks.size(), points, packets, rows);
    CHECK(imu == 120, "%zu IMU samples", imu);
    CHECK(!storage.chunks.empty() && !storage.chunks.back().timing_report.empty(), "final chunk has the timing report");
    std::vector<std::string> states = events.States();
    CHECK((states == std::vector<std::string>{"preparing", "recording", "finalizing", "idle"}), "states %zu", states.size());
    std::vector<std::string> all = events.Events();
    CHECK(std::count(all.begin(), all.end(), "summary") == 1 && std::count(all.begin(), all.end(), "progress:2") == 1,
          "summary and progress events");
}

std::vector<SensorChunk> RecordWith(EventHub &hub)
{
    FakeSensor sensor;
    sensor.with_diagnostics = true;
    Script(sensor);
    MemoryStorage storage;
    RecordSession session(sensor, storage, hub, Config());
    session.Run(StopToken());
    return storage.chunks;
}

// A channel that throws and one that blocks (registered async) do not delay,
// stop or change the recording; the others still get every event in order.
void TestFailingChannels()
{
    printf("blocking and throwing output channels do not affect a recording\n");
    std::vector<SensorChunk> reference;
    {
        EventHub hub;
        reference = RecordWith(hub);
    }

    // The blocking channel is shared with the hub's thread that is stuck in
    // it, so it stays alive after the hub has left that thread behind.
    auto blocking = std::make_shared<BlockingEvents>();
    auto blocking2 = std::make_shared<BlockingEvents>();
    ThrowingEvents throwing_sync;
    RecordingEvents sync_seen;
    auto async_seen = std::make_shared<RecordingEvents>();
    std::vector<SensorChunk> chunks;
    std::chrono::steady_clock::time_point closed;
    auto t0 = std::chrono::steady_clock::now();
    {
        EventHub hub;
        hub.AddSync(throwing_sync);
        hub.AddSync(sync_seen);
        hub.AddAsync(blocking);
        hub.AddAsync(blocking2);
        hub.AddAsync(std::make_shared<ThrowingEvents>());
        hub.AddAsync(async_seen);
        chunks = RecordWith(hub);
        t0 = std::chrono::steady_clock::now();
        CHECK(blocking->Calls() == 1, "blocking channel got %d calls", blocking->Calls());
    } // hub gives the stuck channels 1 s together, then leaves them
    closed = std::chrono::steady_clock::now();
    CHECK(closed - t0 < std::chrono::milliseconds(1800), "two stuck channels took %lld ms",
          (long long)std::chrono::duration_cast<std::chrono::milliseconds>(closed - t0).count());
    blocking->Release();
    blocking2->Release();

    CHECK(SameChunks(chunks, reference), "recording differs with failing channels");
    std::vector<std::string> want{"preparing", "recording", "finalizing", "idle"};
    CHECK(sync_seen.States() == want, "sync channel states");
    CHECK(async_seen->States() == want, "async channel states");
}

// The storage cannot open: the capture stops instead of queueing the whole
// recording in memory, and the recording ends in Error.
void TestStorageOpenFails()
{
    printf("a storage that does not open stops the recording\n");
    FakeSensor sensor;
    sensor.endless = true;
    MemoryStorage storage;
    storage.fail_open = true;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config(100000));
    CHECK(!session.Run(StopToken()), "run reported success");
    std::vector<std::string> e = events.Events();
    CHECK(std::count(e.begin(), e.end(), "warning:Fatal Error: Failed to open output streams!") == 1, "warning");
    CHECK(events.States().back() == "error" && storage.closes == 0 && sensor.stopped, "ends in error, sensor stopped");
    std::vector<std::string> want{"preparing", "error"};
    CHECK(events.States() == want, "no recording state");
}

// The storage names a new place when it opens (a scan folder): the Recording,
// Finalizing and Idle states carry it, Preparing still the old one.
void TestLocationFromOpen()
{
    printf("the location of the opened storage reaches the states\n");
    FakeSensor sensor;
    Script(sensor);
    MemoryStorage storage;
    storage.open_location = "/out/dLidar-scan-0007";
    LocationEvents events;
    RecordSession session(sensor, storage, events, Config());
    CHECK(session.Run(StopToken()), "run failed");
    std::vector<std::string> want{"preparing memory", "recording /out/dLidar-scan-0007",
                                  "finalizing /out/dLidar-scan-0007", "idle /out/dLidar-scan-0007"};
    CHECK(events.seen == want, "states and locations");
    CHECK(session.Status().location == "/out/dLidar-scan-0007", "final status");
}

// The storage throws while writing: the capture stops, the files are still
// closed, the recording ends in Error.
void TestStorageThrows()
{
    printf("a storage that throws stops the recording\n");
    FakeSensor sensor;
    sensor.endless = true;
    MemoryStorage storage;
    storage.throw_at_append = 2;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config(100000));
    CHECK(!session.Run(StopToken()), "run reported success");
    std::vector<std::string> e = events.Events();
    CHECK(std::count(e.begin(), e.end(), "warning:ERROR: writing the recording failed: disk broke") == 1, "warning");
    CHECK(storage.chunks.size() == 2 && storage.closes == 1, "%zu chunks, %d closes", storage.chunks.size(), storage.closes);
    CHECK(events.States().back() == "error", "ends in error");
}

// The sensor throws in the middle of a recording: no std::terminate; what
// was captured is written, the files are closed, the state is Error.
void TestSensorThrows()
{
    printf("a sensor that throws ends the recording in Error\n");
    FakeSensor sensor;
    sensor.endless = true;
    sensor.on_poll = [](int n) {
        if (n == 200)
            throw std::runtime_error("socket gone");
    };
    MemoryStorage storage;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config(100000));
    CHECK(!session.Run(StopToken()), "run reported success");
    std::vector<std::string> e = events.Events();
    CHECK(std::count(e.begin(), e.end(), "warning:ERROR: the recording stopped on an internal error: socket gone") == 1, "warning");
    size_t points = 0;
    for (const SensorChunk &c : storage.chunks)
        points += c.points.size();
    CHECK(storage.chunks.size() == 5 && points == 60000 && storage.closes == 1 && sensor.stopped,
          "%zu chunks %zu points, %d closes, stopped %d", storage.chunks.size(), points, storage.closes, sensor.stopped);
    CHECK(events.States().back() == "error", "ends in error");
}

// Records Script(), then `tail` (packets without points), each taking 1 ms of
// host time, against a 100 ms watchdog. The watchdog stops the capture: what
// was captured is written, the files are closed, the state is Error.
void CheckWatchdog(const std::function<void(FakeSensor &)> &tail, std::optional<SensorHealth> health = std::nullopt)
{
    FakeSensor sensor;
    Script(sensor);
    tail(sensor);
    sensor.health = health;
    const std::string fault = health ? " The sensor reports: " + health->text : std::string();
    sensor.on_poll = [](int n) {
        if (n >= 240)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    MemoryStorage storage;
    RecordingEvents events;
    SessionConfig config = Config();
    config.sensor_silence_timeout = std::chrono::milliseconds(100);
    RecordSession session(sensor, storage, events, config);
    CHECK(!session.Run(StopToken()), "run reported success");
    std::vector<std::string> e = events.Events();
    CHECK(std::count(e.begin(), e.end(),
                     "warning:ERROR: no points from the sensor for 0.1 s (power or connection lost, or the sensor "
                     "restarted); the recording was stopped." + fault) == 1,
          "warning");
    size_t points = 0, imu = 0;
    for (const SensorChunk &c : storage.chunks)
    {
        points += c.points.size();
        imu += c.imu_data.size();
    }
    CHECK(storage.chunks.size() == 3 && points == 36000 && imu == 120 && storage.closes == 1 && sensor.stopped,
          "%zu chunks %zu points %zu imu, %d closes, stopped %d", storage.chunks.size(), points, imu, storage.closes,
          sensor.stopped);
    CHECK(sensor.Pending() > 0, "stopped by the watchdog, not by the end of the packets");
    std::vector<std::string> states = events.States();
    CHECK((states == std::vector<std::string>{"preparing", "recording", "finalizing", "error"}), "states %zu", states.size());
    std::vector<MemoryStorage::EventRow> rows = storage.EventRows();
    if (health) // the fault at the first check, then the silence naming it
    {
        CHECK(rows.size() == 2 && rows[0].warning.kind == WarningKind::SensorFault &&
                  rows[0].warning.text == "ERROR: the sensor reports a fault: " + health->text,
              "sensor_fault row first (%zu rows)", rows.size());
        if (rows.size() == 2)
            rows.erase(rows.begin());
    }
    CHECK(rows.size() == 1 && rows[0].warning.kind == WarningKind::SensorSilent && rows[0].t && *rows[0].t > 0 &&
              Level(rows[0].warning.kind) == WarningLevel::Error,
          "sensor_silent row (%zu rows)", rows.size());
}

void TestSensorSilent()
{
    printf("a sensor that goes silent ends the recording in Error\n");
    CheckWatchdog([](FakeSensor &s) {
        for (int i = 0; i < 2000; i++)
            s.AddNothing();
    });
}

void TestSensorSilentAfterFault()
{
    printf("the silence error names the sensor's own fault\n");
    CheckWatchdog(
        [](FakeSensor &s) {
            for (int i = 0; i < 2000; i++)
                s.AddNothing();
        },
        SensorHealth{true, "Mid-360S state error; fatal 0x0116 abnormal external voltage", 1});
}

void TestHealthMonitor()
{
    printf("health: one warning per new fault, read at most every interval\n");
    using namespace std::chrono;
    FakeSensor sensor;
    RecordingEvents events;
    HealthMonitor health(milliseconds(1000));
    steady_clock::time_point t0 = steady_clock::now();
    sensor.health = SensorHealth{false, "state idle; warning 0x0401 link down, recovered", 0};
    health.Check(sensor, t0, events); // a warning code only: no fault
    sensor.health = SensorHealth{true, "A", 1};
    health.Check(sensor, t0 + milliseconds(500), events); // within the interval: not read
    health.Check(sensor, t0 + milliseconds(1000), events);
    sensor.health = SensorHealth{true, "A, hotter", 1};
    health.Check(sensor, t0 + milliseconds(2000), events); // same generation
    sensor.health.reset();
    health.Check(sensor, t0 + milliseconds(3000), events);
    sensor.health = SensorHealth{false, "cleared", 1};
    health.Check(sensor, t0 + milliseconds(4000), events);
    sensor.health = SensorHealth{true, "B", 2};
    health.Check(sensor, t0 + milliseconds(5000), events);
    std::vector<std::string> e = events.Events();
    CHECK((e == std::vector<std::string>{"warning:ERROR: the sensor reports a fault: A",
                                         "warning:ERROR: the sensor reports a fault: B"}),
          "%zu warnings", e.size());
    CHECK(HealthMonitor::FaultText(sensor) == " The sensor reports: B", "fault text");
    sensor.health = SensorHealth{false, "fine", 2};
    CHECK(HealthMonitor::FaultText(sensor).empty(), "no fault, no text");
}

void TestSensorStatusPublished()
{
    printf("sensor status: published on a change the user sees, not on the temperature\n");
    using namespace std::chrono;
    FakeSensor sensor;
    RecordingEvents events;
    HealthMonitor health(milliseconds(1000));
    steady_clock::time_point t0 = steady_clock::now();
    health.Check(sensor, t0, events); // says nothing: nothing to show
    sensor.health = SensorHealth{false, "idle, core 40.00 C", 0, "idle"};
    health.Check(sensor, t0 + seconds(1), events);
    sensor.health = SensorHealth{false, "idle, core 41.00 C", 0, "idle"};
    health.Check(sensor, t0 + seconds(2), events); // the temperature only
    sensor.health = SensorHealth{false, "sampling", 0, "sampling"};
    health.Check(sensor, t0 + seconds(3), events);
    // With the core temperature as a number: a move of 1 °C from the last
    // published one counts, a smaller one does not (openspec sensor-core-temperature).
    sensor.health->core_temp_c = 40.00;
    health.Check(sensor, t0 + seconds(4), events); // a value appears: counts
    sensor.health->core_temp_c = 40.99;
    health.Check(sensor, t0 + seconds(5), events);
    sensor.health->core_temp_c = 39.01;
    health.Check(sensor, t0 + seconds(6), events);
    sensor.health->core_temp_c = 41.00;
    health.Check(sensor, t0 + seconds(7), events); // 1 °C from the published 40.00
    sensor.health.reset();
    sensor.start_failure = "the sensor sends no status.";
    health.Check(sensor, t0 + seconds(8), events);
    std::vector<std::string> s = events.Sensors();
    CHECK((s == std::vector<std::string>{"idle", "sampling", "sampling", "sampling", "-the sensor sends no status."}),
          "%zu statuses: %s", s.size(),
          s.empty() ? "" : s.back().c_str());
    CHECK(events.Events().empty(), "no warning");
}

void TestHealthMonitorWarnings()
{
    printf("health: one warning per new sensor warning; a fault wins\n");
    FakeSensor sensor;
    RecordingEvents events;
    HealthMonitor health(std::chrono::milliseconds(0));
    auto t = std::chrono::steady_clock::now();
    SensorHealth h;
    h.text = "dirty window";
    h.warning = true;
    h.warning_generation = 1;
    sensor.health = h;
    health.Check(sensor, t, events);
    health.Check(sensor, t, events); // the same warning
    h.text = "dirty window, fault";
    h.fault = true;
    h.generation = 1;
    h.warning_generation = 2; // a new warning with a new fault: only the fault
    sensor.health = h;
    health.Check(sensor, t, events);
    h.text = "dirty window, fault, hot";
    h.warning_generation = 3; // a new warning, the same fault
    sensor.health = h;
    health.Check(sensor, t, events);
    h.warning = false;
    h.warning_generation = 4; // counted up but nothing held: nothing to say
    sensor.health = h;
    health.Check(sensor, t, events);
    std::vector<std::string> e = events.Events();
    CHECK((e == std::vector<std::string>{"warning:WARNING: the sensor reports: dirty window",
                                         "warning:ERROR: the sensor reports a fault: dirty window, fault",
                                         "warning:WARNING: the sensor reports: dirty window, fault, hot"}),
          "%zu warnings", e.size());
}

void TestStartFailureReason()
{
    printf("a failed start names its cause\n");
    for (int with_fault = 0; with_fault < 2; with_fault++)
    {
        FakeSensor sensor;
        sensor.prepare_ok = false;
        sensor.start_failure = "this computer has no address 192.168.1.5 on the sensor's network: is the sensor's "
                               "Ethernet cable plugged in?";
        if (with_fault)
            sensor.health = SensorHealth{true, "state error", 1};
        MemoryStorage storage;
        RecordingEvents events;
        RecordSession session(sensor, storage, events, Config());
        CHECK(!session.Run(StopToken()), "run reported success");
        std::vector<std::string> e = events.Events();
        std::string expected = "warning:ERROR: the sensor did not start: this computer has no address 192.168.1.5 on "
                               "the sensor's network: is the sensor's Ethernet cable plugged in?" +
                               std::string(with_fault ? " The sensor reports: state error" : "");
        CHECK(std::count(e.begin(), e.end(), expected) == 1, "the reason%s", with_fault ? " and the fault" : "");
        CHECK(storage.opens == 0, "no files");
    }
    // A warning held at a failed start goes out before the failure.
    FakeSensor sensor;
    sensor.prepare_ok = false;
    SensorHealth h;
    h.text = "window dirty";
    h.warning = true;
    h.warning_generation = 1;
    sensor.health = h;
    MemoryStorage storage;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config());
    session.Run(StopToken());
    std::vector<std::string> warnings;
    for (const std::string &e : events.Events())
        if (e.rfind("warning:", 0) == 0)
            warnings.push_back(e);
    CHECK((warnings == std::vector<std::string>{"warning:WARNING: the sensor reports: window dirty",
                                                "warning:ERROR: the sensor did not start."}),
          "sensor_warning, then sensor_failed (%zu)", warnings.size());
}

void TestSensorWarningDuringRecording()
{
    printf("a sensor warning during a recording: one row with level warning\n");
    FakeSensor sensor;
    Script(sensor);
    sensor.on_poll = [&sensor](int n) {
        if (n == 100)
        {
            SensorHealth h;
            h.text = "state sampling; warning 0x0104 window dirty, point cloud less reliable: clean the window";
            h.warning = true;
            h.warning_generation = 1;
            sensor.health = h;
        }
    };
    MemoryStorage storage;
    RecordingEvents events;
    SessionConfig config = Config();
    config.health_check_interval = std::chrono::milliseconds(0);
    RecordSession session(sensor, storage, events, config);
    CHECK(session.Run(StopToken()), "run");
    std::vector<MemoryStorage::EventRow> rows = storage.EventRows();
    CHECK(rows.size() == 1 && rows[0].warning.kind == WarningKind::SensorWarning && rows[0].t && *rows[0].t > 0 &&
              rows[0].warning.text == "WARNING: the sensor reports: state sampling; warning 0x0104 window dirty, point "
                                      "cloud less reliable: clean the window" &&
              std::string(LevelName(Level(rows[0].warning.kind))) == "warning",
          "one sensor_warning row (%zu rows)", rows.size());
}

void TestSensorFaultAtStart()
{
    printf("a failed start names the sensor's fault; no files\n");
    FakeSensor sensor;
    sensor.prepare_ok = false;
    sensor.health = SensorHealth{true, "Mid-360S state error; fatal 0x0116 abnormal external voltage", 1};
    MemoryStorage storage;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config());
    CHECK(!session.Run(StopToken()), "run reported success");
    std::vector<std::string> warnings;
    for (const std::string &e : events.Events())
        if (e.rfind("warning:", 0) == 0)
            warnings.push_back(e);
    CHECK((warnings == std::vector<std::string>{
                           "warning:ERROR: the sensor reports a fault: Mid-360S state error; fatal 0x0116 abnormal external voltage",
                           "warning:ERROR: the sensor did not start. The sensor reports: Mid-360S state error; fatal 0x0116 "
                           "abnormal external voltage"}),
          "%zu warnings", warnings.size());
    CHECK(storage.opens == 0 && storage.event_logs == 0 && storage.summaries == 0, "no files");
    CHECK(events.States().back() == "error", "ends in error");
}

void TestSensorFaultDuringRecording()
{
    printf("a fault during a recording: one warning, a row and a summary; the recording goes on\n");
    auto run = [](MemoryStorage &storage, RecordingEvents &events, bool fault) {
        FakeSensor sensor;
        Script(sensor);
        if (fault)
            sensor.on_poll = [&sensor](int n) {
                if (n == 100)
                    sensor.health = SensorHealth{true, "state error; error 0x0210 scan module abnormal", 1};
                if (n == 150)
                    sensor.health = SensorHealth{true, "state error; error 0x0210 scan module abnormal, 60 C", 1};
            };
        SessionConfig config = Config();
        config.health_check_interval = std::chrono::milliseconds(0);
        RecordSession session(sensor, storage, events, config);
        return session.Run(StopToken());
    };
    MemoryStorage normal, faulty;
    RecordingEvents e1, e2;
    CHECK(run(normal, e1, false) && run(faulty, e2, true), "both runs succeed");
    std::vector<MemoryStorage::EventRow> rows = faulty.EventRows();
    CHECK(rows.size() == 1 && rows[0].warning.kind == WarningKind::SensorFault && rows[0].t && *rows[0].t > 0 &&
              rows[0].warning.text == "ERROR: the sensor reports a fault: state error; error 0x0210 scan module abnormal" &&
              std::string(LevelName(Level(rows[0].warning.kind))) == "error",
          "one sensor_fault row with t (%zu rows)", rows.size());
    CHECK(normal.EventRows().empty(), "no rows without a fault");
    CHECK(faulty.summaries == 1 && faulty.rows_at_summary == 1, "in the summary");
    CHECK(SameChunks(normal.chunks, faulty.chunks), "the recording is unchanged");
    CHECK(e2.States().back() == "idle", "ends idle");
}

void TestLensMonitor()
{
    printf("lens dirtiness warning at most every 10 s\n");
    FakeSensor sensor;
    RecordingEvents events;
    LensMonitor lens;
    sensor.dirtiness = 3.0f;
    lens.Check(sensor, 0, events);
    sensor.dirtiness = 7.5f;
    lens.Check(sensor, 1000000000LL, events); // within 10 s of the first check: skipped
    lens.Check(sensor, 10000000000LL, events);
    lens.Check(sensor, 15000000000LL, events);
    sensor.dirtiness.reset();
    lens.Check(sensor, 30000000000LL, events);
    std::vector<std::string> e = events.Events();
    CHECK(e.size() == 1 && e[0] == "warning:WARNING: lens dirty percentage = 7.5 % (threshold 5 %) - clean the sensor housing, points may be degraded.",
          "%zu warnings: %s", e.size(), e.empty() ? "" : e[0].c_str());
}
// The timing report names the sensor and, if the sensor gives it, the IMU
// position mapped through the mount (format 3); without one the key is absent.
void TestRecordingIdentity()
{
    printf("the timing report names the sensor and its IMU position\n");
    for (bool with_position : {false, true})
    {
        FakeSensor sensor;
        sensor.versions.sensor_model = "fake_sensor";
        if (with_position)
            sensor.versions.imu_position_m = std::array<float, 3>{0.011f, 0.02329f, -0.04412f};
        Script(sensor);
        MemoryStorage storage;
        RecordingEvents events;
        SessionConfig config = Config();
        config.setup.mount = AxisMap{Axis::PosZ, Axis::PosY, Axis::NegX}; // front = sensor +Z, up = sensor -X
        RecordSession session(sensor, storage, events, config);
        CHECK(session.Run(StopToken()), "run failed");
        std::string report = storage.chunks.empty() ? std::string() : storage.chunks.back().timing_report;
        const std::string head = "{\n  \"recording_format_version\": 6,\n  \"sensor_model\": \"fake_sensor\",\n";
        CHECK(report.compare(0, head.size(), head) == 0, "%s", report.substr(0, 120).c_str());
        bool has = report.find("\"imu_position_m\"") != std::string::npos;
        CHECK(has == with_position, "imu_position_m present %d, expected %d", has, with_position);
        if (with_position)
            CHECK(report.find("\"imu_position_m\": [-0.04412, 0.02329, -0.01100],\n") != std::string::npos, "%s",
                  report.substr(0, 300).c_str());
    }
}
// target_chunks 0: no length limit; the recording ends only when the stream
// does (or on a stop), with every chunk written.
void TestNoChunkLimit()
{
    printf("target_chunks 0 records until the stream ends\n");
    FakeSensor sensor;
    for (int i = 0; i < 240; i++) // 72000 points: five full chunks and a rest
    {
        int64_t t = i * 3000000LL;
        sensor.AddImu(10 + t, kS0 + t + 2000, (uint32_t)i, 9.80665f, 0.01f * i);
        sensor.AddPoints(20 + t, kS0 + t + 1000, (uint32_t)i, 300);
    }
    MemoryStorage storage;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config(0));
    CHECK(session.Run(StopToken()), "run failed");
    size_t points = 0;
    for (const SensorChunk &c : storage.chunks)
        points += c.points.size();
    CHECK(storage.chunks.size() == 6 && points == 72000 && storage.closes == 1, "%zu chunks, %zu points",
          storage.chunks.size(), points);
}
// No room left after chunk 3 of an endless recording: the capture stops,
// everything captured is written and closed, and the recording ends in Idle
// (not Error). Low space is the only thing that ends it.
void TestLowSpace()
{
    printf("low space stops the recording, which is finished normally\n");
    FakeSensor sensor;
    sensor.endless = true;
    sensor.on_poll = [](int) { std::this_thread::sleep_for(std::chrono::microseconds(50)); };
    MemoryStorage storage;
    storage.room_for = 3;
    RecordingEvents events;
    RecordSession session(sensor, storage, events, Config(0));
    CHECK(session.Run(StopToken()), "a low-space stop is not a failure");
    CHECK(storage.chunks.size() >= 3 && storage.chunks.size() < 20 && storage.closes == 1, "%zu chunks, %d closes",
          storage.chunks.size(), storage.closes);
    int warnings = 0;
    for (const std::string &e : events.Events())
        warnings += e.find("warning:WARNING: the memory is full; the recording was stopped") == 0;
    std::vector<std::string> states = events.States();
    CHECK(warnings == 1 && !states.empty() && states.back() == "idle", "%d warnings, last state %s", warnings,
          states.empty() ? "-" : states.back().c_str());
}

void TestClockFaultPreservesPartialChunk()
{
    for (bool imu_reset : {false, true})
    {
        FakeSensor sensor;
        sensor.AddPoints(1, 100000000000LL, 1, 10);
        sensor.AddImu(2, 100001000000LL, 1);
        if (imu_reset) sensor.AddImu(3, 1000000, 2);
        else sensor.AddPoints(3, 1000000, 2, 10);
        MemoryStorage storage; RecordingEvents events;
        RecordSession session(sensor, storage, events, Config());
        CHECK(!session.Run(StopToken()), "clock reset must fail session");
        CHECK(sensor.stopped && storage.closes == 1 && storage.chunks.size() == 1,
              "valid partial chunk finalized");
        if (!storage.chunks.empty())
        {
            auto &c = storage.chunks.front();
            CHECK(c.points.size() == 10 && c.imu_data.size() == 1 && !c.timing_report.empty(),
                  "only valid data and final report saved");
        }
        CHECK(events.States().back() == "error", "clock fault ends in Error");
    }
}

void TestClockFaultFlushesAutoWarmup()
{
    FakeSensor sensor;
    for (int i = 0; i < 100; i++)
    {
        int64_t dt = i * 2000000LL;
        sensor.AddPoints(1000000000 + dt, 100000000000LL + dt, i, 1);
        sensor.AddImu(1001000000 + dt, 100001000000LL + dt, i);
    }
    sensor.AddPoints(1300000000, 0, 100, 1);
    MemoryStorage storage; RecordingEvents events;
    SessionConfig config = Config(); config.timing.mode = ImuTimeline::Mode::Auto;
    RecordSession session(sensor, storage, events, config);
    CHECK(!session.Run(StopToken()), "reset during startup fails");
    CHECK(storage.chunks.size() == 1, "partial startup chunk saved");
    if (!storage.chunks.empty())
        CHECK(storage.chunks[0].points.size() == 100 && storage.chunks[0].imu_data.size() == 100,
              "pending auto-mode IMU samples flushed on fault");
}
} // namespace

// The blind-passage detector sees the written points by recording time; its
// starts and ends become warnings and log rows, and the chunks are the same
// as without it.
void TestBlindPassage()
{
    printf("blind passage: warnings, log rows, status, chunks unchanged\n");
    auto script = [](FakeSensor &s) {
        for (int i = 0; i < 100; i++) // 10 s of points, a packet every 100 ms
        {
            int64_t t = i * 100000000LL;
            s.AddImu(10 + t, kS0 + t + 2000, (uint32_t)i, 9.80665f, 0.0f);
            s.AddPoints(20 + t, kS0 + t + 1000, (uint32_t)i, 100);
        }
    };
    auto run = [&](bool detector, MemoryStorage &storage, RecordingEvents &events, DeviceStatus &status) {
        FakeSensor sensor;
        script(sensor);
        SessionConfig c = Config();
        c.passage.enabled = detector;
        c.passage.has_thresholds = true;
        c.passage.on = 10;
        c.passage.off = 20;
        c.passage.persist = 2;
        c.passage_compute = [](const PassageSettings &, int64_t w, const std::vector<PassagePoint> &p) {
            PassageReading r;
            r.window = w;
            r.points = p.size();
            r.read = true;
            r.l_min = w >= 4 ? 5 : 30; // blind from window 4 to the end
            r.l_max = 100;
            r.ratio = r.l_min / 100;
            r.axis = {0, 1, 0};
            return r;
        };
        RecordSession session(sensor, storage, events, c);
        CHECK(session.Run(StopToken()), "run (detector %d)", detector);
        status = session.Status();
    };
    MemoryStorage with, without;
    RecordingEvents ev_with, ev_without;
    DeviceStatus st_with, st_without;
    run(true, with, ev_with, st_with);
    run(false, without, ev_without, st_without);

    std::vector<PassageWindowRow> rows = with.Windows();
    CHECK(rows.size() == 10 && rows.front().reading.window == 0 && rows.back().reading.window == 9, "10 windows: %zu", rows.size());
    std::vector<PassageEvent> pe = with.PassageEvents();
    CHECK(pe.size() == 2 && pe[0].start && pe[0].t == 4 && pe[0].decided_t == 6 && !pe[1].start &&
              pe[1].note == "recording_end" && pe[1].t == 10 && pe[1].duration == 6,
          "start at 4, closed at 10");
    std::vector<std::string> all = ev_with.Events();
    auto has = [&](const std::string &prefix) {
        return std::any_of(all.begin(), all.end(), [&](const std::string &e) { return e.rfind(prefix, 0) == 0; });
    };
    CHECK(has("warning:WARNING: blind passage along (0.00, 1.00, 0.00) since 4.0 s") &&
              has("warning:blind passage ended after 6.0 s (recording_end)"),
          "warnings published");
    // The end comes before the files are finished: during finalizing, before idle.
    auto pos = [&](const std::string &prefix) {
        return std::find_if(all.begin(), all.end(), [&](const std::string &e) { return e.rfind(prefix, 0) == 0; }) - all.begin();
    };
    CHECK(pos("warning:blind passage ended") < pos("state:idle"), "end before idle");
    CHECK(st_with.passage_monitor && st_with.rec_t && *st_with.rec_t > 9.9 && *st_with.rec_t < 10.0,
          "status: monitor on, rec_t %.3f", st_with.rec_t ? *st_with.rec_t : -1.0);
    CHECK(!st_without.passage_monitor && without.Windows().empty(), "disabled: monitor off, no rows");
    // Chunks equal except the settings in the timing report.
    std::vector<SensorChunk> a = with.chunks, b = without.chunks;
    for (SensorChunk &c : a)
        c.timing_report.clear();
    for (SensorChunk &c : b)
        c.timing_report.clear();
    CHECK(SameChunks(a, b), "the detector changes no recorded byte");
    CHECK(!with.chunks.empty() && with.chunks.back().timing_report.find("\"blind_passage\": {\"enabled\": true") != std::string::npos,
          "timing report names the settings");

    // A detector that cannot start ends only the detector, not the recording.
    MemoryStorage broken;
    broken.throw_passage_log = true;
    RecordingEvents ev_broken;
    DeviceStatus st_broken;
    run(true, broken, ev_broken, st_broken);
    std::vector<std::string> be = ev_broken.Events();
    CHECK(std::find(be.begin(), be.end(), "warning:ERROR: blind passage detector stopped: no passage files") != be.end(),
          "setup failure reported");
    CHECK(!st_broken.passage_monitor && be.back() == "state:idle" && broken.Windows().empty(), "recording saved, monitor off");
    std::vector<SensorChunk> c = broken.chunks;
    for (SensorChunk &ch : c)
        ch.timing_report.clear();
    CHECK(SameChunks(c, b), "same chunks without the detector");
}

// Every warning of a recording goes into its events file (openspec
// scans-summary), in the order raised, with the recording time.
void TestEventRows()
{
    printf("events file: every warning in order, with t; failures keep their rows\n");
    {
        // A dirty lens from the first packet, then low space after 3 chunks.
        FakeSensor sensor;
        sensor.endless = true;
        sensor.dirtiness = 7.5f;
        sensor.on_poll = [](int) { std::this_thread::sleep_for(std::chrono::microseconds(50)); };
        MemoryStorage storage;
        storage.room_for = 3;
        RecordingEvents events;
        RecordSession session(sensor, storage, events, Config(0));
        CHECK(session.Run(StopToken()), "run");
        std::vector<MemoryStorage::EventRow> rows = storage.EventRows();
        std::vector<std::string> texts, warned;
        for (const auto &r : rows)
            texts.push_back("warning:" + r.warning.text);
        for (const std::string &e : events.Events())
            if (e.rfind("warning:", 0) == 0)
                warned.push_back(e);
        CHECK(!rows.empty() && texts == warned, "every warning has its row, in order (%zu rows)", rows.size());
        CHECK(!rows.empty() && rows[0].warning.kind == WarningKind::LensDirty && !rows[0].t, "lens warning before the first point: no t");
        CHECK(!rows.empty() && rows.back().warning.kind == WarningKind::StorageLowSpace && rows.back().t && *rows.back().t > 0,
              "low space with t");
        CHECK(storage.event_logs == 1, "one events file");
        CHECK(storage.summaries == 1 && storage.rows_at_summary == rows.size() && !storage.log_open_at_summary,
              "summary written once, after the last row, with the events file closed");
    }
    {
        FakeSensor sensor;
        sensor.endless = true;
        MemoryStorage storage;
        storage.throw_at_append = 2;
        RecordingEvents events;
        RecordSession session(sensor, storage, events, Config(100000));
        CHECK(!session.Run(StopToken()), "storage throws");
        std::vector<MemoryStorage::EventRow> rows = storage.EventRows();
        CHECK(rows.size() == 1 && rows[0].warning.kind == WarningKind::StorageFailed && rows[0].t, "storage_failed row");
    }
    {
        FakeSensor sensor;
        sensor.endless = true;
        sensor.on_poll = [](int n) {
            if (n == 200)
                throw std::runtime_error("socket gone");
        };
        MemoryStorage storage;
        RecordingEvents events;
        RecordSession session(sensor, storage, events, Config(100000));
        CHECK(!session.Run(StopToken()), "sensor throws");
        std::vector<MemoryStorage::EventRow> rows = storage.EventRows();
        CHECK(!rows.empty() && rows.back().warning.kind == WarningKind::RecordingFailed &&
                  rows.back().warning.text == "ERROR: the recording stopped on an internal error: socket gone",
              "the final error is the last row");
        CHECK(storage.summaries == 1 && storage.rows_at_summary == rows.size(), "summary after the final error too");
    }
    {
        FakeSensor sensor;
        sensor.endless = true;
        MemoryStorage storage;
        storage.fail_open = true;
        RecordingEvents events;
        RecordSession session(sensor, storage, events, Config(100000));
        CHECK(!session.Run(StopToken()), "open fails");
        CHECK(storage.event_logs == 0 && storage.EventRows().empty() && storage.summaries == 0,
              "no events or summary file without the recording's files");
    }
    // An events file that fails changes nothing else.
    auto run = [](MemoryStorage &storage, RecordingEvents &events) {
        FakeSensor sensor;
        Script(sensor);
        sensor.dirtiness = 7.5f;
        RecordSession session(sensor, storage, events, Config());
        return session.Run(StopToken());
    };
    MemoryStorage normal, broken_append, broken_open;
    broken_append.throw_event_append = true;
    broken_open.throw_event_log = true;
    RecordingEvents e1, e2, e3;
    CHECK(run(normal, e1) && run(broken_append, e2) && run(broken_open, e3), "all three runs succeed");
    CHECK(!normal.EventRows().empty() && broken_append.EventRows().empty() && broken_open.EventRows().empty(), "rows only in the normal run");
    CHECK(SameChunks(normal.chunks, broken_append.chunks) && SameChunks(normal.chunks, broken_open.chunks), "same chunks");
    CHECK(e1.Events() == e2.Events() && e1.Events() == e3.Events(), "same events on the channels");
}

int main()
{
    TestBlindPassage();
    TestEventRows();
    TestClockFaultPreservesPartialChunk();
    TestClockFaultFlushesAutoWarmup();
    TestFullRecording();
    TestFailingChannels();
    TestStorageOpenFails();
    TestLocationFromOpen();
    TestStorageThrows();
    TestSensorThrows();
    TestSensorSilent();
    TestSensorSilentAfterFault();
    TestHealthMonitor();
    TestSensorStatusPublished();
    TestSensorFaultAtStart();
    TestHealthMonitorWarnings();
    TestStartFailureReason();
    TestSensorWarningDuringRecording();
    TestSensorFaultDuringRecording();
    // Reset detection now stops immediately; covered by TestClockFaultPreservesPartialChunk.
    TestLensMonitor();
    TestRecordingIdentity();
    TestNoChunkLimit();
    TestLowSpace();
    return FinishTests("Record session");
}
