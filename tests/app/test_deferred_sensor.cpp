#include "app/deferred_sensor.h"
#include "application/device/scanner_controller.h"
#include "../application/fake_sensor.h"
#include "../application/memory_storage.h"
#include "../application/recording_events.h"
#include "../check.h"

#include <atomic>
#include <chrono>
#include <thread>
#include <stdexcept>

using namespace dlidar;
using namespace dlidar::test;

int main()
{
    int opens = 0;
    DeferredSensor sensor([&](std::string &why) -> std::unique_ptr<LidarSensor> {
        ++opens;
        if (opens == 1)
        {
            why = "no network address";
            return nullptr; // network address absent at first recording start
        }
        auto s = std::make_unique<FakeSensor>();
        s->prepare_ok = opens != 2; // SDK opens, but the sensor is absent
        if (opens == 2)
        {
            s->health = SensorHealth{true, "state error", 1}; // its own report
            s->start_failure = "no packet for 10 s";
        }
        s->with_diagnostics = true;
        s->AddPoints(1000000000, 1000000000, 1, 10);
        return s;
    });
    CHECK(opens == 0, "constructing the service must not open hardware");
    MemoryStorage storage;
    RecordingEvents events;
    SessionConfig config;
    ScannerController controller(sensor, storage, events, config);
    CHECK(controller.Status().state == DeviceState::Idle, "service starts idle without sensor");
    for (int attempt = 1; attempt <= 4; ++attempt)
    {
        CHECK(controller.StartRecording(), "retry must be accepted after failure");
        controller.WaitIdle();
        CHECK(opens == attempt, "each recording must open a fresh connection");
        CHECK(controller.Status().state == (attempt <= 2 ? DeviceState::Error : DeviceState::Idle),
              "failed starts must leave the service available for retry");
        if (attempt <= 2)
            CHECK(storage.chunks.empty(), "failed starts must not create recordings");
        else
        {
            CHECK(controller.Status().points == 10, "retry must deliver points");
            CHECK(!storage.chunks.empty() && !storage.chunks.back().packet_state_rows.empty(),
                  "final diagnostics must survive sensor Stop");
        }
        // The failed sensor is gone, its health report stays until the next start.
        CHECK(attempt == 2 ? sensor.Health() && sensor.Health()->text == "state error" : !sensor.Health(),
              "health after attempt %d", attempt);
        CHECK(sensor.StartFailure() == (attempt == 1 ? "no network address" : attempt == 2 ? "no packet for 10 s" : ""),
              "start failure after attempt %d: %s", attempt, sensor.StartFailure().c_str());
    }

    std::atomic<bool> stopped{true};
    int cancelled_opens = 0;
    DeferredSensor cancelled([&](std::string &) -> std::unique_ptr<LidarSensor> { ++cancelled_opens; return nullptr; });
    CHECK(cancelled.Prepare(StopToken(&stopped)), "cancelled start must complete without opening hardware");
    cancelled.Stop();
    CHECK(cancelled_opens == 0, "cancelled start touched hardware");

    int throw_opens = 0;
    DeferredSensor throwing([&](std::string &) -> std::unique_ptr<LidarSensor> {
        ++throw_opens;
        auto s = std::make_unique<FakeSensor>();
        if (throw_opens == 1)
            s->on_prepare = [] { throw std::runtime_error("disconnected"); };
        return s;
    });
    MemoryStorage other_storage;
    RecordingEvents other_events;
    ScannerController other(throwing, other_storage, other_events, config);
    other.StartRecording();
    other.WaitIdle();
    CHECK(other.Status().state == DeviceState::Error, "exception should become recording error");
    other.StartRecording();
    other.WaitIdle();
    CHECK(other.Status().state == DeviceState::Idle && throw_opens == 2, "exception must allow a fresh retry");
    // Watch (openspec scanner-recovery): a connection between recordings.
    {
        using namespace std::chrono;
        int watch_opens = 0;
        FakeSensor *open_sensor = nullptr;
        DeferredSensor unwatched([&](std::string &) -> std::unique_ptr<LidarSensor> { ++watch_opens; return nullptr; });
        unwatched.Watch();
        CHECK(watch_opens == 0, "without watch, Watch() opens nothing");

        bool fail = true;
        DeferredSensor watched(
            [&](std::string &why) -> std::unique_ptr<LidarSensor> {
                ++watch_opens;
                if (fail)
                {
                    why = "this computer has no address on the sensor's network.";
                    return nullptr;
                }
                auto s = std::make_unique<FakeSensor>();
                s->health = SensorHealth{false, "idle", 0, "idle"};
                open_sensor = s.get();
                return s;
            },
            true);
        steady_clock::time_point t0 = steady_clock::now();
        watched.WatchAt(t0);
        CHECK(watch_opens == 1 && watched.StartFailure() == "this computer has no address on the sensor's network.",
              "first watch opens; its failure is the cause");
        watched.WatchAt(t0 + seconds(1));
        CHECK(watch_opens == 1, "no retry before kRetry");
        fail = false;
        watched.WatchAt(t0 + DeferredSensor::kRetry);
        CHECK(watch_opens == 2 && open_sensor && open_sensor->watches == 1, "retried; Watch() passed on");
        CHECK(watched.Health() && watched.Health()->state == "idle", "the connection's health");
        watched.WatchAt(t0 + DeferredSensor::kRetry + seconds(1));
        CHECK(watched.StartFailure().empty() && open_sensor->watches == 2, "reporting: no cause");
        // The status stops (cable out): dropped after kSilent, with the cause.
        open_sensor->health.reset();
        steady_clock::time_point t1 = t0 + DeferredSensor::kRetry + seconds(1);
        watched.WatchAt(t1 + seconds(2));
        CHECK(watch_opens == 2 && watched.StartFailure().empty(), "silent for less than kSilent: kept");
        watched.WatchAt(t1 + DeferredSensor::kSilent + seconds(1));
        CHECK(!watched.Health() && watched.StartFailure().find("sends no status") != std::string::npos,
              "silent: dropped, cause %s", watched.StartFailure().c_str());
        watched.WatchAt(t1 + DeferredSensor::kSilent + seconds(2));
        CHECK(watch_opens == 2, "reopened only after kRetry");
        watched.WatchAt(t1 + DeferredSensor::kSilent + seconds(1) + DeferredSensor::kRetry);
        CHECK(watch_opens == 3 && watched.Health(), "reopened");

        // A sensor that never reports health (the L2) is kept, never reopened.
        int l2_opens = 0;
        DeferredSensor quiet([&](std::string &) -> std::unique_ptr<LidarSensor> { ++l2_opens; return std::make_unique<FakeSensor>(); },
                             true);
        quiet.WatchAt(t0);
        quiet.WatchAt(t0 + minutes(5));
        CHECK(l2_opens == 1 && quiet.StartFailure().empty(), "no health: one connection, no cause");
    }

    // The controller watches between recordings and publishes a change.
    {
        FakeSensor idle_sensor;
        idle_sensor.health = SensorHealth{false, "idle", 0, "idle"};
        MemoryStorage s3;
        RecordingEvents e3;
        ScannerController watching(idle_sensor, s3, e3, config);
        for (int i = 0; i < 40 && e3.Sensors().empty(); i++)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        CHECK(idle_sensor.watches >= 1 && (e3.Sensors() == std::vector<std::string>{"idle"}),
              "idle: watched once a second, the state published (%d watches)", idle_sensor.watches.load());
    }
    return FinishTests("deferred_sensor");
}
