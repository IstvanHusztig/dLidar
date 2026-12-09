#include "app/deferred_sensor.h"
#include "application/device/scanner_controller.h"
#include "../application/fake_sensor.h"
#include "../application/memory_storage.h"
#include "../application/recording_events.h"
#include "../check.h"

#include <atomic>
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
    return FinishTests("deferred_sensor");
}
