// SystemMonitor (openspec system-health) with a fake reading: the first
// reading is published, then only changes the user would see (1 °C, another
// fan duty, a value appearing or going), never the rpm alone; the thread
// checks at once and stops promptly.
#include "application/device/system_monitor.h"
#include "../check.h"

#include <atomic>
#include <mutex>
#include <vector>

using namespace dlidar;

namespace
{
struct FakeSensors : SystemSensors
{
    std::mutex mutex;
    SystemHealth now;
    std::atomic<int> reads{0};
    SystemHealth Read() override
    {
        reads++;
        std::lock_guard<std::mutex> lock(mutex);
        return now;
    }
    void Set(SystemHealth h)
    {
        std::lock_guard<std::mutex> lock(mutex);
        now = h;
    }
};

struct Published : DeviceEvents
{
    std::mutex mutex;
    std::vector<SystemHealth> seen;
    void OnState(const DeviceStatus &) override {}
    void OnSystem(const SystemHealth &h) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        seen.push_back(h);
    }
    size_t Count()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return seen.size();
    }
};

SystemHealth Health(std::optional<double> t, std::optional<int> pct, std::optional<int> rpm)
{
    SystemHealth h;
    h.cpu_temp_c = t;
    h.fan_percent = pct;
    h.fan_rpm = rpm;
    return h;
}

void TestChanges()
{
    printf("changes: first, 1 °C, fan duty, values appearing or going; not the rpm alone\n");
    FakeSensors sensors;
    Published events;
    SystemMonitor monitor(sensors, events);

    sensors.Set(Health(47.9, 29, 3180));
    monitor.Check();
    CHECK(events.Count() == 1, "the first reading is published");
    sensors.Set(Health(48.8, 29, 3302));
    monitor.Check();
    CHECK(events.Count() == 1, "0.9 °C and the rpm alone: nothing");
    sensors.Set(Health(48.9, 29, 3180));
    monitor.Check();
    CHECK(events.Count() == 2, "1.0 °C from the published 47.9");
    CHECK(monitor.Published() && *monitor.Published()->cpu_temp_c == 48.9, "the published one is now 48.9");
    sensors.Set(Health(48.0, 29, 3180));
    monitor.Check();
    CHECK(events.Count() == 2, "0.9 °C down: nothing");
    sensors.Set(Health(47.9, 29, 3180));
    monitor.Check();
    CHECK(events.Count() == 3, "1.0 °C down");
    sensors.Set(Health(47.9, 49, 4500));
    monitor.Check();
    CHECK(events.Count() == 4, "another fan duty");
    sensors.Set(Health(47.9, 49, std::nullopt));
    monitor.Check();
    CHECK(events.Count() == 5, "the rpm went");
    sensors.Set(Health(std::nullopt, 49, std::nullopt));
    monitor.Check();
    CHECK(events.Count() == 6, "the temperature went");
    monitor.Check();
    CHECK(events.Count() == 6, "the same again: nothing");
    CHECK(!events.seen.back().cpu_temp_c && events.seen.back().fan_percent == 49, "the last one published");

    CHECK(SystemHealthChanged(std::nullopt, SystemHealth{}, 1.0), "the first, even empty");
    CHECK(!SystemHealthChanged(SystemHealth{}, SystemHealth{}, 1.0), "empty twice");
}

void TestFanStopped()
{
    printf("fan_stopped: driven at 0 rpm for two readings; a spin-up reading does not count\n");
    FakeSensors sensors;
    Published events;
    SystemMonitor monitor(sensors, events);

    sensors.Set(Health(50.0, 0, 0));
    monitor.Check();
    CHECK(events.Count() == 1 && events.seen.back().fan_stopped == false, "off at 0 %%: not stopped");
    sensors.Set(Health(50.0, 29, 0)); // the duty steps up, the tach still reads 0 (spin-up)
    monitor.Check();
    CHECK(events.Count() == 2 && events.seen.back().fan_stopped == false, "spin-up reading: not stopped yet");
    sensors.Set(Health(50.2, 29, 3100));
    monitor.Check();
    CHECK(events.Count() == 2, "turning: nothing new");
    sensors.Set(Health(50.3, 29, 0)); // stuck at a steady duty and temperature
    monitor.Check();
    CHECK(events.Count() == 2, "one reading at 0 rpm: nothing yet");
    monitor.Check();
    CHECK(events.Count() == 3 && events.seen.back().fan_stopped == true, "two readings at 0 rpm: stopped");
    monitor.Check();
    CHECK(events.Count() == 3, "still stopped: nothing new");
    sensors.Set(Health(50.3, 29, 3000));
    monitor.Check();
    CHECK(events.Count() == 4 && events.seen.back().fan_stopped == false, "turning again: at once");
    sensors.Set(Health(50.3, 29, std::nullopt));
    monitor.Check();
    CHECK(events.Count() == 5 && !events.seen.back().fan_stopped, "no rpm: unknown");
}

void TestThread()
{
    printf("thread: checks at once and every period, stops promptly\n");
    FakeSensors sensors;
    Published events;
    sensors.Set(Health(50.0, 0, 0));
    SystemMonitor::Options o;
    o.period = std::chrono::milliseconds(20);
    SystemMonitor monitor(sensors, events, o);
    monitor.Start();
    for (int i = 0; i < 200 && sensors.reads < 3; i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK(sensors.reads >= 3, "read every period (%d)", sensors.reads.load());
    CHECK(events.Count() == 1, "one change only");
    sensors.Set(Health(60.0, 100, 7000));
    for (int i = 0; i < 200 && events.Count() < 2; i++)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    CHECK(events.Count() == 2, "the change published");
    auto t0 = std::chrono::steady_clock::now();
    monitor.Stop();
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(500), "stops promptly");
    int reads = sensors.reads;
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    CHECK(sensors.reads == reads, "no reading after Stop");

    // A long period: Stop does not wait for it.
    SystemMonitor slow(sensors, events);
    slow.Start();
    t0 = std::chrono::steady_clock::now();
    slow.Stop();
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(500), "stops within the 5 s period");
}
} // namespace

int main()
{
    TestChanges();
    TestFanStopped();
    TestThread();
    return FinishTests("system_monitor");
}
