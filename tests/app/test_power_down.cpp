// PowerDown (the phone's system.shutdown) with a real ScannerController,
// FakeSensor and MemoryStorage and a fake power-off: it returns at once, a
// running recording is saved before the power-off, the power-off waits the
// minimum delay, a second request is refused while one is under way, and a
// refused power-off accepts a new request.
#include "app/power_down.h"
#include "../application/fake_sensor.h"
#include "../application/memory_storage.h"
#include "../application/recording_events.h"
#include "../check.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <thread>

using namespace dlidar;
using namespace dlidar::test;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace
{
SessionConfig Config()
{
	SessionConfig c;
	c.timing.mode = ImuTimeline::Mode::Sensor;
	c.timing.log = false;
	c.timing.host.log = false;
	return c;
}

// Calls `done` until it is true (at most 5 s); each call counts once.
template <class F> bool WaitFor(F done)
{
	for (int i = 0; i < 500; i++)
	{
		if (done())
			return true;
		std::this_thread::sleep_for(10ms);
	}
	return false;
}

void TestIdle()
{
	printf("idle: returns at once, powers off after the delay, once\n");
	FakeSensor sensor;
	MemoryStorage storage;
	RecordingEvents events;
	ScannerController controller(sensor, storage, events, Config());
	std::atomic<int> power_offs{0};
	std::atomic<long long> after_ms{-1};
	auto t0 = Clock::now();
	PowerDown power(controller, [&] {
		after_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
		power_offs++;
		return true;
	}, 300ms);
	CHECK(power.RequestShutdown(), "accepted");
	auto returned = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
	CHECK(returned < 100, "returned after %lld ms", (long long)returned);
	CHECK(!power.RequestShutdown(), "a second request while one is under way");
	CHECK(WaitFor([&] { return power_offs > 0; }), "powered off");
	CHECK(after_ms >= 300, "powered off after %lld ms, before the delay", after_ms.load());
	std::this_thread::sleep_for(50ms);
	CHECK(power_offs == 1, "%d power-offs", power_offs.load());
}

void TestDuringRecording()
{
	printf("a running recording is saved before the power-off\n");
	FakeSensor sensor;
	sensor.endless = true;
	sensor.on_poll = [](int) { std::this_thread::sleep_for(std::chrono::microseconds(100)); };
	MemoryStorage storage;
	RecordingEvents events;
	ScannerController controller(sensor, storage, events, Config());
	std::atomic<int> closes_at_power_off{-1};
	std::atomic<int> state_at_power_off{-1};
	PowerDown power(controller, [&] {
		closes_at_power_off = storage.closes;
		state_at_power_off = (int)controller.Status().state;
		return true;
	}, 50ms);
	controller.StartRecording();
	CHECK(WaitFor([&] { return controller.Status().state == DeviceState::Recording; }), "recording");
	std::this_thread::sleep_for(100ms);
	CHECK(power.RequestShutdown(), "accepted during a recording");
	CHECK(WaitFor([&] { return closes_at_power_off >= 0; }), "powered off");
	CHECK(closes_at_power_off == 1 && state_at_power_off == (int)DeviceState::Idle,
		  "saved first: %d closes, state %d", closes_at_power_off.load(), state_at_power_off.load());
	std::vector<std::string> s = events.States();
	CHECK(std::find(s.begin(), s.end(), "finalizing") != s.end() && s.back() == "idle", "state events of the saving");
}

void TestRefused()
{
	printf("a refused power-off keeps running and accepts a new request\n");
	FakeSensor sensor;
	MemoryStorage storage;
	RecordingEvents events;
	ScannerController controller(sensor, storage, events, Config());
	std::atomic<int> attempts{0};
	PowerDown power(controller, [&] { attempts++; return false; }, 10ms);
	CHECK(power.RequestShutdown(), "first");
	CHECK(WaitFor([&] { return attempts == 1; }), "first attempt");
	CHECK(WaitFor([&] { return power.RequestShutdown(); }), "accepted again after the refusal");
	CHECK(WaitFor([&] { return attempts == 2; }), "second attempt");
	CHECK(controller.StartRecording(), "the controller still takes commands");
	controller.StopRecording();
	controller.WaitIdle();
}
} // namespace

int main()
{
	TestIdle();
	TestDuringRecording();
	TestRefused();
	return FinishTests("Power down");
}
