#pragma once

// Saving any recording, then powering the Pi down: the push button's long
// press (on its own thread) and the phone's system.shutdown (PowerDown, in
// the background) do the same (openspec phone-shutdown).
#include "application/device/scanner_controller.h"
#include "application/ports/power_control.h"

#include <chrono>
#include <functional>
#include <iostream>
#include <mutex>
#include <thread>
#include <utility>

// Stops any recording, waits until it is saved, waits until `not_before`,
// then calls `power_off`; a refusal prints the warning and returns false.
inline bool SaveAndPowerOff(dlidar::ScannerController &controller, const std::function<bool()> &power_off,
							std::chrono::steady_clock::time_point not_before = {})
{
	controller.StopRecording();
	controller.WaitIdle();
	std::this_thread::sleep_until(not_before);
	if (power_off())
		return true;
	std::cerr << "WARNING: the power-down was refused; install systemd/50-dlidar-poweroff.rules "
				 "(docs/manual.html, \"Running as a service\"). dLidar keeps running."
			  << std::endl;
	return false;
}

// PowerControl for the phone: SaveAndPowerOff on its own thread, so the
// phone loop never waits; the power-off comes `min_delay` after the request
// at the earliest, so the answer leaves first. One at a time; after a
// refused power-off a new request is accepted again.
class PowerDown : public dlidar::PowerControl
{
public:
	static constexpr std::chrono::milliseconds kMinDelay{2000};

	PowerDown(dlidar::ScannerController &controller, std::function<bool()> power_off,
			  std::chrono::milliseconds min_delay = kMinDelay)
		: controller_(controller), power_off_(std::move(power_off)), min_delay_(min_delay)
	{
	}
	PowerDown(const PowerDown &) = delete;
	PowerDown &operator=(const PowerDown &) = delete;

	// Waits for a shutdown under way (it takes the lock at its end).
	~PowerDown()
	{
		std::thread t;
		{
			std::lock_guard<std::mutex> lock(mutex_);
			t = std::move(thread_);
		}
		if (t.joinable())
			t.join();
	}

	bool RequestShutdown() override
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (busy_)
			return false;
		if (thread_.joinable())
			thread_.join(); // a finished, refused one
		busy_ = true;
		auto not_before = std::chrono::steady_clock::now() + min_delay_;
		thread_ = std::thread([this, not_before] {
			SaveAndPowerOff(controller_, power_off_, not_before);
			std::lock_guard<std::mutex> lock(mutex_);
			busy_ = false; // after a refusal; after a power-off the process ends anyway
		});
		return true;
	}

private:
	dlidar::ScannerController &controller_;
	std::function<bool()> power_off_;
	std::chrono::milliseconds min_delay_;
	std::mutex mutex_;
	std::thread thread_;
	bool busy_ = false;
};
