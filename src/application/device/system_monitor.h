#pragma once

#include "application/ports/device_events.h"
#include "application/ports/system_sensors.h"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

namespace dlidar
{
    // Whether `now` differs from the health last published in a way the
    // user would see (openspec system-health): the first reading, a value
    // appearing or going, the temperature moving by `temp_step_c` or more
    // from the published one, another fan duty, or the fan stopping or
    // turning again (`fan_stopped`). The rpm alone never counts (it wobbles
    // at a steady duty).
    inline bool SystemHealthChanged(const std::optional<SystemHealth> &published, const SystemHealth &now,
                                    double temp_step_c)
    {
        if (!published)
            return true;
        const SystemHealth &p = *published;
        if (p.cpu_temp_c.has_value() != now.cpu_temp_c.has_value() ||
            p.fan_percent.has_value() != now.fan_percent.has_value() ||
            p.fan_rpm.has_value() != now.fan_rpm.has_value() || p.fan_stopped != now.fan_stopped)
            return true;
        if (now.cpu_temp_c && std::fabs(*now.cpu_temp_c - *p.cpu_temp_c) >= temp_step_c - 1e-9)
            return true;
        return now.fan_percent != p.fan_percent;
    }

    // Reads the computer's temperature and fan every `period` on its own
    // thread and publishes DeviceEvents::OnSystem on each change the user
    // would see (SystemHealthChanged). Never touches a recording: it only
    // publishes into the hub, whose async channels never block it.
    class SystemMonitor
    {
    public:
        struct Options
        {
            std::chrono::milliseconds period{5000};
            double temp_step_c = 1.0;
        };

        SystemMonitor(SystemSensors &sensors, DeviceEvents &events) : SystemMonitor(sensors, events, Options{}) {}
        SystemMonitor(SystemSensors &sensors, DeviceEvents &events, Options options)
            : sensors_(sensors), events_(events), options_(options)
        {
        }
        SystemMonitor(const SystemMonitor &) = delete;
        SystemMonitor &operator=(const SystemMonitor &) = delete;
        ~SystemMonitor() { Stop(); }

        // Checks at once, then every period.
        void Start()
        {
            if (thread_.joinable())
                return;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stop_ = false;
            }
            thread_ = std::thread([this] { Loop(); });
        }

        void Stop()
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stop_ = true;
            }
            cv_.notify_all();
            if (thread_.joinable())
                thread_.join();
        }

        // One reading, published if it changed (the thread's step; tests).
        void Check()
        {
            SystemHealth now = sensors_.Read();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                // Driven but at 0 rpm: stopped only after two readings in a
                // row, so a fan spinning up is never reported as stopped.
                std::optional<bool> stalled;
                if (now.fan_percent && now.fan_rpm)
                    stalled = *now.fan_percent > 0 && *now.fan_rpm == 0;
                now.fan_stopped =
                    stalled ? std::optional<bool>(*stalled && last_stalled_.value_or(false)) : std::nullopt;
                last_stalled_ = stalled;
                if (!SystemHealthChanged(published_, now, options_.temp_step_c))
                    return;
                published_ = now;
            }
            events_.OnSystem(now);
        }

        // The health last published, if any.
        std::optional<SystemHealth> Published() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return published_;
        }

    private:
        SystemSensors &sensors_;
        DeviceEvents &events_;
        Options options_;
        mutable std::mutex mutex_;
        std::condition_variable cv_;
        bool stop_ = false;
        std::optional<SystemHealth> published_;
        std::optional<bool> last_stalled_; // the previous reading: driven at 0 rpm
        std::thread thread_;

        void Loop()
        {
            for (;;)
            {
                try
                {
                    Check();
                }
                catch (...)
                {
                    // A failed reading is skipped; the next one may work.
                }
                std::unique_lock<std::mutex> lock(mutex_);
                if (cv_.wait_for(lock, options_.period, [this] { return stop_; }))
                    return;
            }
        }
    };
}
