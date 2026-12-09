#pragma once

#include "application/ports/device_events.h"
#include "application/ports/lidar_sensor.h"

#include <chrono>
#include <optional>
#include <string>

namespace dlidar
{
    // The sensor's own fault reports during a recording (openspec
    // livox-diagnostics): reads LidarSensor::Health() at most every `interval`
    // of host time (the first time right away) and raises one SensorFault
    // warning per new fault (a generation not seen before, with `fault` set).
    // Never stops the recording; the silence watchdog does that.
    class HealthMonitor
    {
    public:
        explicit HealthMonitor(std::chrono::milliseconds interval = std::chrono::milliseconds(1000)) : interval_(interval) {}

        void Check(LidarSensor &sensor, std::chrono::steady_clock::time_point now, DeviceEvents &events)
        {
            if (checked_ && now - last_ < interval_)
                return;
            checked_ = true;
            last_ = now;
            Report(sensor.Health(), events);
        }

        // Raises the warning for `health` if it is a fault this monitor has not
        // reported yet.
        void Report(const std::optional<SensorHealth> &health, DeviceEvents &events)
        {
            if (!health || !health->fault || (reported_ && health->generation == generation_))
                return;
            reported_ = true;
            generation_ = health->generation;
            events.OnWarning({WarningKind::SensorFault, "ERROR: the sensor reports a fault: " + health->text});
        }

        // " The sensor reports: <text>" when the sensor reports a fault, else
        // empty: the end of a start or silence error.
        static std::string FaultText(LidarSensor &sensor)
        {
            std::optional<SensorHealth> h = sensor.Health();
            if (!h || !h->fault)
                return std::string();
            return " The sensor reports: " + h->text;
        }

    private:
        std::chrono::milliseconds interval_;
        bool checked_ = false;
        std::chrono::steady_clock::time_point last_{};
        bool reported_ = false;
        uint64_t generation_ = 0;
    };
}
