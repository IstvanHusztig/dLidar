#pragma once

#include "application/ports/device_events.h"
#include "application/ports/lidar_sensor.h"

#include <chrono>
#include <cmath>
#include <optional>
#include <string>

namespace dlidar
{
    // The sensor as the user should see it now: connected when it reports its
    // health, else why not (openspec scanner-recovery). `known` is false when
    // the sensor says nothing at all (no health, no cause): nothing to show.
    inline SensorStatus SensorStatusOf(LidarSensor &sensor, bool *known = nullptr)
    {
        SensorStatus s;
        s.health = sensor.Health();
        s.connected = s.health.has_value();
        if (!s.connected)
            s.cause = sensor.StartFailure();
        if (known)
            *known = s.connected || !s.cause.empty();
        return s;
    }

    // Whether the user would see a change: connection, cause, state, fault or
    // warning, a new fault or warning, or the core temperature (core_temp_c)
    // appearing, going or moving 1 °C from `b` (the last published status);
    // never the temperature in the text alone.
    inline bool SameSensorStatus(const SensorStatus &a, const SensorStatus &b)
    {
        if (a.connected != b.connected || a.cause != b.cause || a.health.has_value() != b.health.has_value())
            return false;
        if (!a.health)
            return true;
        const SensorHealth &x = *a.health, &y = *b.health;
        // The core temperature counts once it moved 1 °C from the one compared
        // with (the last published one), like the system health.
        if (x.core_temp_c.has_value() != y.core_temp_c.has_value() ||
            (x.core_temp_c && std::fabs(*x.core_temp_c - *y.core_temp_c) >= 1.0 - 1e-9))
            return false;
        return x.state == y.state && x.fault == y.fault && x.warning == y.warning && x.generation == y.generation &&
               x.warning_generation == y.warning_generation;
    }

    // The rule for publishing the sensor's status, during recordings
    // (HealthMonitor) and between them (ScannerController): something to show,
    // and a visible change from the last published one. Not thread-safe.
    class SensorStatusChange
    {
    public:
        // `known` as SensorStatusOf gives it.
        bool ShouldPublish(const SensorStatus &s, bool known) const
        {
            return known && (!published_ || !SameSensorStatus(s, *published_));
        }
        void Published(const SensorStatus &s) { published_ = s; }

    private:
        std::optional<SensorStatus> published_;
    };

    // The sensor's own fault reports during a recording (openspec
    // livox-diagnostics): reads LidarSensor::Health() at most every `interval`
    // of host time (the first time right away) and raises one SensorFault
    // warning per new fault (a generation not seen before, with `fault` set)
    // and one SensorWarning per new warning (`warning_generation`, with
    // `warning` set) unless it raises SensorFault for the same reading (whose
    // text holds every code). Never stops the recording; the silence watchdog
    // does that.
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
            bool known = false;
            SensorStatus status = SensorStatusOf(sensor, &known);
            if (status_change_.ShouldPublish(status, known))
            {
                status_change_.Published(status);
                events.OnSensor(status);
            }
            Report(status.health, events);
        }

        // Raises the warning for `health` if it is a fault or a warning this
        // monitor has not reported yet.
        void Report(const std::optional<SensorHealth> &health, DeviceEvents &events)
        {
            if (!health)
                return;
            bool new_warning = health->warning && (!warned_ || health->warning_generation != warning_generation_);
            if (new_warning)
            {
                warned_ = true;
                warning_generation_ = health->warning_generation;
            }
            if (health->fault && (!reported_ || health->generation != generation_))
            {
                reported_ = true;
                generation_ = health->generation;
                events.OnWarning({WarningKind::SensorFault, "ERROR: the sensor reports a fault: " + health->text});
            }
            else if (new_warning)
                events.OnWarning({WarningKind::SensorWarning, "WARNING: the sensor reports: " + health->text});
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
        bool warned_ = false;
        uint64_t warning_generation_ = 0;
        SensorStatusChange status_change_;
    };
}
