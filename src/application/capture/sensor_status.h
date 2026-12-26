#pragma once

#include "application/ports/device_events.h"
#include "application/ports/lidar_sensor.h"

#include <cmath>
#include <optional>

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
}
