#pragma once

#include "application/ports/device_events.h"
#include "application/ports/event_log.h"

#include <atomic>
#include <cmath>
#include <limits>
#include <optional>

namespace dlidar
{
    // The events of one recording (openspec scans-summary): forwards every
    // event to the device's channels unchanged and, while an EventLog is
    // attached, first writes each warning into it with the current recording
    // time. Used from every thread of the recording; Attach and Detach only
    // while no other of its threads runs. A log that throws loses that row,
    // nothing else.
    class RecordedEvents : public DeviceEvents
    {
    public:
        explicit RecordedEvents(DeviceEvents &out) : out_(out) {}

        void Attach(EventLog *log) { log_.store(log); }
        void Detach() { log_.store(nullptr); }

        // The newest point's time (capture thread); none before the first point.
        void SetTime(double t) { t_.store(t); }
        void ResetTime() { t_.store(std::numeric_limits<double>::quiet_NaN()); }
        std::optional<double> Time() const
        {
            const double t = t_.load();
            return std::isnan(t) ? std::nullopt : std::optional<double>(t);
        }

        void OnState(const DeviceStatus &status) override { out_.OnState(status); }
        void OnWarning(const DeviceWarning &warning) override
        {
            if (EventLog *log = log_.load())
            {
                try
                {
                    log->Append(warning, Time());
                }
                catch (...)
                {
                }
            }
            out_.OnWarning(warning);
        }
        void OnProgress(const DeviceStatus &status) override { out_.OnProgress(status); }
        void OnSummary(const RecordingSummary &summary) override { out_.OnSummary(summary); }
        void OnSensor(const SensorStatus &status) override { out_.OnSensor(status); }
        void OnSystem(const SystemHealth &health) override { out_.OnSystem(health); }

    private:
        DeviceEvents &out_;
        std::atomic<EventLog *> log_{nullptr};
        std::atomic<double> t_{std::numeric_limits<double>::quiet_NaN()};
    };
}
