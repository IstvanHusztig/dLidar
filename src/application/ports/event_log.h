#pragma once

#include "application/ports/device_events.h"

#include <optional>

namespace dlidar
{
    // The warnings and errors of one recording (eventsNNNN.tsv, openspec
    // scans-summary): every warning raised while the recording's files exist,
    // in the order raised, from any of the recording's threads. `t` is the
    // recording time when it was raised (none: before the first point); a
    // blind passage's row uses its own times. Each row is written whole; a row
    // that cannot be written is lost, never an error of the recording.
    class EventLog
    {
    public:
        virtual ~EventLog() = default;
        virtual void Append(const DeviceWarning &warning, std::optional<double> t) = 0;
    };
}
