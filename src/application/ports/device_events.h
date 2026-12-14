#pragma once

#include "application/ports/lidar_sensor.h"
#include "application/ports/system_sensors.h"
#include "domain/passage/passage_tracker.h"
#include "domain/timing/time_alignment.h"

#include <optional>
#include <stdint.h>
#include <string>

namespace dlidar
{
    // What the scanning device is doing (docs/architecture.md, device-control spec).
    enum class DeviceState
    {
        Idle,
        Preparing,  // sensor start-up before a recording
        Recording,
        Finalizing, // sensor stopped, files being finished
        Error
    };

    inline const char *StateName(DeviceState s)
    {
        switch (s)
        {
        case DeviceState::Idle: return "idle";
        case DeviceState::Preparing: return "preparing";
        case DeviceState::Recording: return "recording";
        case DeviceState::Finalizing: return "finalizing";
        case DeviceState::Error: return "error";
        }
        return "?";
    }

    struct DeviceStatus
    {
        DeviceState state = DeviceState::Idle;
        int chunks = 0;        // of the current / last recording
        uint64_t points = 0;
        std::string location;  // where the recordings go
        bool last_ok = true;   // the last recording was written completely
        std::optional<double> rec_t; // s, recording time of the newest point written (none: no points yet)
        bool passage_monitor = false; // blind passages can be reported (detector on, thresholds set, not failed)
    };

    enum class WarningKind
    {
        LensDirty,
        StorageFailed,
        StorageSlow,     // chunks pile up in memory
        StorageLowSpace, // the disk is nearly full; the recording was stopped and is saved
        SensorFailed,
        SensorSilent,    // no points during the recording; it was stopped
        RecordingFailed, // an internal error ended the recording
        BlindPassage,    // a blind passage started (`passage` set)
        BlindPassageEnd, // a blind passage ended (`passage` set)
        BlindPassageFailed, // the detector stopped on an error (log only; the recording goes on)
        SensorFault,        // the sensor reports a fault of its own (openspec livox-diagnostics)
        SensorWarning       // the sensor reports a warning of its own (openspec livox-diagnostics)
    };

    // A kind's stable name: the phone protocol's `kind` and the events file's
    // (eventsNNNN.tsv) kind column.
    inline const char *WarningKindName(WarningKind kind)
    {
        switch (kind)
        {
        case WarningKind::LensDirty: return "lens_dirty";
        case WarningKind::StorageFailed: return "storage_failed";
        case WarningKind::StorageSlow: return "storage_slow";
        case WarningKind::StorageLowSpace: return "storage_low_space";
        case WarningKind::SensorFailed: return "sensor_failed";
        case WarningKind::SensorSilent: return "sensor_silent";
        case WarningKind::RecordingFailed: return "recording_failed";
        case WarningKind::BlindPassage: return "blind_passage";
        case WarningKind::BlindPassageEnd: return "blind_passage_end";
        case WarningKind::BlindPassageFailed: return "blind_passage_failed";
        case WarningKind::SensorFault: return "sensor_fault";
        case WarningKind::SensorWarning: return "sensor_warning";
        }
        return "unknown";
    }

    // The kind with that name, if any.
    inline std::optional<WarningKind> WarningKindFromName(const std::string &name)
    {
        for (int i = 0; i <= (int)WarningKind::SensorWarning; i++)
            if (name == WarningKindName((WarningKind)i))
                return (WarningKind)i;
        return std::nullopt;
    }

    // How serious a kind is (openspec scans-summary): errors end or damage a
    // recording or a part of it, warnings do not.
    enum class WarningLevel
    {
        Warning,
        Error
    };

    inline WarningLevel Level(WarningKind kind)
    {
        switch (kind)
        {
        case WarningKind::StorageFailed:
        case WarningKind::SensorFailed:
        case WarningKind::SensorSilent:
        case WarningKind::RecordingFailed:
        case WarningKind::BlindPassageFailed:
        case WarningKind::SensorFault:
            return WarningLevel::Error;
        case WarningKind::LensDirty:
        case WarningKind::StorageSlow:
        case WarningKind::StorageLowSpace:
        case WarningKind::BlindPassage:
        case WarningKind::BlindPassageEnd:
        case WarningKind::SensorWarning:
            break;
        }
        return WarningLevel::Warning;
    }

    inline const char *LevelName(WarningLevel level) { return level == WarningLevel::Error ? "error" : "warning"; }

    // Kinds that must reach every phone: never dropped from an event queue.
    inline bool KeepWarning(WarningKind k)
    {
        return k == WarningKind::BlindPassage || k == WarningKind::BlindPassageEnd || k == WarningKind::SensorFault;
    }

    struct DeviceWarning
    {
        WarningKind kind;
        std::string text; // complete, human-readable message
        std::optional<PassageEvent> passage{}; // BlindPassage / BlindPassageEnd
    };

    // End of a recording: how its IMU times were made.
    struct RecordingSummary
    {
        ImuTimeline::Mode mode = ImuTimeline::Mode::Auto;
        std::string decision;
        ImuTimeline::Stats stats;
        ImuTimeline::Clocks clocks;
    };

    // The sensor as the user should see it (openspec scanner-recovery):
    // connected (it reports its health) or not, and why not.
    struct SensorStatus
    {
        bool connected = false;
        std::string cause;                  // not connected: why, if known
        std::optional<SensorHealth> health; // connected: its report
    };

    // Output channel of the device (console, a phone over Bluetooth). Called
    // from the recording's threads (capture and writer), for OnSensor also
    // from the controller's worker between recordings, and for OnSystem from
    // SystemMonitor's thread; see EventHub for isolation.
    class DeviceEvents
    {
    public:
        virtual ~DeviceEvents() = default;
        virtual void OnState(const DeviceStatus &status) = 0;
        virtual void OnWarning(const DeviceWarning &) {}
        virtual void OnProgress(const DeviceStatus &) {} // once per written chunk
        virtual void OnSummary(const RecordingSummary &) {}
        virtual void OnSensor(const SensorStatus &) {}   // each change of the sensor's state
        virtual void OnSystem(const SystemHealth &) {}   // each change of the computer's temperature or fan
    };
}
