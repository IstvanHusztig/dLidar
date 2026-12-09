#pragma once

#include "application/ports/event_log.h"
#include "application/ports/passage_log.h"
#include "domain/recording/sensor_chunk.h"

#include <memory>
#include <string>

namespace dlidar
{
    // Where recordings go (docs/architecture.md). One recording at a time:
    // Open, Append the chunks in order, Close. Open is called on the
    // recording's thread before the capture's writer thread starts, Append
    // and Close on that writer thread.
    class RecordingStorage
    {
    public:
        virtual ~RecordingStorage() = default;

        // Starts a new recording (the next free session). False if it cannot.
        virtual bool Open() = 0;
        virtual void Append(const SensorChunk &chunk) = 0;
        // Finishes the recording (for files: packages the LAZ). False if that
        // failed; the data is then kept for RecoverLeftovers.
        virtual bool Close() = 0;

        // After each Append, on the same thread: false (with the reason in
        // `why`) when the recording must stop to leave room for finishing it,
        // such as a nearly full disk. The recording is then stopped and
        // closed normally.
        virtual bool HasRoom(std::string &why)
        {
            (void)why;
            return true;
        }

        // After a successful Open, on the recording's thread: the blind-passage
        // windows of this recording (passageNNNN.tsv), used by the detector's
        // thread until it is destroyed. None: not kept.
        virtual std::unique_ptr<PassageLog> OpenPassageLog() { return nullptr; }

        // After a successful Open, on the recording's thread: the warnings of
        // this recording (eventsNNNN.tsv), used by every thread of the
        // recording until it is destroyed (after the final warning). None: not kept.
        virtual std::unique_ptr<EventLog> OpenEventLog() { return nullptr; }

        // After the recording's last warning (its event log is closed), on the
        // recording's thread: the scan's summary file (openspec scans-summary).
        // Only after a successful Open; also when the recording failed.
        virtual void WriteSummary() {}

        // Finishes recordings left unfinished by a crash, kill or power loss.
        // With move_aside each goes into its own subfolder, out of the way of
        // new recordings. False if something was found and failed.
        virtual bool RecoverLeftovers(bool move_aside) = 0;

        // For messages: where the recordings are; after Open, where the
        // current (later: the last) recording is. Read on the recording's
        // thread after Open, and before the first recording.
        virtual std::string Location() const = 0;
    };
}
