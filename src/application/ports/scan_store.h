#pragma once

#include "application/ports/device_events.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace dlidar
{
    // One recording folder in the output directory (openspec phone-scans).
    struct ScanEntry
    {
        std::string name;    // the folder's name
        int64_t modified = 0; // Unix seconds, the folder's modification time
        uint64_t bytes = 0;  // the files in it
        std::string cursor;  // where this entry is; a page cut here continues from it
    };

    struct ScanQuery
    {
        std::optional<std::string> before; // a page's `more`; none: from the newest
        int limit = 20;
    };

    struct ScanPage
    {
        std::vector<ScanEntry> scans; // newest first
        std::optional<std::string> more; // the next page's `before`; none: the last page
    };

    // A scan's recording summary, as its timing file keeps it: the fields
    // status.get's `summary` has (openspec scans-summary).
    struct ScanRecordingSummary
    {
        std::string imu_mode; // imu_time_source: sensor, host_aligned, ... or undecided
        std::string decision;
        uint64_t imu_in = 0, imu_out = 0, lost_samples = 0;
    };

    // One warning or error of a scan, in the order raised. A blind passage is
    // one event: its start, with its end's duration and note.
    struct ScanEvent
    {
        std::optional<double> t; // s, recording time when raised; none: before the first point
        WarningKind kind = WarningKind::LensDirty;
        std::string text;
        std::optional<PassageEvent> passage; // a blind passage's start
        std::optional<double> duration;      // its end's; none: no end recorded
        std::string note;                    // its end's note
    };

    struct ScanSummary
    {
        std::optional<ScanRecordingSummary> summary; // none: no readable timing file
        std::vector<ScanEvent> events;
        bool events_recorded = false; // every warning kept (format 6 and later)
    };

    enum class ScanResult
    {
        Ok,
        NotFound, // no such folder
        Exists,   // the new name is taken
        Failed,   // the file system refused (the message says why)
    };

    // The recording folders in the output directory: what the phone may list,
    // rename and delete. Names given to it are checked by Scans first (no
    // '/', no leading '.'). FileScanStore implements it.
    class ScanStore
    {
    public:
        virtual ~ScanStore() = default;

        // False (with the reason) for a cursor it did not make.
        virtual bool List(const ScanQuery &query, ScanPage &page, std::string &error) = 0;
        virtual ScanResult Rename(const std::string &name, const std::string &new_name, std::string &error) = 0;
        virtual ScanResult Delete(const std::string &name, std::string &error) = 0;
        // What the folder keeps about its recording.
        virtual ScanResult Summary(const std::string &name, ScanSummary &summary, std::string &error) = 0;
        // The folder name of `location` if it is a folder directly in the
        // output directory, else none.
        virtual std::optional<std::string> FolderName(const std::string &location) const = 0;
    };
}
