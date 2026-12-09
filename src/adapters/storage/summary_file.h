#pragma once

#include "application/ports/scan_store.h"

#include <string>

namespace dlidar
{
    // summaryNNNN.json (recording format 6, openspec scans-summary): a scan's
    // summary and its warnings and errors, in the shape of the scans.summary
    // answer, derived from its timingNNNN.json and eventsNNNN.tsv. Its own
    // small JSON code: nlohmann/json stays the phone adapter's.

    // The summary of recording `index` in `dir`, from its timing and events files.
    ScanSummary BuildScanSummary(const std::string &dir, int index);

    // Writes `summary` to `path` whole: a temporary file, fsync, rename.
    bool WriteSummaryFile(const std::string &path, const ScanSummary &summary, std::string &error);

    // Reads a file WriteSummaryFile wrote. False if it cannot be read or is
    // not one (the caller then falls back to the timing and events files).
    bool ReadSummaryFile(const std::string &path, ScanSummary &summary);

    // BuildScanSummary, then WriteSummaryFile to summaryNNNN.json; warns on failure.
    bool WriteRecordingSummary(const std::string &dir, int index);
}
