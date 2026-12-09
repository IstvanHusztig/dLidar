#pragma once

#include "application/ports/scan_store.h"

#include <optional>
#include <string>
#include <vector>

namespace dlidar
{
    // Reading what a scan folder keeps about its recording (openspec
    // scans-summary), for FileScanStore::Summary.

    // The summary keys of a timingNNNN.json, as ImuTimeline::Report() writes
    // them (one top-level "key": value per line, strings escaped for '"' and
    // '\'). None if the file cannot be read or a key is missing.
    std::optional<ScanRecordingSummary> ReadTimingSummary(const std::string &path);

    // The events of an eventsNNNN.tsv in file order, a blind passage's start
    // and end joined into one event. Format 6 (level and text columns) sets
    // `recorded`; format 5 (blind passages only) gets the detector's text for
    // each start. False if the file cannot be read or has an unknown header.
    bool ReadScanEvents(const std::string &path, std::vector<ScanEvent> &events, bool &recorded);

    // The highest-numbered file `<prefix>NNNN<suffix>` in `dir`; empty if none.
    std::string NewestRecordingFile(const std::string &dir, const char *prefix, const char *suffix);
}
