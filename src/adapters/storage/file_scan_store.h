#pragma once

#include "application/ports/scan_store.h"

#include <string>

namespace dlidar
{
    // ScanStore on the output directory (openspec phone-scans): every
    // directory directly in it whose name does not start with '.', no
    // symlinks, no files; newest first (the folder's mtime, then the name).
    // The cursor is "<mtime>/<name>" of an entry; a page continues strictly
    // after it. Rename never replaces (RENAME_NOREPLACE); delete removes the
    // folder with everything in it.
    class FileScanStore : public ScanStore
    {
    public:
        explicit FileScanStore(std::string dir);

        bool List(const ScanQuery &query, ScanPage &page, std::string &error) override;
        ScanResult Rename(const std::string &name, const std::string &new_name, std::string &error) override;
        ScanResult Delete(const std::string &name, std::string &error) override;
        // The highest-numbered timingNNNN.json and eventsNNNN.tsv in the
        // folder; the timing file read for its five summary keys only.
        ScanResult Summary(const std::string &name, ScanSummary &summary, std::string &error) override;
        std::optional<std::string> FolderName(const std::string &location) const override;

    private:
        std::string dir_; // without a trailing '/'
    };
}
