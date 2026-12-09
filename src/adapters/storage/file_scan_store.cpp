#include "adapters/storage/file_scan_store.h"

#include "adapters/storage/recording_files.h"
#include "adapters/storage/scan_summary_reader.h"
#include "adapters/storage/summary_file.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <sys/stat.h>

namespace fs = std::filesystem;

namespace dlidar
{
    namespace
    {
        std::string WithoutTrailingSlash(std::string s)
        {
            while (s.size() > 1 && s.back() == '/')
                s.pop_back();
            return s;
        }

        std::string Cursor(int64_t modified, const std::string &name) { return std::to_string(modified) + "/" + name; }

        bool ParseCursor(const std::string &c, int64_t &modified, std::string &name)
        {
            size_t slash = c.find('/');
            if (slash == std::string::npos || slash == 0 || slash > 19)
                return false;
            int64_t m = 0;
            for (size_t i = 0; i < slash; i++)
            {
                if (c[i] < '0' || c[i] > '9')
                    return false;
                m = m * 10 + (c[i] - '0');
            }
            modified = m;
            name = c.substr(slash + 1);
            return true;
        }

        // The regular files under `dir`, symlinks not followed.
        uint64_t Bytes(const fs::path &dir)
        {
            uint64_t total = 0;
            std::error_code ec;
            for (fs::recursive_directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
            {
                struct stat st;
                if (lstat(it->path().c_str(), &st) == 0 && S_ISREG(st.st_mode))
                    total += (uint64_t)st.st_size;
            }
            return total;
        }

        // `dir/name` is a directory itself (not a symlink to one).
        bool IsFolder(const std::string &path)
        {
            struct stat st;
            return lstat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
        }
    }

    FileScanStore::FileScanStore(std::string dir) : dir_(WithoutTrailingSlash(std::move(dir))) {}

    bool FileScanStore::List(const ScanQuery &query, ScanPage &page, std::string &error)
    {
        page = ScanPage();
        int64_t after_modified = 0;
        std::string after_name;
        if (query.before && !ParseCursor(*query.before, after_modified, after_name))
        {
            error = "\"before\" is not a cursor from scans.list";
            return false;
        }

        std::vector<ScanEntry> all;
        std::error_code ec;
        for (const auto &e : fs::directory_iterator(dir_, ec))
        {
            std::string name = e.path().filename().string();
            struct stat st;
            if (name.empty() || name[0] == '.' || lstat(e.path().c_str(), &st) != 0 || !S_ISDIR(st.st_mode))
                continue;
            ScanEntry s;
            s.name = name;
            s.modified = (int64_t)st.st_mtime;
            all.push_back(std::move(s));
        }
        auto newer = [](const ScanEntry &a, const ScanEntry &b) {
            return a.modified != b.modified ? a.modified > b.modified : a.name < b.name;
        };
        std::sort(all.begin(), all.end(), newer);

        size_t first = 0;
        if (query.before)
        {
            ScanEntry cut;
            cut.modified = after_modified;
            cut.name = after_name;
            first = (size_t)(std::upper_bound(all.begin(), all.end(), cut, newer) - all.begin());
        }
        size_t limit = (size_t)std::max(1, query.limit);
        for (size_t i = first; i < all.size() && page.scans.size() < limit; i++)
        {
            ScanEntry s = all[i];
            s.bytes = Bytes(fs::path(dir_) / s.name);
            s.cursor = Cursor(s.modified, s.name);
            page.scans.push_back(std::move(s));
        }
        if (first + page.scans.size() < all.size())
            page.more = page.scans.back().cursor;
        return true;
    }

    ScanResult FileScanStore::Rename(const std::string &name, const std::string &new_name, std::string &error)
    {
        std::string from = dir_ + "/" + name, to = dir_ + "/" + new_name;
        if (!IsFolder(from))
            return ScanResult::NotFound;
        if (renameat2(AT_FDCWD, from.c_str(), AT_FDCWD, to.c_str(), RENAME_NOREPLACE) == 0)
            return ScanResult::Ok;
        if (errno == EEXIST)
            return ScanResult::Exists;
        if (errno == ENOENT)
            return ScanResult::NotFound;
        error = std::string("cannot rename ") + name + ": " + strerror(errno);
        return ScanResult::Failed;
    }

    ScanResult FileScanStore::Delete(const std::string &name, std::string &error)
    {
        std::string path = dir_ + "/" + name;
        if (!IsFolder(path))
            return ScanResult::NotFound;
        std::error_code ec;
        fs::remove_all(path, ec);
        if (!ec)
            return ScanResult::Ok;
        error = "cannot delete " + name + ": " + ec.message();
        return ScanResult::Failed;
    }

    ScanResult FileScanStore::Summary(const std::string &name, ScanSummary &summary, std::string &error)
    {
        (void)error;
        const std::string path = dir_ + "/" + name;
        if (!IsFolder(path))
            return ScanResult::NotFound;
        summary = ScanSummary();
        // The summary file of the newest recording; older scans have none.
        const std::string file = NewestRecordingFile(path, kSummaryPrefix, kSummarySuffix);
        const std::string timing = NewestRecordingFile(path, kTimingPrefix, kTimingSuffix);
        const std::string events = NewestRecordingFile(path, kPassageEventsPrefix, kPassageSuffix);
        auto index = [](const std::string &p, const char *prefix, const char *suffix) {
            return p.empty() ? 0 : ParseSessionIndex(p.substr(p.find_last_of('/') + 1), prefix, suffix);
        };
        const int newest = std::max(index(timing, kTimingPrefix, kTimingSuffix), index(events, kPassageEventsPrefix, kPassageSuffix));
        if (file.empty() || index(file, kSummaryPrefix, kSummarySuffix) < newest || !ReadSummaryFile(file, summary))
        {
            summary = ScanSummary();
            if (!timing.empty())
                summary.summary = ReadTimingSummary(timing);
            if (!events.empty() && !ReadScanEvents(events, summary.events, summary.events_recorded))
                summary.events.clear();
        }
        // Renamed or deleted while it was read.
        if (!IsFolder(path))
            return ScanResult::NotFound;
        return ScanResult::Ok;
    }

    std::optional<std::string> FileScanStore::FolderName(const std::string &location) const
    {
        std::string loc = WithoutTrailingSlash(location);
        if (loc.size() <= dir_.size() + 1 || loc.compare(0, dir_.size(), dir_) != 0 || loc[dir_.size()] != '/')
            return std::nullopt;
        std::string name = loc.substr(dir_.size() + 1);
        if (name.find('/') != std::string::npos)
            return std::nullopt;
        return name;
    }
}
