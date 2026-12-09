#pragma once

#include "application/ports/device_control.h"
#include "application/ports/scan_store.h"

#include <cstdint>
#include <optional>
#include <string>

namespace dlidar
{
    // The recordings for a remote client (openspec phone-scans,
    // scans-summary): list, rename, delete and summarize on a ScanStore, with the rules: names that stay in
    // the output directory, and the scan being recorded or saved is not
    // touched (busy). Thread-safe as far as the store is.
    class Scans
    {
    public:
        static const int kDefaultLimit = 20;
        static const int kMaxLimit = 50;
        static const size_t kMaxNewNameBytes = 255; // the file system's limit for one name

        enum class Outcome
        {
            Ok,
            NotFound,
            Exists,
            BadName,
            Busy,
            Failed,
        };

        Scans(DeviceControl &control, ScanStore &store) : control_(control), store_(store) {}

        // A folder name that stays in the output directory.
        static bool ValidName(const std::string &name)
        {
            return !name.empty() && name.size() <= 255 && name[0] != '.' && name.find('/') == std::string::npos &&
                   name.find('\0') == std::string::npos;
        }

        // What a new name may be: anything Linux allows in a folder name
        // except control characters and a leading '.' (it would be hidden
        // from scans.list): 1 to 255 bytes of valid UTF-8, no '/', no
        // U+0000..U+001F or U+007F..U+009F, not starting with '.'.
        static bool ValidNewName(const std::string &name)
        {
            if (name.empty() || name.size() > kMaxNewNameBytes || name[0] == '.')
                return false;
            size_t i = 0;
            while (i < name.size())
            {
                uint32_t cp = 0;
                size_t len = DecodeUtf8(name, i, cp);
                if (len == 0 || cp == '/' || cp < 0x20 || (cp >= 0x7f && cp <= 0x9f))
                    return false;
                i += len;
            }
            return true;
        }

        // The UTF-8 sequence at `i`: its length and code point, or 0 if it is
        // not valid UTF-8 (overlong forms, surrogates and values past U+10FFFF
        // are not).
        static size_t DecodeUtf8(const std::string &s, size_t i, uint32_t &cp)
        {
            unsigned char c = (unsigned char)s[i];
            size_t len = c < 0x80 ? 1 : (c >> 5) == 0x6 ? 2 : (c >> 4) == 0xe ? 3 : (c >> 3) == 0x1e ? 4 : 0;
            if (len == 0 || i + len > s.size())
                return 0;
            cp = len == 1 ? c : len == 2 ? (c & 0x1fu) : len == 3 ? (c & 0x0fu) : (c & 0x07u);
            for (size_t k = 1; k < len; k++)
            {
                unsigned char d = (unsigned char)s[i + k];
                if ((d & 0xc0) != 0x80)
                    return 0;
                cp = (cp << 6) | (d & 0x3fu);
            }
            static const uint32_t kMin[5] = {0, 0, 0x80, 0x800, 0x10000};
            if (cp < kMin[len] || cp > 0x10ffff || (cp >= 0xd800 && cp <= 0xdfff))
                return 0;
            return len;
        }

        // The folder of the recording being recorded or saved, if any. In
        // Preparing its folder does not exist yet.
        std::optional<std::string> Active() const
        {
            DeviceStatus s = control_.Status();
            if (s.state != DeviceState::Recording && s.state != DeviceState::Finalizing)
                return std::nullopt;
            return store_.FolderName(s.location);
        }

        bool List(const ScanQuery &query, ScanPage &page, std::optional<std::string> &active, std::string &error)
        {
            active = Active();
            return store_.List(query, page, error);
        }

        Outcome Rename(const std::string &name, const std::string &new_name, std::string &error)
        {
            if (!ValidName(name))
                return error = "\"name\" is not a folder name", Outcome::BadName;
            if (!ValidNewName(new_name))
                return error = "\"new_name\" must be 1 to 255 bytes of UTF-8 without '/' or control characters, not starting with '.'",
                       Outcome::BadName;
            if (Active() == name)
                return error = name + " is being recorded", Outcome::Busy;
            return Map(store_.Rename(name, new_name, error));
        }

        Outcome Delete(const std::string &name, std::string &error)
        {
            if (!ValidName(name))
                return error = "\"name\" is not a folder name", Outcome::BadName;
            if (Active() == name)
                return error = name + " is being recorded", Outcome::Busy;
            return Map(store_.Delete(name, error));
        }

        // What a scan keeps about its recording (openspec scans-summary).
        Outcome Summary(const std::string &name, ScanSummary &summary, std::string &error)
        {
            if (!ValidName(name))
                return error = "\"name\" is not a folder name", Outcome::BadName;
            if (Active() == name)
                return error = name + " is being recorded", Outcome::Busy;
            return Map(store_.Summary(name, summary, error));
        }

    private:
        DeviceControl &control_;
        ScanStore &store_;

        static Outcome Map(ScanResult r)
        {
            switch (r)
            {
            case ScanResult::Ok:
                return Outcome::Ok;
            case ScanResult::NotFound:
                return Outcome::NotFound;
            case ScanResult::Exists:
                return Outcome::Exists;
            case ScanResult::Failed:
                break;
            }
            return Outcome::Failed;
        }
    };
}
