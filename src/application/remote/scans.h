#pragma once

#include "application/ports/device_control.h"
#include "application/ports/scan_store.h"

#include <optional>
#include <string>

namespace dlidar
{
    // The recordings for a remote client (openspec phone-scans): list,
    // rename and delete on a ScanStore, with the rules: names that stay in
    // the output directory, and the scan being recorded or saved is not
    // touched (busy). Thread-safe as far as the store is.
    class Scans
    {
    public:
        static const int kDefaultLimit = 20;
        static const int kMaxLimit = 50;
        static const size_t kMaxNewName = 64;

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

        // What a new name may be: 1 to 64 letters, digits, spaces, '.', '_'
        // and '-', not starting with '.' or a space, not ending with a space.
        static bool ValidNewName(const std::string &name)
        {
            if (name.empty() || name.size() > kMaxNewName || name[0] == '.' || name[0] == ' ' || name.back() == ' ')
                return false;
            for (char c : name)
                if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == ' ' ||
                      c == '.' || c == '_' || c == '-'))
                    return false;
            return true;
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
                return error = "\"new_name\" must be 1 to 64 letters, digits, spaces, '.', '_' or '-', not starting with '.' or a space, not ending with a space",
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
