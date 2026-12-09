#include "adapters/storage/scan_summary_reader.h"

#include "adapters/storage/file_event_log.h"
#include "adapters/storage/recording_files.h"

#include <cstdlib>
#include <dirent.h>
#include <fstream>
#include <map>
#include <sstream>

namespace dlidar
{
    namespace
    {
        // The top-level scalar values of a timing file: key -> raw value
        // (strings unescaped, without their quotes).
        std::map<std::string, std::string> TopLevelValues(std::istream &in)
        {
            std::map<std::string, std::string> values;
            std::string line;
            while (std::getline(in, line))
            {
                // Top-level keys are indented by exactly two spaces.
                if (line.size() < 4 || line.compare(0, 3, "  \"") != 0)
                    continue;
                size_t key_end = line.find('"', 3);
                if (key_end == std::string::npos || line.compare(key_end, 3, "\": ") != 0)
                    continue;
                std::string key = line.substr(3, key_end - 3);
                std::string rest = line.substr(key_end + 3);
                if (!rest.empty() && rest.back() == ',')
                    rest.pop_back();
                if (rest.size() >= 2 && rest.front() == '"' && rest.back() == '"')
                {
                    std::string v;
                    for (size_t i = 1; i + 1 < rest.size(); i++)
                    {
                        if (rest[i] == '\\' && i + 2 < rest.size())
                            i++;
                        v += rest[i];
                    }
                    values[key] = v;
                }
                else
                    values[key] = rest;
            }
            return values;
        }

        bool ParseCount(const std::string &s, uint64_t &out)
        {
            if (s.empty())
                return false;
            char *end = nullptr;
            unsigned long long v = strtoull(s.c_str(), &end, 10);
            if (*end != '\0' || s[0] == '-')
                return false;
            out = v;
            return true;
        }

        bool ParseDouble(const std::string &s, double &out)
        {
            if (s.empty())
                return false;
            char *end = nullptr;
            out = strtod(s.c_str(), &end);
            return *end == '\0';
        }

        std::vector<std::string> Split(const std::string &line)
        {
            std::vector<std::string> cols;
            size_t start = 0;
            while (true)
            {
                size_t tab = line.find('\t', start);
                cols.push_back(line.substr(start, tab == std::string::npos ? std::string::npos : tab - start));
                if (tab == std::string::npos)
                    return cols;
                start = tab + 1;
            }
        }

        // A start or end row's passage columns (format 5 layout).
        bool ParsePassage(const std::vector<std::string> &c, PassageEvent &e)
        {
            e.start = c[0] == "start";
            e.reading = c[7];
            e.note = c[12];
            return ParseDouble(c[1], e.t) && ParseDouble(c[2], e.decided_t) && ParseDouble(c[3], e.since) &&
                   ParseDouble(c[4], e.axis[0]) && ParseDouble(c[5], e.axis[1]) && ParseDouble(c[6], e.axis[2]) &&
                   ParseDouble(c[8], e.value) && ParseDouble(c[9], e.l_min) && ParseDouble(c[10], e.ratio) &&
                   (e.start || ParseDouble(c[11], e.duration));
        }
    }

    std::optional<ScanRecordingSummary> ReadTimingSummary(const std::string &path)
    {
        std::ifstream in(path);
        if (!in.is_open())
            return std::nullopt;
        std::map<std::string, std::string> v = TopLevelValues(in);
        ScanRecordingSummary s;
        auto text = [&](const char *key, std::string &out) {
            auto it = v.find(key);
            if (it == v.end())
                return false;
            out = it->second;
            return true;
        };
        auto count = [&](const char *key, uint64_t &out) {
            auto it = v.find(key);
            return it != v.end() && ParseCount(it->second, out);
        };
        if (!text("imu_time_source", s.imu_mode) || !text("decision", s.decision) || !count("imu_samples_in", s.imu_in) ||
            !count("imu_samples_out", s.imu_out) || !count("lost_samples", s.lost_samples))
            return std::nullopt;
        return s;
    }

    bool ReadScanEvents(const std::string &path, std::vector<ScanEvent> &events, bool &recorded)
    {
        events.clear();
        recorded = false;
        std::ifstream in(path);
        if (!in.is_open())
            return false;
        std::string header;
        if (!std::getline(in, header))
            return false;
        header += '\n';
        if (header == FileEventLog::kHeader)
            recorded = true;
        else if (header != FileEventLog::kHeaderV5)
            return false;
        const size_t columns = recorded ? 15 : 13;
        std::optional<size_t> open; // the blind passage still without its end
        std::string line;
        while (std::getline(in, line))
        {
            if (in.eof())
                break; // a last row without its line end was cut by a kill
            std::vector<std::string> c = Split(line);
            if (c.size() != columns)
                continue;
            if (c[0] == "start" || c[0] == "end")
            {
                PassageEvent e;
                if (!ParsePassage(c, e))
                    continue;
                if (e.start)
                {
                    ScanEvent ev;
                    ev.t = e.t;
                    ev.kind = WarningKind::BlindPassage;
                    ev.text = recorded ? c[14] : PassageEventText(e);
                    ev.passage = e;
                    open = events.size();
                    events.push_back(ev);
                }
                else if (open)
                {
                    events[*open].duration = e.duration;
                    events[*open].note = e.note;
                    open.reset();
                }
                continue;
            }
            std::optional<WarningKind> kind = WarningKindFromName(c[0]);
            if (!recorded || !kind)
                continue;
            ScanEvent ev;
            double t = 0;
            if (ParseDouble(c[1], t))
                ev.t = t;
            ev.kind = *kind;
            ev.text = c[14];
            events.push_back(ev);
        }
        return true;
    }

    std::string NewestRecordingFile(const std::string &dir, const char *prefix, const char *suffix)
    {
        std::string best;
        int highest = 0;
        DIR *d = opendir(dir.c_str());
        if (!d)
            return best;
        while (struct dirent *e = readdir(d))
        {
            int index = ParseSessionIndex(e->d_name, prefix, suffix);
            if (index > highest)
            {
                highest = index;
                best = JoinPath(dir, e->d_name);
            }
        }
        closedir(d);
        return best;
    }
}
