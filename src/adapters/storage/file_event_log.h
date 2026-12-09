#pragma once

#include "adapters/storage/append_file.h"
#include "adapters/storage/recording_files.h"
#include "application/ports/event_log.h"

#include <cstdio>
#include <string>
#include <unistd.h>

namespace dlidar
{
    // The warnings and errors of a recording (eventsNNNN.tsv, format 6,
    // docs/recording-format.md; openspec scans-summary). A blind passage's
    // start and end keep their format 5 columns; every other warning has its
    // kind's name and `t`, the passage columns empty. `level` and `text` are
    // appended to every row. Created with its header when the recording's
    // files open.
    class FileEventLog : public EventLog
    {
    public:
        // Format 5: the blind passages only.
        static constexpr const char *kHeaderV5 =
            "kind\tt\tdecided_t\tsince\taxis_x\taxis_y\taxis_z\treading\tvalue\tl_min\tratio\tduration\tnote\n";
        static constexpr const char *kHeader =
            "kind\tt\tdecided_t\tsince\taxis_x\taxis_y\taxis_z\treading\tvalue\tl_min\tratio\tduration\tnote\tlevel\ttext\n";
        static const size_t kMaxTextBytes = 1024;

        FileEventLog(const std::string &dir, int index)
            : fd_(CreateAppendFile(JoinPath(dir, PassageEventsName(index)), kHeader, "warnings"))
        {
        }
        ~FileEventLog() override
        {
            if (fd_ >= 0)
                close(fd_);
        }
        FileEventLog(const FileEventLog &) = delete;
        FileEventLog &operator=(const FileEventLog &) = delete;

        void Append(const DeviceWarning &w, std::optional<double> t) override { WriteWholeRow(fd_, Row(w, t)); }

        static std::string Row(const DeviceWarning &w, std::optional<double> t)
        {
            std::string row;
            if (w.passage)
                row = PassageColumns(*w.passage);
            else
            {
                row = WarningKindName(w.kind);
                row += '\t';
                if (t)
                {
                    char b[32];
                    snprintf(b, sizeof b, "%.6f", *t);
                    row += b;
                }
                row += std::string(11, '\t'); // decided_t .. note
            }
            row += '\t';
            row += LevelName(Level(w.kind));
            row += '\t';
            row += CleanText(w.text);
            row += '\n';
            return row;
        }

        // The 13 format 5 columns of a start or end, without the line end.
        static std::string PassageColumns(const PassageEvent &e)
        {
            char buf[512];
            int n = snprintf(buf, sizeof buf, "%s\t%.6f\t%.6f\t%.6f\t%.9f\t%.9f\t%.9f\t%s\t%.9g\t%.9g\t%.9g\t",
                             e.start ? "start" : "end", e.t, e.decided_t, e.since, e.axis[0], e.axis[1], e.axis[2],
                             e.reading.c_str(), e.value, e.l_min, e.ratio);
            if (!e.start)
                n += snprintf(buf + n, sizeof buf - n, "%.6f", e.duration);
            snprintf(buf + n, sizeof buf - n, "\t%s", e.note.c_str());
            return buf;
        }

        // One field: tabs and line breaks become spaces, at most
        // kMaxTextBytes, never cut inside a UTF-8 sequence.
        static std::string CleanText(const std::string &text)
        {
            std::string s = text;
            for (char &c : s)
                if (c == '\t' || c == '\n' || c == '\r')
                    c = ' ';
            if (s.size() > kMaxTextBytes)
            {
                size_t n = kMaxTextBytes;
                while (n > 0 && ((unsigned char)s[n] & 0xc0) == 0x80)
                    n--;
                s.resize(n);
            }
            return s;
        }

    private:
        int fd_ = -1;
    };
}
