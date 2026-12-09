#pragma once

#include "adapters/storage/recording_files.h"
#include "application/ports/passage_log.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <fcntl.h>
#include <unistd.h>

namespace dlidar
{
    // The blind-passage files of a recording (format 5, docs/recording-format.md):
    // eventsNNNN.tsv (starts and ends) and passageNNNN.tsv (one row per window).
    // Both get their header when created, also with the detector disabled.
    // Every row is one write() of the whole row, so a kill leaves whole rows.
    class FilePassageLog : public PassageLog
    {
    public:
        static constexpr const char *kEventsHeader =
            "kind\tt\tdecided_t\tsince\taxis_x\taxis_y\taxis_z\treading\tvalue\tl_min\tratio\tduration\tnote\n";
        static constexpr const char *kWindowsHeader = "window\tt\tpoints\tin_range\tvoxels\tpieces\tstatus\tl_min\tl_mid\tl_max\t"
                                                      "ratio\taxis_x\taxis_y\taxis_z\tblind\tms\n";

        FilePassageLog(const std::string &dir, int index)
            : events_(Create(JoinPath(dir, PassageEventsName(index)), kEventsHeader)),
              windows_(Create(JoinPath(dir, PassageWindowsName(index)), kWindowsHeader))
        {
        }
        ~FilePassageLog() override
        {
            if (events_ >= 0)
                close(events_);
            if (windows_ >= 0)
                close(windows_);
        }
        FilePassageLog(const FilePassageLog &) = delete;
        FilePassageLog &operator=(const FilePassageLog &) = delete;

        void AppendWindow(const PassageWindowRow &row) override { Write(windows_, WindowRow(row)); }
        void AppendEvent(const PassageEvent &e) override { Write(events_, EventRow(e)); }

        static std::string WindowRow(const PassageWindowRow &row)
        {
            const PassageReading &r = row.reading;
            char buf[512];
            int n = snprintf(buf, sizeof buf, "%lld\t%.6f\t%zu\t", (long long)r.window, (double)r.window, r.points);
            if (row.dropped)
                n += snprintf(buf + n, sizeof buf - n, "\t\t\tdropped\t\t\t\t\t\t\t\t");
            else
            {
                n += snprintf(buf + n, sizeof buf - n, "%zu\t%zu\t%zu\t%s\t", r.in_range, r.voxels, r.pieces,
                              r.read ? "read" : "unread");
                if (r.read)
                    n += snprintf(buf + n, sizeof buf - n, "%.9g\t%.9g\t%.9g\t%.9g\t%.9f\t%.9f\t%.9f\t", r.l_min, r.l_mid,
                                  r.l_max, r.ratio, r.axis[0], r.axis[1], r.axis[2]);
                else
                    n += snprintf(buf + n, sizeof buf - n, "\t\t\t\t\t\t\t");
            }
            n += snprintf(buf + n, sizeof buf - n, "%d\t", row.blind ? 1 : 0);
            if (!row.dropped)
                n += snprintf(buf + n, sizeof buf - n, "%.3f", row.ms);
            snprintf(buf + n, sizeof buf - n, "\n");
            return buf;
        }

        static std::string EventRow(const PassageEvent &e)
        {
            char buf[512];
            int n = snprintf(buf, sizeof buf, "%s\t%.6f\t%.6f\t%.6f\t%.9f\t%.9f\t%.9f\t%s\t%.9g\t%.9g\t%.9g\t",
                             e.start ? "start" : "end", e.t, e.decided_t, e.since, e.axis[0], e.axis[1], e.axis[2],
                             e.reading.c_str(), e.value, e.l_min, e.ratio);
            if (!e.start)
                n += snprintf(buf + n, sizeof buf - n, "%.6f", e.duration);
            snprintf(buf + n, sizeof buf - n, "\t%s\n", e.note.c_str());
            return buf;
        }

    private:
        int events_ = -1, windows_ = -1;

        static int Create(const std::string &path, const char *header)
        {
            int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_APPEND | O_CLOEXEC, 0644);
            if (fd < 0)
            {
                std::cerr << "WARNING: could not create " << path << ": " << strerror(errno) << "; blind passages not logged."
                          << std::endl;
                return -1;
            }
            Write(fd, header);
            return fd;
        }

        static void Write(int fd, const std::string &row)
        {
            if (fd < 0)
                return;
            const char *p = row.data();
            size_t left = row.size();
            while (left > 0)
            {
                ssize_t w = write(fd, p, left);
                if (w < 0 && errno == EINTR)
                    continue;
                if (w <= 0)
                    return; // a full disk: the recording's own writer reports it
                p += w;
                left -= (size_t)w;
            }
        }
    };
}
