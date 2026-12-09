#pragma once

#include "adapters/storage/recording_files.h"
#include "adapters/storage/append_file.h"
#include "application/ports/passage_log.h"

#include <cstdio>
#include <string>
#include <unistd.h>

namespace dlidar
{
    // The blind-passage windows of a recording (passageNNNN.tsv, format 5,
    // docs/recording-format.md): one row per window, the header also with the
    // detector disabled. The starts and ends are in the events file
    // (FileEventLog).
    class FilePassageLog : public PassageLog
    {
    public:
        static constexpr const char *kWindowsHeader = "window\tt\tpoints\tin_range\tvoxels\tpieces\tstatus\tl_min\tl_mid\tl_max\t"
                                                      "ratio\taxis_x\taxis_y\taxis_z\tblind\tms\n";

        FilePassageLog(const std::string &dir, int index)
            : windows_(CreateAppendFile(JoinPath(dir, PassageWindowsName(index)), kWindowsHeader, "blind-passage windows"))
        {
        }
        ~FilePassageLog() override
        {
            if (windows_ >= 0)
                close(windows_);
        }
        FilePassageLog(const FilePassageLog &) = delete;
        FilePassageLog &operator=(const FilePassageLog &) = delete;

        void AppendWindow(const PassageWindowRow &row) override { WriteWholeRow(windows_, WindowRow(row)); }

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

    private:
        int windows_ = -1;
    };
}
