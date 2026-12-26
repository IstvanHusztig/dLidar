// Runs the blind-passage detector (openspec blind-passage-warning) over a
// recorded LAZ, as the live recording does but without dropping windows, and
// writes passageNNNN.tsv and eventsNNNN.tsv into out_dir (NNNN from the LAZ's
// name). Used to compare with dMapper's reference tools/blind_passage.py row
// for row, and to measure the detector's cost on the Pi.
//
//   bin/blind_passage_replay lidarNNNN.laz out_dir [--config=dlidar.toml] [--on=X --off=Y] [--reading=l_min|ratio]
//
// The settings come from --config's [blind_passage] (default: the built-in
// defaults); --on/--off/--reading override them. Prints one line per window
// and the median / p99 / max time per window.
#include "adapters/storage/laz_reader.h"
#include "adapters/storage/file_event_log.h"
#include "adapters/storage/passage_log_file.h"
#include "app/settings.h"
#include "domain/passage/blind_passage.h"
#include "domain/passage/passage_tracker.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace dlidar;

int main(int argc, char **argv)
{
    const char *usage = "usage: blind_passage_replay lidarNNNN.laz out_dir [--config=dlidar.toml] [--on=X --off=Y] "
                        "[--reading=l_min|ratio]\n";
    std::vector<std::string> args;
    std::string config;
    double on = -1, off = -1;
    std::string reading;
    for (int i = 1; i < argc; i++)
    {
        std::string a = argv[i];
        if (a.compare(0, 9, "--config=") == 0)
            config = a.substr(9);
        else if (a.compare(0, 5, "--on=") == 0)
            on = atof(a.c_str() + 5);
        else if (a.compare(0, 6, "--off=") == 0)
            off = atof(a.c_str() + 6);
        else if (a.compare(0, 10, "--reading=") == 0)
            reading = a.substr(10);
        else
            args.push_back(a);
    }
    if (args.size() != 2 || (on >= 0) != (off >= 0) || (on >= 0 && !(off > on)) ||
        (!reading.empty() && reading != "l_min" && reading != "ratio"))
    {
        fprintf(stderr, "%s", usage);
        return 2;
    }

    DeviceSettings settings = DefaultSettings();
    std::string error;
    if (!config.empty() && !LoadSettings(config, true, settings, error))
    {
        fprintf(stderr, "%s\n", error.c_str());
        return 2;
    }
    PassageSettings s = settings.blind_passage;
    s.enabled = true;
    if (on >= 0)
    {
        s.has_thresholds = true;
        s.on = on;
        s.off = off;
    }
    if (!reading.empty())
        s.reading = reading;

    // lidarNNNN.laz -> NNNN
    std::string base = args[0].substr(args[0].find_last_of('/') + 1);
    int index = 1;
    if (base.compare(0, 5, "lidar") == 0)
        index = std::max(1, atoi(base.c_str() + 5));

    FilePassageLog log(args[1], index);
    FileEventLog events(args[1], index);
    PassageTracker tracker(s);
    std::vector<double> ms;
    printf("%s\n", PassageSettingsJson(s).c_str());
    printf("window points pieces l_min ratio axis state ms\n");
    auto report = [&](const PassageEvent &e) {
        events.Append({e.start ? WarningKind::BlindPassage : WarningKind::BlindPassageEnd, PassageEventText(e), e}, e.t);
        printf("%s t=%.1f decided=%.1f since=%.1f axis=(%.3f %.3f %.3f) %s=%.6g%s%s\n", e.start ? "START" : "END", e.t,
               e.decided_t, e.since, e.axis[0], e.axis[1], e.axis[2], e.reading.c_str(), e.value,
               e.start ? "" : (" duration=" + std::to_string(e.duration)).c_str(),
               e.note.empty() ? "" : (" " + e.note).c_str());
    };
    int64_t window = 0;
    std::vector<PassagePoint> points; // of `window`
    auto compute = [&] {
        const auto t0 = std::chrono::steady_clock::now();
        PassageWindowRow row;
        row.reading = ComputePassageReading(s, window, points);
        row.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        ms.push_back(row.ms);
        std::optional<PassageEvent> e = tracker.Add(row.reading);
        row.blind = tracker.Blind();
        log.AppendWindow(row);
        const PassageReading &r = row.reading;
        printf("%lld %zu %zu %s %s (%.3f %.3f %.3f) %s %.1f\n", (long long)r.window, r.points, r.pieces,
               r.read ? std::to_string(r.l_min).c_str() : "-", r.read ? std::to_string(r.ratio).c_str() : "-", r.axis[0],
               r.axis[1], r.axis[2], row.blind ? "blind" : "open", row.ms);
        if (e)
            report(*e);
    };
    // Window by window in file order (a long recording does not fit into
    // memory): the LAZ holds the points as recorded, in time order.
    if (!ReadLazPoints(args[0], [&](const LazPoint &p) {
            const int64_t w = (int64_t)std::floor(p.t);
            if (points.empty())
                window = w;
            else if (w > window)
            {
                compute();
                points.clear();
                window = w;
            }
            points.push_back({p.x, p.y, p.z, p.t});
        }, error))
    {
        fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    if (!points.empty())
        compute();
    if (std::optional<PassageEvent> e = tracker.Finish("recording_end"))
        report(*e);
    if (!ms.empty())
    {
        std::vector<double> sorted = ms;
        std::sort(sorted.begin(), sorted.end());
        printf("windows %zu, ms per window: median %.1f, p99 %.1f, max %.1f\n", sorted.size(), sorted[sorted.size() / 2],
               sorted[std::min(sorted.size() - 1, (size_t)(0.99 * sorted.size()))], sorted.back());
    }
    return 0;
}
