// PassageMonitor (openspec blind-passage-warning): windows by recording time,
// starts and ends as warnings and log rows, dropped windows while busy (the
// capture never waits), a failing detector ends only itself.
#include "application/capture/passage_monitor.h"
#include "memory_storage.h"
#include "../check.h"

#include <atomic>
#include <chrono>
#include <mutex>
#include <stdexcept>
#include <thread>

using namespace dlidar;
using namespace dlidar::test;

namespace
{
struct Warnings : DeviceEvents
{
    // The blind-passage starts and ends among the warnings seen.
    std::vector<PassageEvent> PassageEvents()
    {
        std::vector<PassageEvent> out;
        for (const DeviceWarning &d : Seen())
            if (d.passage)
                out.push_back(*d.passage);
        return out;
    }
    void OnState(const DeviceStatus &) override {}
    void OnWarning(const DeviceWarning &w) override
    {
        std::lock_guard<std::mutex> lock(m);
        seen.push_back(w);
    }
    std::vector<DeviceWarning> Seen()
    {
        std::lock_guard<std::mutex> lock(m);
        return seen;
    }
    std::mutex m;
    std::vector<DeviceWarning> seen;
};

PassageSettings Settings()
{
    PassageSettings s;
    s.has_thresholds = true;
    s.on = 10;
    s.off = 20;
    s.persist = 2;
    return s;
}

// A reading from the window index: blind (l_min 5) from window 3 to 6.
PassageReading Fake(const PassageSettings &, int64_t w, const std::vector<PassagePoint> &points)
{
    PassageReading r;
    r.window = w;
    r.points = points.size();
    r.read = true;
    r.l_min = (w >= 3 && w <= 6) ? 5 : 30;
    r.l_max = 100;
    r.ratio = r.l_min / 100;
    r.axis = {1, 0, 0};
    return r;
}

std::vector<PointRecord> Points(double t0, double t1, double dt)
{
    std::vector<PointRecord> out;
    for (double t = t0; t < t1 - 1e-9; t += dt)
    {
        PointRecord p{};
        p.x = 2;
        p.time = t;
        out.push_back(p);
    }
    return out;
}

void TestWindowsAndEvents()
{
    printf("windows by floor(t), start and end as warnings and rows\n");
    Warnings w;
    MemoryStorage storage;
    std::unique_ptr<PassageLog> log = storage.OpenPassageLog();
    {
        PassageMonitor m(Settings(), w, log.get(), [](const PassageSettings &s, int64_t i, const std::vector<PassagePoint> &p) {
            return Fake(s, i, p);
        });
        CHECK(m.Active(), "active with thresholds");
        for (int k = 0; k < 12; k++) // chunks of 0.5 s
        {
            m.Feed(Points(k * 0.5, k * 0.5 + 0.5, 0.01));
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        m.Finish();
    }
    std::vector<PassageWindowRow> rows = storage.Windows();
    bool in_order = rows.size() == 6;
    for (size_t i = 0; i < rows.size(); i++)
        in_order = in_order && rows[i].reading.window == (int64_t)i && rows[i].reading.points == 100 && !rows[i].dropped;
    CHECK(in_order, "6 windows of 100 points, in order: %zu", rows.size());
    std::vector<PassageEvent> ev = w.PassageEvents();
    CHECK(ev.size() == 2 && ev[0].start && ev[0].t == 3 && ev[0].decided_t == 5, "start at 3, decided 5");
    CHECK(ev.size() == 2 && !ev[1].start && ev[1].note == "recording_end" && ev[1].t == 6 && ev[1].since == 3,
          "closed at the recording end");
    std::vector<DeviceWarning> seen = w.Seen();
    CHECK(seen.size() == 2 && seen[0].kind == WarningKind::BlindPassage && seen[0].passage &&
              seen[0].text.rfind("WARNING: blind passage along (1.00, 0.00, 0.00) since 3.0 s", 0) == 0,
          "start warning: %s", seen.empty() ? "" : seen[0].text.c_str());
    CHECK(seen.size() == 2 && seen[1].kind == WarningKind::BlindPassageEnd && seen[1].passage &&
              seen[1].text == "blind passage ended after 3.0 s (recording_end)",
          "end warning: %s", seen.size() < 2 ? "" : seen[1].text.c_str());
}

void TestDroppedWhileBusy()
{
    printf("a slow detector drops windows, the capture never waits\n");
    Warnings w;
    MemoryStorage storage;
    std::unique_ptr<PassageLog> log = storage.OpenPassageLog();
    double longest_feed_ms = 0;
    {
        PassageMonitor m(Settings(), w, log.get(), [](const PassageSettings &s, int64_t i, const std::vector<PassagePoint> &p) {
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            return Fake(s, i, p);
        });
        for (int k = 0; k < 20; k++) // 20 windows in about 0.1 s
        {
            auto t0 = std::chrono::steady_clock::now();
            m.Feed(Points(k, k + 1, 0.01));
            longest_feed_ms = std::max(
                longest_feed_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        m.Finish();
    }
    CHECK(longest_feed_ms < 50, "the capture waited %.1f ms", longest_feed_ms);
    std::vector<PassageWindowRow> rows = storage.Windows();
    size_t dropped = 0;
    bool ordered = true;
    for (size_t i = 0; i < rows.size(); i++)
    {
        dropped += rows[i].dropped;
        ordered = ordered && (i == 0 || rows[i].reading.window > rows[i - 1].reading.window);
    }
    CHECK(rows.size() == 20 && dropped > 5 && ordered, "%zu rows, %zu dropped, every window once, in order", rows.size(), dropped);
    CHECK(!rows.empty() && !rows.back().dropped, "the last window is computed");
}

void TestFailure()
{
    printf("a throwing detector ends itself, closes an open stretch, the feed goes on\n");
    Warnings w;
    MemoryStorage storage;
    std::unique_ptr<PassageLog> log = storage.OpenPassageLog();
    std::atomic<bool> was_active{true};
    {
        PassageMonitor m(Settings(), w, log.get(), [](const PassageSettings &s, int64_t i, const std::vector<PassagePoint> &p) {
            if (i == 6)
                throw std::runtime_error("bad window");
            return Fake(s, i, p);
        });
        for (int k = 0; k < 12; k++)
        {
            m.Feed(Points(k, k + 1, 0.01));
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        was_active = m.Active();
        m.Finish();
    }
    CHECK(!was_active, "inactive after the failure");
    std::vector<DeviceWarning> seen = w.Seen();
    bool failed = false, closed = false;
    for (const DeviceWarning &d : seen)
    {
        failed = failed || (d.kind == WarningKind::BlindPassageFailed && d.text == "ERROR: blind passage detector stopped: bad window");
        closed = closed || (d.kind == WarningKind::BlindPassageEnd && d.passage && d.passage->note == "detector_stopped");
    }
    CHECK(failed && closed, "failure logged and the open stretch closed (%zu warnings)", seen.size());
}

void TestOff()
{
    printf("disabled: no thread, no rows; no thresholds: rows, no events\n");
    Warnings w;
    MemoryStorage storage;
    std::unique_ptr<PassageLog> log = storage.OpenPassageLog();
    PassageSettings off = Settings();
    off.enabled = false;
    {
        PassageMonitor m(off, w, log.get());
        CHECK(!m.Active(), "inactive");
        m.Feed(Points(0, 5, 0.01));
        m.Finish();
    }
    CHECK(storage.Windows().empty(), "no rows when disabled");
    PassageSettings readings = Settings();
    readings.has_thresholds = false;
    {
        PassageMonitor m(readings, w, log.get(), [](const PassageSettings &s, int64_t i, const std::vector<PassagePoint> &p) {
            return Fake(s, i, p);
        });
        CHECK(!m.Active(), "no thresholds: not monitoring");
        m.Feed(Points(0, 8, 0.01));
        m.Finish();
    }
    CHECK(storage.Windows().size() == 8 && w.PassageEvents().empty() && w.Seen().empty(), "rows only");
}
} // namespace

int main()
{
    TestWindowsAndEvents();
    TestDroppedWhileBusy();
    TestFailure();
    TestOff();
    return FinishTests("passage_monitor");
}
