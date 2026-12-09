#pragma once

#include "domain/passage/blind_passage.h"

#include <cstdio>
#include <optional>
#include <string>

namespace dlidar
{
    // A blind passage's start or end (openspec blind-passage-warning).
    struct PassageEvent
    {
        bool start = true;
        double t = 0;         // s, start of the first window of the persisting run
        double decided_t = 0; // s, end of the window that completed the persistence
        double since = 0;     // s, the stretch's start: t on a start, the start's t on an end
        std::array<double, 3> axis{};
        std::string reading; // "l_min" or "ratio"
        double value = 0;    // the deciding reading of the decision window
        double l_min = 0;
        double ratio = 0;
        double duration = 0; // s, on an end: its t minus the start's t
        std::string note;    // on an end: "recording_end" or "detector_stopped" when it ended early
    };

    // Hysteresis plus persistence over the windows' readings. A start needs
    // `persist` read windows in a row below `on`; an end `persist` read windows in
    // a row at or above `off`. Unread windows neither start, end nor interrupt a
    // run. Without thresholds it never reports anything.
    class PassageTracker
    {
    public:
        explicit PassageTracker(const PassageSettings &settings) : s_(settings) {}

        bool Blind() const { return blind_; }

        // Feeds one window (in increasing window order); returns an event when one is decided.
        std::optional<PassageEvent> Add(const PassageReading &r)
        {
            last_window_ = r.window;
            seen_ = true;
            if (!s_.has_thresholds || !r.read)
                return std::nullopt;
            last_read_ = r;
            const double v = ReadingValue(s_, r);
            const bool towards = blind_ ? v >= s_.off : v < s_.on;
            if (!towards)
            {
                run_ = 0;
                return std::nullopt;
            }
            if (run_++ == 0)
                run_first_ = r.window;
            if (run_ < s_.persist)
                return std::nullopt;
            PassageEvent e = Make(r, !blind_, (double)run_first_, (double)(r.window + 1));
            run_ = 0;
            blind_ = !blind_;
            if (blind_)
                start_t_ = e.t;
            else
                e.duration = e.t - start_t_;
            e.since = start_t_;
            return e;
        }

        // At the recording's end (note "recording_end") or a detector failure
        // ("detector_stopped"): closes an open blind passage at the end of the last window.
        std::optional<PassageEvent> Finish(const std::string &note = "recording_end")
        {
            if (!blind_ || !seen_)
                return std::nullopt;
            const double t = (double)(last_window_ + 1);
            PassageEvent e = Make(last_read_, false, t, t);
            e.duration = t - start_t_;
            e.since = start_t_;
            e.note = note;
            blind_ = false;
            run_ = 0;
            return e;
        }

    private:
        PassageEvent Make(const PassageReading &r, bool start, double t, double decided_t) const
        {
            PassageEvent e;
            e.start = start;
            e.t = t;
            e.decided_t = decided_t;
            e.axis = r.axis;
            e.reading = s_.reading;
            e.value = ReadingValue(s_, r);
            e.l_min = r.l_min;
            e.ratio = r.ratio;
            return e;
        }

        PassageSettings s_;
        bool blind_ = false;
        bool seen_ = false;
        int run_ = 0;
        int64_t run_first_ = 0;
        int64_t last_window_ = 0;
        double start_t_ = 0;
        PassageReading last_read_;
    };

    // The readable text of a start or end, as the warnings carry it.
    inline std::string PassageEventText(const PassageEvent &e)
    {
        char text[160];
        if (e.start)
            snprintf(text, sizeof text, "WARNING: blind passage along (%.2f, %.2f, %.2f) since %.1f s", e.axis[0], e.axis[1],
                     e.axis[2], e.t);
        else
            snprintf(text, sizeof text, "blind passage ended after %.1f s%s", e.duration,
                     e.note.empty() ? "" : (" (" + e.note + ")").c_str());
        return text;
    }
}
