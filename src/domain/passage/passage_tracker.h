#pragma once

#include "domain/passage/blind_passage.h"

#include "domain/passage/eigen3.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <vector>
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
        std::array<double, 3> axis{}; // the mean weak axis of the windows `value` averages (AxisMean)
        std::string reading; // "l_min" or "ratio"
        double value = 0;    // the deciding reading's mean: over the deciding run (start), over the stretch (end)
        double l_min = 0;    // both readings of the decision window
        double ratio = 0;
        double duration = 0; // s, on an end: its t minus the start's t
        std::string note;    // on an end: "limit", "recording_end" or "detector_stopped" when it ended early
    };

    // The mean of sign-free axes: the eigenvector of the largest eigenvalue
    // of sum a a^T, its largest component positive (dMapper's axis_mean).
    inline std::array<double, 3> AxisMean(const std::vector<std::array<double, 3>> &axes)
    {
        std::array<std::array<double, 3>, 3> m{};
        for (const auto &a : axes)
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    m[i][j] += a[i] * a[j];
        std::array<double, 3> v = SymmetricEigen3(m).vectors[2];
        int big = 0;
        for (int i = 1; i < 3; i++)
            if (std::fabs(v[i]) > std::fabs(v[big]))
                big = i;
        if (v[big] < 0)
            for (double &c : v)
                c = -c;
        return v;
    }

    // Hysteresis plus persistence over the windows' readings, as dMapper's
    // tools/blind_passage.py (af54017c). A start needs `persist` read windows
    // in a row below `on`; an end `persist` read windows in a row at or above
    // `off`. Unread windows neither start, end nor interrupt a run. With
    // `limit`, an open passage ends (note "limit") at the end of the read
    // window where `limit` s have passed since its decision; then nothing starts
    // until the reading has been at or above `off` for `persist` windows (armed
    // again without an event). Without thresholds it never reports anything.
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
            const Window w{(double)r.window, ReadingValue(s_, r), r.axis};
            if (blind_)
                stretch_.push_back(w);
            const bool towards = blind_ || muted_ ? w.value >= s_.off : w.value < s_.on;
            if (!towards)
                run_.clear();
            else
                run_.push_back(w);
            if ((int)run_.size() >= s_.persist)
            {
                std::optional<PassageEvent> e;
                if (muted_)
                    muted_ = false; // the reading is back: armed again, without an event
                else if (!blind_)
                {
                    e = Make(r, true, run_.front().t, w.t + 1, run_);
                    start_t_ = e->t;
                    shown_t_ = e->decided_t;
                    e->since = start_t_;
                    stretch_ = run_;
                    blind_ = true;
                }
                else
                {
                    std::vector<Window> inside;
                    for (const Window &x : stretch_)
                        if (x.t < run_.front().t)
                            inside.push_back(x);
                    e = Make(r, false, run_.front().t, w.t + 1, inside);
                    e->duration = e->t - start_t_;
                    e->since = start_t_;
                    blind_ = false;
                    stretch_.clear();
                }
                run_.clear();
                return e;
            }
            if (blind_ && s_.limit > 0 && w.t + 1 - shown_t_ + 1e-9 >= s_.limit)
            {
                PassageEvent e = Make(r, false, w.t + 1, w.t + 1, stretch_);
                e.duration = e.t - start_t_;
                e.since = start_t_;
                e.note = "limit";
                blind_ = false;
                muted_ = true;
                stretch_.clear();
                return e;
            }
            return std::nullopt;
        }

        // At the recording's end (note "recording_end") or a detector failure
        // ("detector_stopped"): closes an open blind passage at the end of the last window.
        std::optional<PassageEvent> Finish(const std::string &note = "recording_end")
        {
            if (!blind_ || !seen_)
                return std::nullopt;
            const double t = (double)(last_window_ + 1);
            PassageEvent e = Make(last_read_, false, t, t, stretch_);
            e.duration = t - start_t_;
            e.since = start_t_;
            e.note = note;
            blind_ = false;
            run_.clear();
            stretch_.clear();
            return e;
        }

    private:
        struct Window
        {
            double t;     // its start, s
            double value; // the deciding reading
            std::array<double, 3> axis;
        };

        // An event decided at window `r`, with the mean reading and axis of `over`.
        PassageEvent Make(const PassageReading &r, bool start, double t, double decided_t,
                          const std::vector<Window> &over) const
        {
            PassageEvent e;
            e.start = start;
            e.t = t;
            e.decided_t = decided_t;
            e.reading = s_.reading;
            e.l_min = r.l_min;
            e.ratio = r.ratio;
            if (over.empty())
            {
                e.axis = r.axis;
                e.value = ReadingValue(s_, r);
                return e;
            }
            double sum = 0;
            std::vector<std::array<double, 3>> axes;
            axes.reserve(over.size());
            for (const Window &x : over)
            {
                sum += x.value;
                axes.push_back(x.axis);
            }
            e.value = sum / (double)over.size();
            e.axis = AxisMean(axes);
            return e;
        }

        PassageSettings s_;
        bool blind_ = false;
        bool muted_ = false; // ended by the limit; waits for the reading to come back
        bool seen_ = false;
        std::vector<Window> run_;     // read windows of the current candidate run
        std::vector<Window> stretch_; // read windows of the open passage
        int64_t last_window_ = 0;
        double start_t_ = 0;
        double shown_t_ = 0; // the open passage's decision time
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
