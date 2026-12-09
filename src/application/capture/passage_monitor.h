#pragma once

#include "application/ports/device_events.h"
#include "application/ports/passage_log.h"
#include "domain/passage/blind_passage.h"
#include "domain/passage/passage_tracker.h"
#include "domain/recording/point_record.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace dlidar
{
    // The blind-passage detector of one recording (openspec blind-passage-warning),
    // on its own thread. The capture thread hands it the written points (Feed);
    // they are grouped into 1 s windows of recording time, and a window is
    // computed once a later window's point arrives. One finished window may wait
    // while the detector computes; a newer one replaces it and the older is logged
    // as dropped, so the capture never waits. Starts and ends go to `events` as
    // warnings and to the log. A failure ends only the detector: Feed and Finish
    // never throw, a failure on either thread becomes BlindPassageFailed.
    class PassageMonitor
    {
    public:
        using Compute = std::function<PassageReading(const PassageSettings &, int64_t, const std::vector<PassagePoint> &)>;

        PassageMonitor(const PassageSettings &settings, DeviceEvents &events, PassageLog *log,
                       Compute compute = ComputePassageReading)
            : s_(settings), events_(events), log_(log), compute_(std::move(compute)), tracker_(settings)
        {
            active_ = s_.enabled && s_.has_thresholds;
            if (s_.enabled)
                thread_ = std::thread([this] { Run(); });
        }

        // After a failed recording: stops without the last window.
        ~PassageMonitor() { Stop(); }

        // True while blind passages can be reported (DeviceStatus::passage_monitor).
        bool Active() const { return active_; }

        // On the capture thread: the points of a chunk, as written.
        void Feed(const std::vector<PointRecord> &points)
        {
            if (!s_.enabled || failed_)
                return;
            try
            {
                for (const PointRecord &p : points)
                {
                    const int64_t w = (int64_t)std::floor(p.time);
                    if (!has_window_)
                    {
                        has_window_ = true;
                        window_ = w;
                    }
                    else if (w > window_)
                    {
                        HandOff();
                        window_ = w;
                    }
                    current_.push_back({p.x, p.y, p.z, p.time});
                }
            }
            catch (...)
            {
                Abort();
            }
        }

        // At the recording's end, on the capture thread: computes the last
        // window, closes an open blind passage ("recording_end") and stops.
        void Finish()
        {
            if (!thread_.joinable())
                return;
            if (has_window_ && !failed_)
            {
                try
                {
                    HandOff();
                }
                catch (...)
                {
                    Abort();
                }
            }
            Stop();
        }

    private:
        struct Window
        {
            int64_t index = 0;
            std::vector<PassagePoint> points;
        };

        PassageSettings s_;
        DeviceEvents &events_;
        PassageLog *log_;
        Compute compute_;
        PassageTracker tracker_; // the detector thread's only

        // Capture thread.
        bool has_window_ = false;
        int64_t window_ = 0;
        std::vector<PassagePoint> current_;

        std::mutex mutex_;
        std::condition_variable cv_;
        std::optional<Window> pending_;
        std::vector<std::pair<int64_t, size_t>> dropped_; // window, points
        std::vector<PassagePoint> spare_;                 // a computed window's buffer, for reuse
        bool stop_ = false;
        bool abort_ = false; // the capture thread failed (out of memory)
        std::atomic<bool> active_{false};
        std::atomic<bool> failed_{false};
        std::thread thread_;

        // Ends the detector thread; never throws.
        void Stop() noexcept
        {
            has_window_ = false;
            if (!thread_.joinable())
                return;
            try
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    stop_ = true;
                }
                cv_.notify_one();
                thread_.join();
            }
            catch (...)
            {
            }
        }

        // A failure on the capture thread: no more windows; the detector thread
        // reports it (BlindPassageFailed) and closes an open blind passage.
        void Abort() noexcept
        {
            failed_ = true;
            has_window_ = false;
            std::vector<PassagePoint>().swap(current_);
            try
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    abort_ = true;
                }
                cv_.notify_one();
            }
            catch (...)
            {
            }
        }

        // Throws only on allocation, before anything is moved.
        void HandOff()
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (pending_)
                    dropped_.push_back({pending_->index, pending_->points.size()});
                Window w;
                w.index = window_;
                w.points = std::move(current_);
                if (pending_)
                    current_ = std::move(pending_->points);
                else
                    current_ = std::move(spare_);
                pending_ = std::move(w);
            }
            current_.clear();
            cv_.notify_one();
        }

        void Run()
        {
            try
            {
                while (true)
                {
                    Window w;
                    std::vector<std::pair<int64_t, size_t>> dropped;
                    {
                        std::unique_lock<std::mutex> lock(mutex_);
                        cv_.wait(lock, [&] { return pending_.has_value() || stop_ || abort_; });
                        if (abort_)
                            throw std::runtime_error("out of memory on the capture thread");
                        if (!pending_ && stop_)
                            break;
                        w = std::move(*pending_);
                        pending_.reset();
                        dropped.swap(dropped_);
                    }
                    for (const auto &d : dropped)
                    {
                        PassageWindowRow row;
                        row.reading.window = d.first;
                        row.reading.points = d.second;
                        row.dropped = true;
                        row.blind = tracker_.Blind();
                        if (log_)
                            log_->AppendWindow(row);
                    }
                    const auto t0 = std::chrono::steady_clock::now();
                    PassageWindowRow row;
                    row.reading = compute_(s_, w.index, w.points);
                    row.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                    std::optional<PassageEvent> e = tracker_.Add(row.reading);
                    row.blind = tracker_.Blind();
                    if (log_)
                        log_->AppendWindow(row);
                    if (e)
                        Report(*e);
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        w.points.clear();
                        spare_ = std::move(w.points);
                    }
                }
                if (std::optional<PassageEvent> e = tracker_.Finish("recording_end"))
                    Report(*e);
            }
            catch (const std::exception &ex)
            {
                Failed(ex.what());
            }
            catch (...)
            {
                Failed("unknown exception");
            }
        }

        // On the detector thread, in Run's handler: must not throw.
        void Failed(const char *what) noexcept
        {
            failed_ = true;
            active_ = false;
            try
            {
                events_.OnWarning({WarningKind::BlindPassageFailed, std::string("ERROR: blind passage detector stopped: ") + what});
            }
            catch (...)
            {
            }
            try
            {
                if (std::optional<PassageEvent> e = tracker_.Finish("detector_stopped"))
                    Report(*e);
            }
            catch (...)
            {
            }
            // Wait for Stop, so the capture thread's hand-offs stay harmless.
            try
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [&] { return stop_; });
            }
            catch (...)
            {
            }
        }

        void Report(const PassageEvent &e)
        {
            if (log_)
                log_->AppendEvent(e);
            char text[160];
            if (e.start)
                snprintf(text, sizeof text, "WARNING: blind passage along (%.2f, %.2f, %.2f) since %.1f s", e.axis[0], e.axis[1],
                         e.axis[2], e.t);
            else
                snprintf(text, sizeof text, "blind passage ended after %.1f s%s", e.duration,
                         e.note.empty() ? "" : (" (" + e.note + ")").c_str());
            DeviceWarning w{e.start ? WarningKind::BlindPassage : WarningKind::BlindPassageEnd, text, e};
            events_.OnWarning(w);
        }
    };
}
