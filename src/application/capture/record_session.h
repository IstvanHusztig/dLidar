#pragma once

#include "application/capture/chunk_assembler.h"
#include "application/capture/health_monitor.h"
#include "application/capture/lens_monitor.h"
#include "application/capture/passage_monitor.h"
#include "application/capture/recorded_events.h"
#include "application/ports/device_events.h"
#include "application/ports/lidar_sensor.h"
#include "application/ports/recording_storage.h"
#include "application/ports/stop_token.h"

#include <atomic>
#include <chrono>
#include <memory>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <queue>
#include <sstream>
#include <thread>
#include <utility>

namespace dlidar
{
    struct SessionConfig
    {
        ImuTimeline::Config timing;
        CaptureSetup setup;
        // 0: no limit, the recording runs until a stop, a failure or low disk
        // space (the device). Otherwise it ends after this many chunks (the
        // replay tool and tests).
        int target_chunks = 0;
        // No point from the sensor for this long (host time) ends the
        // recording: it lost power or its connection, or it restarted and
        // sends only IMU packets.
        std::chrono::milliseconds sensor_silence_timeout{10000};
        // How often the sensor's own health report is read (openspec
        // livox-diagnostics; tests shorten it).
        std::chrono::milliseconds health_check_interval{1000};
        // The blind-passage detector (openspec blind-passage-warning); it never
        // changes what is recorded.
        PassageSettings passage;
        PassageMonitor::Compute passage_compute; // empty: ComputePassageReading (tests replace it)
    };

    inline bool PassageMonitorOn(const PassageSettings &p) { return p.enabled && p.has_thresholds; }

    // One recording: sensor start-up, capture loop, finishing the files.
    // Producer/consumer: this thread polls the sensor and assembles chunks, a
    // writer thread hands them to the storage, so slow storage (SD card)
    // never stalls packet reading. States and messages go to `events`, from
    // this thread and (storage warnings) from the writer thread.
    //
    // The storage is opened once the sensor has started (on this thread,
    // before the Recording state), so a recording that never started leaves
    // no files. It ends in Error unless the sensor
    // started and the storage wrote everything. A storage failure stops the capture. An exception (sensor,
    // storage, out of memory) or a silent sensor ends the capture too; the
    // chunks already queued are still written and the files closed.
    class RecordSession
    {
    public:
        RecordSession(LidarSensor &sensor, RecordingStorage &storage, DeviceEvents &events, const SessionConfig &config)
            : sensor_(sensor), storage_(storage), events_(events), config_(config) {}

        // Runs the whole recording; true if it was written completely (or,
        // stopped during the start-up, nothing had to be written).
        bool Run(const StopToken &stop)
        {
            status_.location = storage_.Location();
            status_.chunks = 0;
            status_.points = 0;
            status_.rec_t.reset();
            events_.ResetTime();
            status_.passage_monitor = PassageMonitorOn(config_.passage);
            Publish(DeviceState::Preparing);

            // The storage opens only once the sensor runs: a failed start or
            // a stop during the start-up leaves no files behind (dMapper reads
            // every .csv/.laz in the folder).
            std::thread writer;
            bool sensor_ok = false, recorded = false, storage_failed = false;
            std::string failure;
            try
            {
                sensor_ok = sensor_.Prepare(stop);
                if (!sensor_ok)
                {
                    // The sensor's own fault first, then the failure naming it.
                    HealthMonitor().Report(sensor_.Health(), events_);
                    std::string why = sensor_.StartFailure();
                    events_.OnWarning({WarningKind::SensorFailed,
                                       (why.empty() ? std::string("ERROR: the sensor did not start.")
                                                    : "ERROR: the sensor did not start: " + why) +
                                           HealthMonitor::FaultText(sensor_)});
                }
                else if (!stop.StopRequested())
                {
                    SensorInfo info = sensor_.Info();
                    info.versions.blind_passage = PassageSettingsJson(config_.passage);
                    if (info.versions.imu_position_m) // sensor frame -> output frame
                    {
                        std::array<float, 3> &p = *info.versions.imu_position_m;
                        config_.setup.mount.ApplyInPlace(p[0], p[1], p[2]);
                    }
                    assembler_ = std::make_unique<ChunkAssembler>(sensor_, config_.timing, info.versions, config_.setup.mount,
                                                                  config_.setup.filter.value_or(info.default_filter));
                    // Opened here, not on the writer thread, so the Recording
                    // state already names where this recording goes.
                    if (!storage_.Open())
                    {
                        storage_failed = true;
                        events_.OnWarning({WarningKind::StorageFailed, "Fatal Error: Failed to open output streams!"});
                    }
                    else
                    {
                        status_.location = storage_.Location();
                        OpenEventLog();
                        StartPassage();
                        writer = std::thread([this] { WriterLoop(); });
                        recorded = true;
                        Publish(DeviceState::Recording);
                        // A sensor/timing fault must still flush valid buffered samples.
                        try { Capture(stop); }
                        catch (const std::exception &e) { failure = e.what(); }
                        catch (...) { failure = "unknown exception"; }
                    }
                }

                if (sensor_ok)
                    sensor_.Stop();
                if (recorded)
                {
                    Publish(DeviceState::Finalizing);
                    SensorChunk final_chunk = assembler_->Finish();
                    // The last, partial chunk counts too: the final Idle or
                    // Error state carries the recording's totals.
                    status_.chunks = final_chunk.chunk_index;
                    status_.points += final_chunk.points.size();
                    FeedPassage(final_chunk);
                    // The last window and an open blind passage's end, before the files close.
                    if (passage_)
                        passage_->Finish();
                    status_.passage_monitor = passage_ && passage_->Active();
                    events_.OnSummary(Summary(assembler_->Timeline()));
                    Push(std::move(final_chunk));
                }
            }
            catch (const std::exception &e)
            {
                failure = e.what();
            }
            catch (...)
            {
                failure = "unknown exception";
            }
            bool failed = !failure.empty();
            passage_.reset(); // joins the detector (after an exception too)
            passage_log_.reset();
            if (writer.joinable())
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    capturing_ = false;
                }
                cv_.notify_one();
                writer.join();
            }

            if (failed)
            {
                StopSensorQuietly();
                events_.OnWarning({WarningKind::RecordingFailed, "ERROR: the recording stopped on an internal error: " + failure});
            }
            // Every warning of the recording is in its events file; the final state is not a warning.
            events_.Detach();
            event_log_.reset();
            if (recorded)
                WriteSummary();
            bool ok = sensor_ok && !failed && !storage_failed && !sensor_silent_ && (!recorded || writer_ok_);
            status_.last_ok = ok;
            Publish(ok ? DeviceState::Idle : DeviceState::Error);
            return ok;
        }

        const DeviceStatus &Status() const { return status_; }

    private:
        LidarSensor &sensor_;
        RecordingStorage &storage_;
        RecordedEvents events_; // the device's channels, and the events file while it is open
        SessionConfig config_;
        DeviceStatus status_;
        std::unique_ptr<ChunkAssembler> assembler_;
        std::unique_ptr<EventLog> event_log_;     // outlives every thread that raises warnings
        std::unique_ptr<PassageLog> passage_log_; // before passage_: outlives it
        std::unique_ptr<PassageMonitor> passage_;

        // Chunks waiting for the writer. Not bounded: dropping chunks would
        // break the recording, so a slow storage only gets a warning.
        std::queue<SensorChunk> queue_;
        std::mutex mutex_;
        std::condition_variable cv_;
        bool capturing_ = true;
        bool backlog_warned_ = false;
        std::atomic<bool> writer_ok_{false};
        std::atomic<bool> writer_failed_{false}; // stops the capture
        std::atomic<bool> low_space_{false};     // the storage has no room: stop, then finish normally
        bool sensor_silent_ = false;               // the watchdog stopped the capture

        // ~40 MB of points waiting: the storage is far slower than the sensor.
        static const size_t kBacklogWarnChunks = 50;

        void Publish(DeviceState s)
        {
            status_.state = s;
            events_.OnState(status_);
        }

        void Capture(const StopToken &stop)
        {
            LensMonitor lens;
            HealthMonitor health(config_.health_check_interval);
            auto last_points = std::chrono::steady_clock::now();
            while ((config_.target_chunks == 0 || assembler_->ChunksProduced() < config_.target_chunks) &&
                   !stop.StopRequested() && !writer_failed_ && !low_space_)
            {
                Polled p = sensor_.Poll();
                if (p.kind == PacketKind::EndOfStream)
                    break;
                if (p.kind == PacketKind::Imu || p.kind == PacketKind::Points)
                    assembler_->OnPacket(p);
                if (p.kind == PacketKind::Points)
                    lens.Check(sensor_, p.record.host_mono_ns, events_);

                if (assembler_->ChunkReady())
                {
                    SensorChunk chunk = assembler_->TakeChunk();
                    status_.chunks = assembler_->ChunksProduced();
                    status_.points += chunk.points.size();
                    FeedPassage(chunk);
                    Push(std::move(chunk));
                    events_.OnProgress(status_);
                }

                // Host time, not the packets' arrival stamps: a silent sensor
                // delivers no packet to stamp (Poll() returns None), and a
                // replay delivers its log as fast as it can.
                auto now = std::chrono::steady_clock::now();
                health.Check(sensor_, now, events_);
                if (p.kind == PacketKind::Points && sensor_.Points().count > 0)
                    last_points = now;
                else if (now - last_points >= config_.sensor_silence_timeout)
                {
                    sensor_silent_ = true;
                    std::ostringstream text;
                    text << "ERROR: no points from the sensor for " << config_.sensor_silence_timeout.count() / 1000.0
                         << " s (power or connection lost, or the sensor restarted); the recording was stopped."
                         << HealthMonitor::FaultText(sensor_);
                    events_.OnWarning({WarningKind::SensorSilent, text.str()});
                    break;
                }
            }
        }

        // The scan's summary file, from its files as they are now; a failure
        // costs only the summary file.
        void WriteSummary()
        {
            try
            {
                storage_.WriteSummary();
            }
            catch (...)
            {
            }
        }

        // The recording's events file (openspec scans-summary). Without it the
        // warnings still reach the channels.
        void OpenEventLog()
        {
            try
            {
                event_log_ = storage_.OpenEventLog();
            }
            catch (...)
            {
                event_log_.reset();
            }
            events_.Attach(event_log_.get());
        }

        // The detector's files and thread. A failure here ends only the detector.
        void StartPassage()
        {
            try
            {
                passage_log_ = storage_.OpenPassageLog();
                passage_ = std::make_unique<PassageMonitor>(
                    config_.passage, events_, passage_log_.get(),
                    config_.passage_compute ? config_.passage_compute : PassageMonitor::Compute(ComputePassageReading));
                status_.passage_monitor = passage_->Active();
            }
            catch (const std::exception &e)
            {
                PassageSetupFailed(e.what());
            }
            catch (...)
            {
                PassageSetupFailed("unknown exception");
            }
        }

        void PassageSetupFailed(const char *what)
        {
            passage_.reset();
            passage_log_.reset();
            status_.passage_monitor = false;
            events_.OnWarning({WarningKind::BlindPassageFailed, std::string("ERROR: blind passage detector stopped: ") + what});
        }

        // The detector sees the chunk's points as they are written; the newest
        // point's time is the recording time the phone sees (rec_t).
        void FeedPassage(const SensorChunk &chunk)
        {
            if (!chunk.points.empty())
            {
                status_.rec_t = chunk.points.back().time;
                events_.SetTime(*status_.rec_t);
            }
            if (passage_)
            {
                passage_->Feed(chunk.points);
                status_.passage_monitor = passage_->Active();
            }
        }

        void Push(SensorChunk chunk)
        {
            size_t waiting = 0;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                queue_.push(std::move(chunk));
                if (queue_.size() >= kBacklogWarnChunks && !backlog_warned_)
                {
                    backlog_warned_ = true;
                    waiting = queue_.size();
                }
            }
            cv_.notify_one();
            if (waiting)
                events_.OnWarning({WarningKind::StorageSlow, "WARNING: the storage is " + std::to_string(waiting) +
                                                                 " chunks behind the sensor; the recording is held in memory."});
        }

        void StopSensorQuietly()
        {
            try
            {
                sensor_.Stop();
            }
            catch (...)
            {
            }
        }

        // Runs once the storage is open.
        void WriterLoop()
        {
            try
            {
                while (true)
                {
                    SensorChunk chunk;
                    {
                        std::unique_lock<std::mutex> lock(mutex_);
                        cv_.wait(lock, [&] { return !queue_.empty() || !capturing_; });
                        if (queue_.empty() && !capturing_)
                            break;
                        chunk = std::move(queue_.front());
                        queue_.pop();
                    }
                    storage_.Append(chunk);
                    std::string why;
                    if (!low_space_ && !storage_.HasRoom(why))
                    {
                        low_space_ = true;
                        events_.OnWarning({WarningKind::StorageLowSpace,
                                           "WARNING: " + why + "; the recording was stopped and is being saved."});
                    }
                }
                writer_ok_ = storage_.Close();
            }
            catch (const std::exception &e)
            {
                WriterFailed(e.what());
            }
            catch (...)
            {
                WriterFailed("unknown exception");
            }
        }

        // An exception in the storage: stop the capture, still try to finish
        // what was written (whatever is left behind is recovered on the next start).
        void WriterFailed(const std::string &what)
        {
            writer_failed_ = true;
            writer_ok_ = false;
            events_.OnWarning({WarningKind::StorageFailed, "ERROR: writing the recording failed: " + what});
            try
            {
                storage_.Close();
            }
            catch (...)
            {
            }
        }

        static RecordingSummary Summary(const ImuTimeline &t)
        {
            RecordingSummary s;
            s.mode = t.ActiveMode();
            s.decision = t.Decision();
            s.stats = t.GetStats();
            s.clocks = t.MeasureClocks();
            return s;
        }
    };
}
