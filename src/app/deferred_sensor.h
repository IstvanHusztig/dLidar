#pragma once

#include "application/ports/lidar_sensor.h"

#include <chrono>
#include <functional>
#include <memory>
#include <utility>

// Open hardware on the recording worker, never during service startup. Each
// recording gets a fresh SDK connection, including after a failed start or a
// sensor/network restart. Keep the stopped adapter until the next Prepare:
// finalization still reads its buffered packet diagnostics after Stop().
// With `watch` (the service, openspec scanner-recovery), Watch() keeps a
// connection between recordings so the sensor's state stays known: it opens
// one if there is none (again after kRetry when that fails) and passes Watch()
// on. Once a sensor has reported its health, a connection without a report for
// kSilent is dropped (the cause says so) and reopened after kRetry.
class DeferredSensor : public dlidar::LidarSensor
{
public:
    // Opens the sensor; on failure nullptr, with the reason in `why` if known
    // (as LidarSensor::StartFailure()).
    using Open = std::function<std::unique_ptr<dlidar::LidarSensor>(std::string &why)>;
    explicit DeferredSensor(Open open, bool watch = false) : open_(std::move(open)), watch_(watch) {}

    static constexpr std::chrono::seconds kRetry{15};
    static constexpr std::chrono::seconds kSilent{5};

    void Watch() override { WatchAt(std::chrono::steady_clock::now()); }

    // Watch() at `now` (tests).
    void WatchAt(std::chrono::steady_clock::time_point now)
    {
        if (!watch_)
            return;
        if (sensor_)
        {
            if (sensor_->Health())
            {
                reports_ = true;
                last_seen_ = now;
                start_failure_.clear();
                sensor_->Watch();
                return;
            }
            if (!reports_ || now - last_seen_ < kSilent)
            {
                sensor_->Watch();
                return;
            }
            // No status: the link or the sensor is gone. Reconnect.
            Stop();
            sensor_.reset();
            last_health_.reset();
            start_failure_ = "the sensor sends no status: check its power and its Ethernet cable.";
            next_open_ = now + kRetry;
            return;
        }
        // A failed start's report has been read by now: no longer current.
        last_health_.reset();
        if (now < next_open_)
            return;
        std::string why;
        sensor_ = open_(why);
        if (!sensor_)
        {
            start_failure_ = why.empty() ? std::string("the sensor could not be opened.") : why;
            next_open_ = now + kRetry;
            return;
        }
        stopped_ = true; // not prepared: nothing to stop
        last_seen_ = now;
        // Keeps the last cause until the new connection reports.
        sensor_->Watch();
    }

    bool Prepare(const dlidar::StopToken &stop) override
    {
        Stop();
        sensor_.reset();
        last_health_.reset();
        start_failure_.clear();
        next_open_ = std::chrono::steady_clock::now() + kSilent; // a failed start reconnects after a pause
        if (stop.StopRequested())
            return true;
        sensor_ = open_(start_failure_);
        if (!sensor_)
            return false;
        stopped_ = false;
        if (sensor_->Prepare(stop))
            return true;
        Stop();
        // The sensor goes, its last health report stays: the start error names it.
        last_health_ = sensor_->Health();
        start_failure_ = sensor_->StartFailure();
        sensor_.reset();
        next_open_ = std::chrono::steady_clock::now() + kSilent;
        return false;
    }

    dlidar::SensorInfo Info() override { return sensor_->Info(); }
    dlidar::Polled Poll() override { return sensor_->Poll(); }
    void TakeImu(std::vector<dlidar::ImuReading> &out) override { sensor_->TakeImu(out); }
    const dlidar::PointPacketInfo &Points() const override { return sensor_->Points(); }
    void ConvertPoints(int64_t zero_ns, const dlidar::PointFilter &filter,
                       std::vector<dlidar::PointRecord> &out) override
    {
        sensor_->ConvertPoints(zero_ns, filter, out);
    }
    std::optional<float> LensDirtiness() override { return sensor_->LensDirtiness(); }
    dlidar::PacketDiagnostics *Diagnostics() override { return sensor_->Diagnostics(); }
    std::optional<dlidar::SensorHealth> Health() override
    {
        if (!sensor_)
            return last_health_;
        std::optional<dlidar::SensorHealth> h = sensor_->Health();
        if (h)
        {
            // Seen during a recording too: a later silence is then noticed.
            reports_ = true;
            last_seen_ = std::chrono::steady_clock::now();
        }
        return h;
    }
    std::string StartFailure() override
    {
        if (!sensor_)
            return start_failure_;
        std::string why = sensor_->StartFailure();
        // A watch connection that has not reported yet keeps the last cause.
        return why.empty() && stopped_ && !sensor_->Health() ? start_failure_ : why;
    }
    void Stop() override
    {
        if (sensor_ && !stopped_)
        {
            stopped_ = true;
            sensor_->Stop();
        }
    }

private:
    Open open_;
    std::unique_ptr<dlidar::LidarSensor> sensor_;
    bool stopped_ = true;
    std::optional<dlidar::SensorHealth> last_health_;
    std::string start_failure_;
    bool watch_ = false;
    bool reports_ = false; // a sensor has reported its health
    std::chrono::steady_clock::time_point next_open_{};
    std::chrono::steady_clock::time_point last_seen_{};
};
