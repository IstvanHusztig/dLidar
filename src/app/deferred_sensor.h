#pragma once

#include "application/ports/lidar_sensor.h"

#include <functional>
#include <memory>
#include <utility>

// Open hardware on the recording worker, never during service startup. Each
// recording gets a fresh SDK connection, including after a failed start or a
// sensor/network restart. Keep the stopped adapter until the next Prepare:
// finalization still reads its buffered packet diagnostics after Stop().
class DeferredSensor : public dlidar::LidarSensor
{
public:
    // Opens the sensor; on failure nullptr, with the reason in `why` if known
    // (as LidarSensor::StartFailure()).
    using Open = std::function<std::unique_ptr<dlidar::LidarSensor>(std::string &why)>;
    explicit DeferredSensor(Open open) : open_(std::move(open)) {}

    bool Prepare(const dlidar::StopToken &stop) override
    {
        Stop();
        sensor_.reset();
        last_health_.reset();
        start_failure_.clear();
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
    std::optional<dlidar::SensorHealth> Health() override { return sensor_ ? sensor_->Health() : last_health_; }
    std::string StartFailure() override { return sensor_ ? sensor_->StartFailure() : start_failure_; }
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
};
