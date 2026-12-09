#pragma once

#include "application/ports/lidar_sensor.h"

#include <array>
#include <chrono>
#include <mutex>
#include <optional>
#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

// The Mid-360S's own status (openspec livox-diagnostics): what the sensor
// pushes about once a second (cmd 0x0102, port 56200) and what
// QueryLivoxLidarInternalInfo answers. Pure: no SDK header, so the parsing,
// the HMS table and the texts are tested without hardware
// (tests/adapters/livox_mid360s/test_livox_health.cpp).
namespace dlidar::livox
{
    struct LivoxStatus
    {
        std::optional<uint32_t> work_state;     // 0x8006 cur_work_state (protocol "LiDAR Working Status")
        std::optional<int32_t> core_temp_centi; // 0x8007 core_temp, 0.01 C
        std::optional<uint32_t> diag_status;    // 0x800E lidar_diag_status (4 bits per module)
        std::optional<std::array<uint32_t, 8>> hms; // 0x8011 hms_code: ID << 16 | level, 0 = none
    };

    // The SDK's status JSON (ParseLidarStateInfo::LivoxLidarStateInfoToJson of
    // the pinned Livox-SDK2): reads cur_work_state, core_temp,
    // lidar_diag_status and hms_code (8 numbers). False, with `out`
    // unspecified, for anything else: not one complete object, a bad number,
    // a wrong array length, or none of those keys.
    bool ParseStatusJson(const char *json, LivoxStatus &out);

    // The key-value list of a QueryLivoxLidarInternalInfo answer: `param_num`
    // entries of key (u16), length (u16), value, little-endian. False if it
    // runs past `size` or holds none of the keys above.
    bool ParseInternalInfo(const uint8_t *data, size_t size, uint16_t param_num, LivoxStatus &out);

    // Mid-360 work states: "sampling", "idle", "error", ... ("state 7" if unknown).
    std::string WorkStateName(uint32_t state);
    // One code: "fatal 0x0116 abnormal external voltage: check the external
    // voltage (battery, cable)", or "error 0x0abc (not in Livox's table)".
    std::string DescribeCode(uint32_t code);
    // The whole status in one line, without a prefix: "Mid-360S state error,
    // core 55.86 C; fatal 0x0116 ...; warning 0x0401 ...", or "..., no fault codes".
    std::string DescribeStatus(const LivoxStatus &status);
    // 0 none, 1 info, 2 warning, 3 error (also the error work state), 4 fatal.
    int HighestLevel(const LivoxStatus &status);

    // The latest status, the journal lines it gives and the port's health
    // reading. Thread-safe: Update() runs on the SDK's thread, Health() on the
    // capture thread.
    class LivoxHealthTracker
    {
    public:
        // Takes a status (keys it lacks keep their last value). Returns the
        // journal line when the work state or the set of non-zero codes
        // changed, or for the first status: "ERROR: " while an error/fatal code
        // or the error state is held, "WARNING: " for a warning code that is
        // new in it, else no prefix. Health(): `fault` (an error/fatal code or
        // the error state; `generation` counts new ones up) and `warning` (a
        // warning code other than the journal-only 0x0401;
        // `warning_generation` counts new ones up).
        // `now`: when it arrived (host steady clock).
        std::optional<std::string> Update(const LivoxStatus &status,
                                          std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());
        // None before the first status and once none has come for kStale
        // (cable out, power off): the sensor's state is unknown then.
        std::optional<SensorHealth> Health(std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now()) const;
        // The work state of a status not older than kStale.
        std::optional<uint32_t> WorkState(std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now()) const;
        bool HasStatus() const;

        static constexpr std::chrono::seconds kStale{5};

    private:
        mutable std::mutex mutex_;
        bool has_ = false;
        std::chrono::steady_clock::time_point at_{};
        LivoxStatus status_;
        std::vector<uint32_t> codes_; // non-zero, sorted
        SensorHealth health_;
    };
}
