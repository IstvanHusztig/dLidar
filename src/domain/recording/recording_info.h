#pragma once

#include <array>
#include <cstdio>
#include <optional>
#include <stdint.h>
#include <string>

namespace dlidar
{
    // Version of what a recording contains (docs/recording-format.md). Written
    // to timingNNNN.json and the LAZ generating_software. 1: everything before
    // the LAZ extra bytes; 2: LAZ extra bytes, packetstateNNNN.tsv, sensor
    // versions in timingNNNN.json; 3: the sensor that recorded it (sensor_model,
    // the IMU position, the LAZ system identifier, per-sensor extra-byte
    // descriptions); 4: the Mid-360S confidence diagnostics
    // (point_confidence_filter in timingNNNN.json, the appended packetstate
    // columns); 5: blind passages (eventsNNNN.tsv, passageNNNN.tsv, the
    // blind_passage settings in timingNNNN.json); 6: every warning of the
    // recording in eventsNNNN.tsv (the appended level and text columns).
    const int kRecordingFormatVersion = 6;

    // Sensor and software versions of a recording, added to timingNNNN.json.
    struct RecordingInfo
    {
        std::string sensor_model = "unknown"; // RecordingProfile::sensor_model
        // The IMU's position relative to the LiDAR origin in m: the sensor gives
        // it in its own frame, the recording has it in the output frame (after
        // the mount). Unset if the sensor does not know it.
        std::optional<std::array<float, 3>> imu_position_m;
        std::string lidar_firmware_version = "unknown";
        std::string lidar_hardware_version = "unknown";
        std::string sdk_version = "unknown";
        int64_t work_mode = -1;
        std::string point_confidence_filter; // empty for sensors without tagged confidence
        std::string blind_passage;           // JSON object of the detector's settings (format 5), empty: none
    };

    inline std::string JsonEscape(const std::string &v)
    {
        std::string e;
        for (char ch : v)
        {
            if (ch == '"' || ch == '\\')
                e += '\\';
            if ((unsigned char)ch >= 0x20)
                e += ch;
        }
        return e;
    }

    // Adds the recording keys at the top of a timing report ("{\n...}").
    inline std::string AddRecordingInfo(const std::string &report, const RecordingInfo &info)
    {
        if (report.compare(0, 2, "{\n") != 0)
            return report;
        std::string keys = "  \"recording_format_version\": " + std::to_string(kRecordingFormatVersion) + ",\n" +
                           "  \"sensor_model\": \"" + JsonEscape(info.sensor_model) + "\",\n";
        if (info.imu_position_m)
        {
            char pos[128];
            snprintf(pos, sizeof pos, "  \"imu_position_m\": [%.5f, %.5f, %.5f],\n", (double)(*info.imu_position_m)[0],
                     (double)(*info.imu_position_m)[1], (double)(*info.imu_position_m)[2]);
            keys += pos;
        }
        keys += "  \"lidar_firmware_version\": \"" + JsonEscape(info.lidar_firmware_version) + "\",\n" +
                           "  \"lidar_hardware_version\": \"" + JsonEscape(info.lidar_hardware_version) + "\",\n" +
                           "  \"sdk_version\": \"" + JsonEscape(info.sdk_version) + "\",\n" +
                           "  \"work_mode\": " + std::to_string(info.work_mode) + ",\n";
        if (!info.point_confidence_filter.empty())
            keys += "  \"point_confidence_filter\": \"" + JsonEscape(info.point_confidence_filter) + "\",\n";
        if (!info.blind_passage.empty())
            keys += "  \"blind_passage\": " + info.blind_passage + ",\n";
        return "{\n" + keys + report.substr(2);
    }
}
