#pragma once

#include "application/ports/device_events.h"
#include "application/ports/log_reader.h"
#include "application/remote/device_api.h"
#include "application/remote/scans.h"
#include "application/remote/wifi_setup.h"

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// The phone protocol v1 on the wire (docs/phone-protocol.md): one compact
// UTF-8 JSON object per line. Every Encode* returns one message ending in
// "\n" with no raw newline inside, at most kMaxMessageBytes. nlohmann/json is
// used only in protocol_codec.cpp.
namespace dlidar::phone
{
    const size_t kMaxRequestBytes = 4096;  // including the "\n"
    const size_t kMaxMessageBytes = 16384; // including the "\n"
    const int64_t kMaxId = 2147483647;

    // Error codes (specs/phone-api).
    extern const char *const kBadRequest;
    extern const char *const kUnknownCommand;
    extern const char *const kUnsupportedVersion;
    extern const char *const kTooLarge;
    extern const char *const kTooManyClients;
    extern const char *const kBusy; // not now: the last recording is being saved
    extern const char *const kUnavailable; // log.get: the log cannot be read
    extern const char *const kNotFound; // scans.rename / scans.delete: no such folder
    extern const char *const kExists;   // scans.rename: the new name is taken

    struct Request
    {
        int64_t id = 0;
        std::string cmd;
        std::string args_json = "{}"; // the args object, compact (decoded by the command)
    };

    struct DecodeError
    {
        std::optional<int64_t> id; // empty: no valid id could be read ("id":null)
        std::string code;
        std::string message;
    };

    // The argument names a command accepts, or null if the command is unknown.
    using ArgNames = std::function<const std::vector<std::string> *(const std::string &cmd)>;

    // Decodes one line (without its "\n"). Never throws. False with `error`
    // set: not JSON or not an object, `id` missing or not an integer in
    // 0..kMaxId, `v` missing or not an integer, `v` not 1
    // (unsupported_version), `cmd` missing or not a string, `args` not an
    // object, an unknown command, an argument the command does not define.
    bool DecodeRequest(std::string_view line, const ArgNames &arg_names, Request &request, DecodeError &error);

    std::string EncodeError(std::optional<int64_t> id, const std::string &code, const std::string &message);
    std::string EncodeError(const DecodeError &error); // unsupported_version carries "supported":[1]

    std::string EncodeHello(int64_t id, const std::vector<std::string> &commands, const std::vector<std::string> &events);
    // `sensor`: the latest sensor status, `system` the latest system health;
    // null if none came yet.
    std::string EncodeStatus(int64_t id, const StatusView &status, const std::vector<DeviceWarning> &warnings,
                             const std::optional<RecordingSummary> &summary,
                             const std::optional<SensorStatus> &sensor = std::nullopt,
                             const std::optional<SystemHealth> &system = std::nullopt);
    std::string EncodeInfo(int64_t id, const DeviceInfo &info);
    // recording.start / recording.stop: {"accepted":…,"state":…} (busy is an
    // error, EncodeError with kBusy).
    std::string EncodeCommandResult(int64_t id, bool accepted, DeviceState state_seen);
    // system.shutdown: {"accepted":…} (openspec phone-shutdown).
    std::string EncodeShutdownResult(int64_t id, bool accepted);

    // Events: `dropped` > 0 adds "dropped".
    std::string EncodeStateEvent(uint64_t seq, uint64_t dropped, const DeviceStatus &status);
    std::string EncodeWarningEvent(uint64_t seq, uint64_t dropped, const DeviceWarning &warning);
    std::string EncodeProgressEvent(uint64_t seq, uint64_t dropped, int chunks, uint64_t points,
                                    std::optional<double> rec_t = std::nullopt);
    std::string EncodeSummaryEvent(uint64_t seq, uint64_t dropped, const RecordingSummary &summary);
    // The sensor's connection and own state (openspec scanner-recovery).
    std::string EncodeSensorEvent(uint64_t seq, uint64_t dropped, const SensorStatus &sensor);
    // The computer's temperature and fan (openspec system-health).
    std::string EncodeSystemEvent(uint64_t seq, uint64_t dropped, const SystemHealth &system);
    // The later result of request `op` (specs/phone-api "Results that come
    // later"): `result_json` is the compact result object.
    std::string EncodeResultEvent(uint64_t seq, uint64_t dropped, int64_t op, const std::string &result_json);
    std::string EncodeResultEvent(uint64_t seq, uint64_t dropped, int64_t op, const std::string &code,
                                  const std::string &message);


    // wifi.connect and wifi.status (openspec phone-link-wifi). The password
    // is in no encoded message and no error text.
    struct WifiConnectArgs
    {
        std::optional<std::string> ssid, security, psk; // empty: not sent
    };
    // False with `message` set when an argument is not a string.
    bool DecodeWifiConnectArgs(const Request &request, WifiConnectArgs &args, std::string &message);

    std::optional<WifiSecurity> WifiSecurityFromName(const std::string &name); // wpa2-psk, wpa3-sae, open
    const char *WifiSecurityName(WifiSecurity security);
    const char *WifiOutcomeName(WifiOutcome outcome); // connected, or the result's error code
    const char *WifiStateName(WifiState state);       // connected, connecting, disconnected, unavailable

    std::string EncodeWifiAccepted(int64_t id, std::chrono::seconds timeout); // {"accepted":true,"timeout_s":…}
    std::string EncodeWifiStatus(int64_t id, const WifiStatusView &status);
    // The result event of the wifi.connect `op` for network `ssid`.
    std::string EncodeWifiResultEvent(uint64_t seq, uint64_t dropped, int64_t op, const std::string &ssid,
                                      const WifiResult &result);

    // log.get (openspec phone-link-logs, design D2, D5).
    const int kDefaultLogLimit = 50;
    const int kMaxLogLimit = 200;
    // `before` a string, `limit` an integer 1..kMaxLogLimit, `level` info,
    // warning or error. False with `message` naming the argument.
    bool DecodeLogGetArgs(const Request &request, LogQuery &query, std::string &message);

    const char *LogLevelName(LogLevel level);    // info, warning, error
    const char *LogSourceName(LogSource source); // dlidar, system

    // {"entries":[…],"more":…}: the page's entries in order, as many as fit
    // kMaxMessageBytes; when it stops early, `more` is the cursor of the last
    // entry kept.
    std::string EncodeLogPage(int64_t id, const LogPage &page);

    // scans.list (openspec phone-scans): `before` a string, `limit` an
    // integer 1..Scans::kMaxLimit (default Scans::kDefaultLimit).
    bool DecodeScansListArgs(const Request &request, ScanQuery &query, std::string &message);
    // scans.rename / scans.delete: the string arguments `names` (all required).
    bool DecodeStringArgs(const Request &request, const std::vector<std::string> &names,
                          std::vector<std::string> &values, std::string &message);
    // {"scans":[{"name","modified","bytes","recording"}],"more"}: the most
    // entries that fit kMaxMessageBytes; when it stops early, `more` is the
    // cursor of the last entry sent. `active`: the folder being recorded.
    std::string EncodeScanPage(int64_t id, const ScanPage &page, const std::optional<std::string> &active);
    // scans.summary (openspec scans-summary): {"summary": {imu_mode, decision,
    // imu_in, imu_out, lost_samples} | null, "events": [{t, level, kind, text,
    // passage?}], "events_recorded", "truncated"?}: the events in the order
    // raised while the answer fits kMaxMessageBytes; `truncated` counts the
    // ones left out (only when some are).
    std::string EncodeScanSummary(int64_t id, const ScanSummary &summary);
    // A command that has nothing to report: {"id":N,"ok":true,"result":{}}.
    std::string EncodeEmptyResult(int64_t id);
}
