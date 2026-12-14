#include "adapters/phone/protocol_codec.h"

#include <nlohmann/json.hpp>

namespace dlidar::phone
{
    using Json = nlohmann::ordered_json; // keys in the order written

    const char *const kBadRequest = "bad_request";
    const char *const kUnknownCommand = "unknown_command";
    const char *const kUnsupportedVersion = "unsupported_version";
    const char *const kTooLarge = "too_large";
    const char *const kTooManyClients = "too_many_clients";
    const char *const kBusy = "busy";
    const char *const kUnavailable = "unavailable";
    const char *const kNotFound = "not_found";
    const char *const kExists = "exists";

    namespace
    {
        // Longest text fields, so every message stays under kMaxMessageBytes
        // (status.get carries up to 16 warnings).
        const size_t kMaxWarningText = 512;
        const size_t kMaxText = 1024;

        // Cut at `max` bytes without splitting a UTF-8 sequence.
        std::string Clip(const std::string &s, size_t max)
        {
            if (s.size() <= max)
                return s;
            size_t n = max;
            while (n > 0 && ((unsigned char)s[n] & 0xC0) == 0x80)
                n--;
            return s.substr(0, n);
        }

        // Compact, UTF-8 (invalid bytes replaced, never throws); JSON escapes
        // every newline inside strings, so the only raw "\n" is the end.
        std::string Line(const Json &j)
        {
            return j.dump(-1, ' ', false, Json::error_handler_t::replace) + "\n";
        }

        Json StatusFields(const DeviceStatus &s)
        {
            Json j;
            j["state"] = StateName(s.state);
            j["chunks"] = s.chunks;
            j["points"] = s.points;
            j["last_ok"] = s.last_ok;
            j["location"] = Clip(s.location, kMaxText);
            return j;
        }

        Json PassageFields(const PassageEvent &e)
        {
            Json j;
            j["t"] = e.t;
            j["decided_t"] = e.decided_t;
            j["since"] = e.since;
            j["axis"] = {e.axis[0], e.axis[1], e.axis[2]};
            j["reading"] = e.reading;
            j["value"] = e.value;
            j["l_min"] = e.l_min;
            j["ratio"] = e.ratio;
            if (!e.start)
                j["duration"] = e.duration;
            if (!e.note.empty())
                j["note"] = e.note;
            return j;
        }

        Json WarningFields(const DeviceWarning &w)
        {
            Json j;
            j["kind"] = WarningKindName(w.kind);
            j["text"] = Clip(w.text, kMaxWarningText);
            if (w.passage)
                j["passage"] = PassageFields(*w.passage);
            return j;
        }

        // {"connected", "state", "fault", "warning", "text", "cause"}: state
        // and text null while unknown, cause null while connected.
        Json SensorFields(const SensorStatus &s)
        {
            Json j;
            j["connected"] = s.connected;
            const SensorHealth *h = s.health ? &*s.health : nullptr;
            j["state"] = h && !h->state.empty() ? Json(h->state) : Json(nullptr);
            j["fault"] = h && h->fault;
            j["warning"] = h && h->warning;
            j["text"] = h ? Json(Clip(h->text, 1024)) : Json(nullptr);
            j["core_temp_c"] = h && h->core_temp_c ? Json(*h->core_temp_c) : Json(nullptr);
            j["cause"] = s.connected || s.cause.empty() ? Json(nullptr) : Json(Clip(s.cause, 1024));
            return j;
        }

        // {"cpu_temp_c", "fan_percent", "fan_rpm", "fan_stopped"}: null where
        // the computer does not offer the value.
        Json SystemFields(const SystemHealth &h)
        {
            Json j;
            j["cpu_temp_c"] = h.cpu_temp_c ? Json(*h.cpu_temp_c) : Json(nullptr);
            j["fan_percent"] = h.fan_percent ? Json(*h.fan_percent) : Json(nullptr);
            j["fan_rpm"] = h.fan_rpm ? Json(*h.fan_rpm) : Json(nullptr);
            j["fan_stopped"] = h.fan_stopped ? Json(*h.fan_stopped) : Json(nullptr);
            return j;
        }

        Json SummaryFields(const RecordingSummary &r)
        {
            Json j;
            j["imu_mode"] = ImuTimeline::ModeName(r.mode);
            j["decision"] = Clip(r.decision, kMaxText);
            j["imu_in"] = r.stats.imu_in;
            j["imu_out"] = r.stats.imu_out;
            j["lost_samples"] = r.stats.lost_samples;
            return j;
        }

        Json Response(int64_t id, Json result)
        {
            Json j;
            j["id"] = id;
            j["ok"] = true;
            j["result"] = std::move(result);
            return j;
        }

        Json Event(const char *name, uint64_t seq, uint64_t dropped)
        {
            Json j;
            j["event"] = name;
            j["seq"] = seq;
            if (dropped > 0)
                j["dropped"] = dropped;
            return j;
        }

        // An integer in [lo, hi], whatever JSON number type it was read as.
        bool IntegerIn(const Json &v, int64_t lo, int64_t hi, int64_t &out)
        {
            if (v.is_number_unsigned())
            {
                uint64_t u = v.get<uint64_t>();
                if (u > (uint64_t)hi)
                    return false;
                out = (int64_t)u;
                return out >= lo;
            }
            if (v.is_number_integer())
            {
                out = v.get<int64_t>();
                return out >= lo && out <= hi;
            }
            return false;
        }
    }

    bool DecodeRequest(std::string_view line, const ArgNames &arg_names, Request &request, DecodeError &error)
    {
        error = DecodeError();
        auto fail = [&](const char *code, std::string message) {
            error.code = code;
            error.message = std::move(message);
            return false;
        };
        Json j = Json::parse(line.begin(), line.end(), nullptr, false);
        if (j.is_discarded())
            return fail(kBadRequest, "not valid JSON");
        if (!j.is_object())
            return fail(kBadRequest, "a request must be a JSON object");

        auto id = j.find("id");
        int64_t id_value = 0;
        if (id == j.end() || !IntegerIn(*id, 0, kMaxId, id_value))
            return fail(kBadRequest, "\"id\" must be an integer from 0 to 2147483647");
        error.id = id_value;

        auto v = j.find("v");
        int64_t version = 0;
        if (v == j.end() || !IntegerIn(*v, INT64_MIN, INT64_MAX, version))
            return fail(kBadRequest, "\"v\" (the protocol version) must be an integer");
        if (version != kProtocolVersion)
            return fail(kUnsupportedVersion, "protocol version " + std::to_string(version) + " is not supported");

        auto cmd = j.find("cmd");
        if (cmd == j.end() || !cmd->is_string())
            return fail(kBadRequest, "\"cmd\" must be a string");
        std::string name = cmd->get<std::string>();

        Json args = Json::object();
        auto a = j.find("args");
        if (a != j.end())
        {
            if (!a->is_object())
                return fail(kBadRequest, "\"args\" must be an object");
            args = *a;
        }

        const std::vector<std::string> *known = arg_names(name);
        if (!known)
            return fail(kUnknownCommand, "unknown command \"" + Clip(name, 64) + "\"");
        for (auto it = args.begin(); it != args.end(); ++it)
        {
            bool ok = false;
            for (const std::string &k : *known)
                ok = ok || k == it.key();
            if (!ok)
                return fail(kBadRequest, "unknown argument \"" + Clip(it.key(), 64) + "\" for " + name);
        }

        request.id = id_value;
        request.cmd = std::move(name);
        request.args_json = args.dump(-1, ' ', false, Json::error_handler_t::replace);
        return true;
    }

    std::string EncodeError(std::optional<int64_t> id, const std::string &code, const std::string &message)
    {
        Json j;
        j["id"] = id ? Json(*id) : Json(nullptr);
        j["ok"] = false;
        j["error"]["code"] = code;
        j["error"]["message"] = Clip(message, kMaxText);
        if (code == kUnsupportedVersion)
            j["error"]["supported"] = Json::array({kProtocolVersion});
        return Line(j);
    }

    std::string EncodeError(const DecodeError &error) { return EncodeError(error.id, error.code, error.message); }

    std::string EncodeHello(int64_t id, const std::vector<std::string> &commands, const std::vector<std::string> &events)
    {
        Json r;
        r["protocol"] = kProtocolVersion;
        r["server"] = "dLidar";
        r["commands"] = commands;
        r["events"] = events;
        r["limits"]["max_request_bytes"] = kMaxRequestBytes;
        r["limits"]["max_message_bytes"] = kMaxMessageBytes;
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeStatus(int64_t id, const StatusView &status, const std::vector<DeviceWarning> &warnings,
                             const std::optional<RecordingSummary> &summary, const std::optional<SensorStatus> &sensor,
                             const std::optional<SystemHealth> &system)
    {
        Json r = StatusFields(status.status);
        r["free_bytes"] = status.free_bytes ? Json(*status.free_bytes) : Json(nullptr);
        r["warnings"] = Json::array();
        for (const DeviceWarning &w : warnings)
            r["warnings"].push_back(WarningFields(w));
        r["summary"] = summary ? SummaryFields(*summary) : Json(nullptr);
        r["rec_t"] = status.status.rec_t ? Json(*status.status.rec_t) : Json(nullptr);
        r["blind_passage"] = status.blind_passage ? PassageFields(*status.blind_passage) : Json(nullptr);
        r["blind_passage_monitor"] = status.status.passage_monitor;
        r["sensor"] = sensor ? SensorFields(*sensor) : Json(nullptr);
        r["system"] = system ? SystemFields(*system) : Json(nullptr);
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeCommandResult(int64_t id, bool accepted, DeviceState state_seen)
    {
        Json r;
        r["accepted"] = accepted;
        r["state"] = StateName(state_seen);
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeShutdownResult(int64_t id, bool accepted)
    {
        Json r;
        r["accepted"] = accepted;
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeInfo(int64_t id, const DeviceInfo &info)
    {
        Json r;
        r["version"] = Clip(info.version, 256);
        r["sensor"] = info.sensor;
        r["sensor_model"] = info.sensor_model;
        r["recording_format"] = info.recording_format;
        r["protocol"] = kProtocolVersion;
        if (!info.hostname.empty())
            r["hostname"] = Clip(info.hostname, 64);
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeStateEvent(uint64_t seq, uint64_t dropped, const DeviceStatus &status)
    {
        Json j = Event("state", seq, dropped);
        j["data"] = StatusFields(status);
        return Line(j);
    }

    std::string EncodeWarningEvent(uint64_t seq, uint64_t dropped, const DeviceWarning &warning)
    {
        Json j = Event("warning", seq, dropped);
        j["data"] = WarningFields(warning);
        return Line(j);
    }

    std::string EncodeProgressEvent(uint64_t seq, uint64_t dropped, int chunks, uint64_t points, std::optional<double> rec_t)
    {
        Json j = Event("progress", seq, dropped);
        j["data"]["chunks"] = chunks;
        j["data"]["points"] = points;
        j["data"]["rec_t"] = rec_t ? Json(*rec_t) : Json(nullptr);
        return Line(j);
    }

    std::string EncodeSummaryEvent(uint64_t seq, uint64_t dropped, const RecordingSummary &summary)
    {
        Json j = Event("summary", seq, dropped);
        j["data"] = SummaryFields(summary);
        return Line(j);
    }

    std::string EncodeSensorEvent(uint64_t seq, uint64_t dropped, const SensorStatus &sensor)
    {
        Json j = Event("sensor", seq, dropped);
        j["data"] = SensorFields(sensor);
        return Line(j);
    }

    std::string EncodeSystemEvent(uint64_t seq, uint64_t dropped, const SystemHealth &system)
    {
        Json j = Event("system", seq, dropped);
        j["data"] = SystemFields(system);
        return Line(j);
    }

    std::string EncodeResultEvent(uint64_t seq, uint64_t dropped, int64_t op, const std::string &result_json)
    {
        Json j = Event("result", seq, dropped);
        j["op"] = op;
        j["ok"] = true;
        Json result = Json::parse(result_json, nullptr, false);
        j["result"] = result.is_object() ? result : Json::object();
        return Line(j);
    }

    std::string EncodeResultEvent(uint64_t seq, uint64_t dropped, int64_t op, const std::string &code,
                                  const std::string &message)
    {
        Json j = Event("result", seq, dropped);
        j["op"] = op;
        j["ok"] = false;
        j["error"]["code"] = code;
        j["error"]["message"] = Clip(message, kMaxText);
        return Line(j);
    }

    bool DecodeWifiConnectArgs(const Request &request, WifiConnectArgs &args, std::string &message)
    {
        args = WifiConnectArgs();
        Json j = Json::parse(request.args_json, nullptr, false);
        if (!j.is_object())
        {
            message = "\"args\" must be an object";
            return false;
        }
        const std::pair<const char *, std::optional<std::string> *> fields[] = {
            {"ssid", &args.ssid}, {"security", &args.security}, {"psk", &args.psk}};
        for (const auto &f : fields)
        {
            auto it = j.find(f.first);
            if (it == j.end())
                continue;
            if (!it->is_string())
            {
                message = std::string("\"") + f.first + "\" must be a string";
                return false;
            }
            *f.second = it->get<std::string>();
        }
        return true;
    }

    std::optional<WifiSecurity> WifiSecurityFromName(const std::string &name)
    {
        for (WifiSecurity s : {WifiSecurity::Wpa2Psk, WifiSecurity::Wpa3Sae, WifiSecurity::Open})
            if (name == WifiSecurityName(s))
                return s;
        return std::nullopt;
    }

    const char *WifiSecurityName(WifiSecurity security)
    {
        switch (security)
        {
        case WifiSecurity::Open: return "open";
        case WifiSecurity::Wpa2Psk: return "wpa2-psk";
        case WifiSecurity::Wpa3Sae: return "wpa3-sae";
        }
        return "unknown";
    }

    const char *WifiOutcomeName(WifiOutcome outcome)
    {
        switch (outcome)
        {
        case WifiOutcome::Connected: return "connected";
        case WifiOutcome::WrongPassword: return "wrong_password";
        case WifiOutcome::NotFound: return "not_found";
        case WifiOutcome::Timeout: return "timeout";
        case WifiOutcome::Failed: return "failed";
        }
        return "failed";
    }

    const char *WifiStateName(WifiState state)
    {
        switch (state)
        {
        case WifiState::Unavailable: return "unavailable";
        case WifiState::Disconnected: return "disconnected";
        case WifiState::Connecting: return "connecting";
        case WifiState::Connected: return "connected";
        }
        return "unavailable";
    }

    std::string EncodeWifiAccepted(int64_t id, std::chrono::seconds timeout)
    {
        Json r;
        r["accepted"] = true;
        r["timeout_s"] = timeout.count();
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeWifiStatus(int64_t id, const WifiStatusView &status)
    {
        auto text_or_null = [](const std::string &s) { return s.empty() ? Json(nullptr) : Json(Clip(s, 64)); };
        Json r;
        r["state"] = WifiStateName(status.link.state);
        r["ssid"] = text_or_null(status.link.ssid);
        r["ip"] = text_or_null(status.link.ip);
        if (status.last)
        {
            r["last"]["ssid"] = Clip(status.last->ssid, 64);
            r["last"]["result"] = status.last->outcome ? WifiOutcomeName(*status.last->outcome) : "pending";
        }
        else
            r["last"] = nullptr;
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeWifiResultEvent(uint64_t seq, uint64_t dropped, int64_t op, const std::string &ssid,
                                      const WifiResult &result)
    {
        Json j = Event("result", seq, dropped);
        j["op"] = op;
        j["ok"] = result.outcome == WifiOutcome::Connected;
        if (result.outcome == WifiOutcome::Connected)
        {
            j["result"]["ssid"] = Clip(ssid, 64);
            j["result"]["ip"] = result.ip.empty() ? Json(nullptr) : Json(Clip(result.ip, 64));
            return Line(j);
        }
        std::string message = result.message;
        if (message.empty())
            switch (result.outcome)
            {
            case WifiOutcome::WrongPassword: message = "the network rejected the password"; break;
            case WifiOutcome::NotFound: message = "the network was not found"; break;
            case WifiOutcome::Timeout: message = "the network did not answer in time"; break;
            default: message = "the Wi-Fi join failed"; break;
            }
        j["error"]["code"] = WifiOutcomeName(result.outcome);
        j["error"]["message"] = Clip(message, kMaxText);
        return Line(j);
    }

    bool DecodeLogGetArgs(const Request &request, LogQuery &query, std::string &message)
    {
        query = LogQuery();
        query.limit = kDefaultLogLimit;
        Json j = Json::parse(request.args_json, nullptr, false);
        if (!j.is_object())
        {
            message = "\"args\" must be an object";
            return false;
        }
        if (auto it = j.find("before"); it != j.end())
        {
            if (!it->is_string())
            {
                message = "\"before\" must be a string";
                return false;
            }
            query.before = it->get<std::string>();
        }
        if (auto it = j.find("limit"); it != j.end())
        {
            if (!it->is_number_integer() || it->get<int64_t>() < 1 || it->get<int64_t>() > kMaxLogLimit)
            {
                message = "\"limit\" must be an integer from 1 to " + std::to_string(kMaxLogLimit);
                return false;
            }
            query.limit = it->get<int>();
        }
        if (auto it = j.find("level"); it != j.end())
        {
            bool known = false;
            for (LogLevel l : {LogLevel::Info, LogLevel::Warning, LogLevel::Error})
                if (it->is_string() && it->get<std::string>() == LogLevelName(l))
                    query.min_level = l, known = true;
            if (!known)
            {
                message = "\"level\" must be info, warning or error";
                return false;
            }
        }
        return true;
    }

    const char *LogLevelName(LogLevel level)
    {
        switch (level)
        {
        case LogLevel::Info: return "info";
        case LogLevel::Warning: return "warning";
        case LogLevel::Error: return "error";
        }
        return "info";
    }

    const char *LogSourceName(LogSource source) { return source == LogSource::System ? "system" : "dlidar"; }

    std::string EncodeLogPage(int64_t id, const LogPage &page)
    {
        auto dump = [](const Json &j) { return j.dump(-1, ' ', false, Json::error_handler_t::replace); };
        std::vector<Json> entries;
        std::vector<size_t> sizes;
        for (const LogEntry &e : page.entries)
        {
            Json j;
            j["t"] = e.time_ms;
            j["boot"] = Clip(e.boot, 32);
            j["level"] = LogLevelName(e.level);
            j["source"] = LogSourceName(e.source);
            j["text"] = Clip(e.text, kMaxText);
            sizes.push_back(dump(j).size());
            entries.push_back(std::move(j));
        }
        // D5: the most entries that fit, `more` included.
        Json empty;
        empty["entries"] = Json::array();
        empty["more"] = nullptr;
        const size_t base = Line(Response(id, empty)).size() - 4; // without "null"
        auto more_size = [&](size_t n) {
            if (n < entries.size())
                return dump(Json(page.entries[n - 1].cursor)).size();
            return page.more ? dump(Json(*page.more)).size() : 4;
        };
        size_t n = 0, used = 0;
        while (n < entries.size() && base + used + sizes[n] + (n ? 1 : 0) + more_size(n + 1) <= kMaxMessageBytes)
            used += sizes[n] + (n ? 1 : 0), n++;
        if (n == 0 && !entries.empty())
            n = 1; // an entry is at most ~6 KiB escaped (1024 text bytes), so this never cuts

        Json r;
        r["entries"] = Json::array();
        for (size_t i = 0; i < n; i++)
            r["entries"].push_back(std::move(entries[i]));
        if (n < entries.size())
            r["more"] = page.entries[n - 1].cursor;
        else
            r["more"] = page.more ? Json(*page.more) : Json(nullptr);
        return Line(Response(id, std::move(r)));
    }

    bool DecodeScansListArgs(const Request &request, ScanQuery &query, std::string &message)
    {
        query = ScanQuery();
        query.limit = Scans::kDefaultLimit;
        Json j = Json::parse(request.args_json, nullptr, false);
        if (!j.is_object())
        {
            message = "\"args\" must be an object";
            return false;
        }
        if (auto it = j.find("before"); it != j.end())
        {
            if (!it->is_string())
            {
                message = "\"before\" must be a string";
                return false;
            }
            query.before = it->get<std::string>();
        }
        if (auto it = j.find("limit"); it != j.end())
        {
            if (!it->is_number_integer() || it->get<int64_t>() < 1 || it->get<int64_t>() > Scans::kMaxLimit)
            {
                message = "\"limit\" must be an integer from 1 to " + std::to_string(Scans::kMaxLimit);
                return false;
            }
            query.limit = it->get<int>();
        }
        return true;
    }

    bool DecodeStringArgs(const Request &request, const std::vector<std::string> &names,
                          std::vector<std::string> &values, std::string &message)
    {
        values.clear();
        Json j = Json::parse(request.args_json, nullptr, false);
        if (!j.is_object())
        {
            message = "\"args\" must be an object";
            return false;
        }
        for (const std::string &n : names)
        {
            auto it = j.find(n);
            if (it == j.end() || !it->is_string())
            {
                message = "\"" + n + "\" must be a string";
                return false;
            }
            values.push_back(it->get<std::string>());
        }
        return true;
    }

    std::string EncodeScanPage(int64_t id, const ScanPage &page, const std::optional<std::string> &active)
    {
        auto dump = [](const Json &j) { return j.dump(-1, ' ', false, Json::error_handler_t::replace); };
        std::vector<Json> entries;
        std::vector<size_t> sizes;
        for (const ScanEntry &e : page.scans)
        {
            Json j;
            j["name"] = e.name;
            j["modified"] = e.modified;
            j["bytes"] = e.bytes;
            j["recording"] = active && *active == e.name;
            sizes.push_back(dump(j).size());
            entries.push_back(std::move(j));
        }
        // As EncodeLogPage: the most entries that fit, `more` included.
        Json empty;
        empty["scans"] = Json::array();
        empty["more"] = nullptr;
        const size_t base = Line(Response(id, empty)).size() - 4; // without "null"
        auto more_size = [&](size_t n) {
            if (n < entries.size())
                return dump(Json(page.scans[n - 1].cursor)).size();
            return page.more ? dump(Json(*page.more)).size() : 4;
        };
        size_t n = 0, used = 0;
        while (n < entries.size() && base + used + sizes[n] + (n ? 1 : 0) + more_size(n + 1) <= kMaxMessageBytes)
            used += sizes[n] + (n ? 1 : 0), n++;
        if (n == 0 && !entries.empty())
            n = 1; // a name is at most 255 bytes, so one entry always fits

        Json r;
        r["scans"] = Json::array();
        for (size_t i = 0; i < n; i++)
            r["scans"].push_back(std::move(entries[i]));
        if (n < entries.size())
            r["more"] = page.scans[n - 1].cursor;
        else
            r["more"] = page.more ? Json(*page.more) : Json(nullptr);
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeScanSummary(int64_t id, const ScanSummary &s)
    {
        auto dump = [](const Json &j) { return j.dump(-1, ' ', false, Json::error_handler_t::replace); };
        Json r;
        if (s.summary)
        {
            Json j;
            j["imu_mode"] = s.summary->imu_mode;
            j["decision"] = Clip(s.summary->decision, kMaxText);
            j["imu_in"] = s.summary->imu_in;
            j["imu_out"] = s.summary->imu_out;
            j["lost_samples"] = s.summary->lost_samples;
            r["summary"] = std::move(j);
        }
        else
            r["summary"] = nullptr;
        r["events"] = Json::array();
        r["events_recorded"] = s.events_recorded;
        // Room for `,"truncated":N` is always kept, so the cut never has to back off.
        const size_t base = Line(Response(id, r)).size() + dump(Json("truncated")).size() + 2 +
                            std::to_string(s.events.size()).size();
        size_t used = 0, n = 0;
        for (const ScanEvent &e : s.events)
        {
            Json j;
            j["t"] = e.t ? Json(*e.t) : Json(nullptr);
            j["level"] = LevelName(Level(e.kind));
            j["kind"] = WarningKindName(e.kind);
            j["text"] = Clip(e.text, kMaxWarningText);
            if (e.passage)
            {
                Json p = PassageFields(*e.passage);
                p["duration"] = e.duration ? Json(*e.duration) : Json(nullptr);
                if (!e.note.empty())
                    p["note"] = e.note;
                j["passage"] = std::move(p);
            }
            const size_t size = dump(j).size() + (n ? 1 : 0);
            if (base + used + size > kMaxMessageBytes)
                break;
            used += size;
            r["events"].push_back(std::move(j));
            n++;
        }
        if (n < s.events.size())
            r["truncated"] = s.events.size() - n;
        return Line(Response(id, std::move(r)));
    }

    std::string EncodeEmptyResult(int64_t id) { return Line(Response(id, Json::object())); }
}
