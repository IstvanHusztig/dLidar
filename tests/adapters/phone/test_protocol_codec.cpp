// The protocol v1 codec (openspec phone-link-core, specs/phone-api): request
// decoding and every error path, the message shapes, UTF-8, no raw newline,
// every WarningKind named, every message at most 16384 bytes.
#include "adapters/phone/protocol_codec.h"
#include "../../check.h"

#include <nlohmann/json.hpp>

#include <fstream>
#include <set>
#include <string>
#include <vector>

using namespace dlidar;
using namespace dlidar::phone;
using Json = nlohmann::json;

namespace
{
const std::vector<std::string> kNoArgs;
const std::vector<std::string> kWifiArgs{"ssid", "psk"};

const std::vector<std::string> *Args(const std::string &cmd)
{
    if (cmd == "hello" || cmd == "status.get" || cmd == "info.get" || cmd == "recording.start" ||
        cmd == "recording.stop")
        return &kNoArgs;
    if (cmd == "test.args")
        return &kWifiArgs;
    return nullptr;
}

// One message: ends in "\n", no other newline, valid JSON, within the limit.
Json Check(const std::string &line, const char *what)
{
    CHECK(!line.empty() && line.back() == '\n', "%s: ends in a newline", what);
    CHECK(line.find('\n') == line.size() - 1, "%s: one newline only", what);
    CHECK(line.size() <= kMaxMessageBytes, "%s: %zu bytes", what, line.size());
    Json j = Json::parse(line, nullptr, false);
    CHECK(j.is_object(), "%s: JSON object: %s", what, line.c_str());
    return j;
}

struct Decoded
{
    bool ok;
    Request r;
    DecodeError e;
};

Decoded Decode(const std::string &line)
{
    Decoded d;
    d.ok = DecodeRequest(line, Args, d.r, d.e);
    return d;
}

void TestRequests()
{
    printf("valid requests\n");
    Decoded d = Decode(R"({"v":1,"id":7,"cmd":"status.get"})");
    CHECK(d.ok && d.r.id == 7 && d.r.cmd == "status.get" && d.r.args_json == "{}", "status.get");
    d = Decode(R"({"cmd":"hello","id":0,"v":1,"args":{},"extra":true})");
    CHECK(d.ok && d.r.id == 0 && d.r.cmd == "hello", "any key order, empty args, unknown top-level field ignored");
    d = Decode(R"({"v":1,"id":2147483647,"cmd":"test.args","args":{"ssid":"Café"}})");
    CHECK(d.ok && d.r.id == 2147483647 && Json::parse(d.r.args_json)["ssid"] == "Café", "largest id, UTF-8 args");
}

void TestErrors()
{
    printf("every decode error\n");
    struct Case
    {
        const char *line;
        const char *code;
        bool has_id;
        const char *text;
    } cases[] = {
        {"not json", "bad_request", false, "JSON"},
        {"", "bad_request", false, "JSON"},
        {R"([1,2])", "bad_request", false, "object"},
        {R"({"v":1,"cmd":"hello"})", "bad_request", false, "id"},
        {R"({"v":1,"id":null,"cmd":"hello"})", "bad_request", false, "id"},
        {R"({"v":1,"id":"7","cmd":"hello"})", "bad_request", false, "id"},
        {R"({"v":1,"id":1.5,"cmd":"hello"})", "bad_request", false, "id"},
        {R"({"v":1,"id":-1,"cmd":"hello"})", "bad_request", false, "id"},
        {R"({"v":1,"id":2147483648,"cmd":"hello"})", "bad_request", false, "id"},
        {R"({"v":1,"id":18446744073709551616,"cmd":"hello"})", "bad_request", false, "id"},
        {R"({"id":3,"cmd":"hello"})", "bad_request", true, "\"v\""},
        {R"({"v":"1","id":3,"cmd":"hello"})", "bad_request", true, "\"v\""},
        {R"({"v":2,"id":3,"cmd":"hello"})", "unsupported_version", true, "version 2"},
        {R"({"v":1,"id":3})", "bad_request", true, "cmd"},
        {R"({"v":1,"id":3,"cmd":5})", "bad_request", true, "cmd"},
        {R"({"v":1,"id":3,"cmd":"hello","args":[]})", "bad_request", true, "args"},
        {R"({"v":1,"id":3,"cmd":"reboot"})", "unknown_command", true, "reboot"},
        {R"({"v":1,"id":3,"cmd":"status.get","args":{"verbose":true}})", "bad_request", true, "verbose"},
        {R"({"v":1,"id":3,"cmd":"test.args","args":{"ssid":"x","channel":6}})", "bad_request", true, "channel"},
    };
    for (const Case &c : cases)
    {
        Decoded d = Decode(c.line);
        CHECK(!d.ok && d.e.code == c.code, "%s: code %s", c.line, d.e.code.c_str());
        CHECK(d.e.id.has_value() == c.has_id && (!c.has_id || *d.e.id == 3), "%s: id", c.line);
        CHECK(d.e.message.find(c.text) != std::string::npos, "%s: message %s", c.line, d.e.message.c_str());

        Json j = Check(EncodeError(d.e), c.line);
        CHECK(j["ok"] == false && j["error"]["code"] == c.code, "%s: encoded", c.line);
        CHECK(c.has_id ? j["id"] == 3 : j["id"].is_null(), "%s: encoded id", c.line);
        CHECK(j["error"].contains("supported") == (std::string(c.code) == "unsupported_version"), "%s: supported",
              c.line);
    }
    Json j = Check(EncodeError(Decode(R"({"v":2,"id":3,"cmd":"hello"})").e), "v2");
    CHECK(j["error"]["supported"] == Json::array({1}), "supported [1]");

    j = Check(EncodeError(std::nullopt, kTooManyClients, "another client is connected"), "too_many_clients");
    CHECK(j["id"].is_null() && j["error"]["code"] == "too_many_clients", "too_many_clients");
    j = Check(EncodeError(std::nullopt, kTooLarge, "a request is at most 4096 bytes"), "too_large");
    CHECK(j["id"].is_null() && j["error"]["code"] == "too_large", "too_large");
}

void TestResponses()
{
    printf("responses\n");
    Json j = Check(EncodeHello(1, {"hello", "status.get", "info.get"}, {"state", "warning", "progress", "summary"}),
                   "hello");
    CHECK(j["id"] == 1 && j["ok"] == true, "hello response");
    Json r = j["result"];
    CHECK(r["protocol"] == 1 && r["server"] == "dLidar" && r["commands"].size() == 3 && r["events"].size() == 4,
          "hello fields");
    CHECK(r["limits"]["max_request_bytes"] == 4096 && r["limits"]["max_message_bytes"] == 16384, "limits");

    StatusView v;
    v.status.state = DeviceState::Recording;
    v.status.chunks = 12;
    v.status.points = 5000000000ull;
    v.status.location = "/home/pi/PointCloudDump/";
    j = Check(EncodeStatus(2, v, {}, std::nullopt), "status");
    r = j["result"];
    CHECK(r["state"] == "recording" && r["chunks"] == 12 && r["points"] == 5000000000ull && r["last_ok"] == true &&
              r["location"] == "/home/pi/PointCloudDump/",
          "status fields");
    CHECK(r["free_bytes"].is_null() && r["warnings"] == Json::array() && r["summary"].is_null(), "unknown free, none");
    CHECK(r["rec_t"].is_null() && r["blind_passage"].is_null() && r["blind_passage_monitor"] == false,
          "no recording time, no blind passage, not monitoring");
    CHECK(r.contains("sensor") && r["sensor"].is_null() && r.contains("system") && r["system"].is_null(),
          "no sensor status, no system health yet");
    {
        SystemHealth h;
        h.cpu_temp_c = 52.5;
        Json k = Check(EncodeStatus(2, v, {}, std::nullopt, std::nullopt, h), "status with system");
        CHECK(k["result"]["system"]["cpu_temp_c"] == 52.5 && k["result"]["system"]["fan_percent"].is_null(),
              "status.get system: %s", k["result"]["system"].dump().c_str());
    }
    v.status.rec_t = 12.25;
    v.status.passage_monitor = true;
    v.blind_passage = PassageEvent{};
    v.blind_passage->t = 10;
    v.blind_passage->decided_t = 13;
    v.blind_passage->since = 10;
    v.blind_passage->axis = {1, 0, 0};
    v.blind_passage->reading = "l_min";
    j = Check(EncodeStatus(2, v, {}, std::nullopt), "status with a blind passage");
    r = j["result"];
    CHECK(r["rec_t"] == 12.25 && r["blind_passage_monitor"] == true && r["blind_passage"]["since"] == 10 &&
              r["blind_passage"]["axis"] == Json::array({1.0, 0.0, 0.0}) && !r["blind_passage"].contains("duration"),
          "status blind passage: %s", r.dump().c_str());
    v.status.rec_t.reset();
    v.status.passage_monitor = false;
    v.blind_passage.reset();

    v.free_bytes = 64ull << 30;
    RecordingSummary s;
    s.mode = ImuTimeline::Mode::HostAligned;
    s.decision = "IMU stamps do not share the points' clock";
    s.stats.imu_in = 1000;
    s.stats.imu_out = 998;
    s.stats.lost_samples = 2;
    j = Check(EncodeStatus(3, v, {{WarningKind::LensDirty, "lens 7% dirty"}}, s), "status with summary");
    r = j["result"];
    CHECK(r["free_bytes"] == (64ull << 30), "free bytes");
    CHECK(r["warnings"].size() == 1 && r["warnings"][0]["kind"] == "lens_dirty" &&
              r["warnings"][0]["text"] == "lens 7% dirty",
          "warnings");
    CHECK(r["summary"]["imu_mode"] == "host_aligned" && r["summary"]["imu_in"] == 1000 &&
              r["summary"]["imu_out"] == 998 && r["summary"]["lost_samples"] == 2 &&
              r["summary"]["decision"] == s.decision,
          "summary");

    j = Check(EncodeInfo(4, {"0e1e413", "livox_mid360s", "livox_mid360s", 3}), "info");
    r = j["result"];
    CHECK(r["version"] == "0e1e413" && r["sensor"] == "livox_mid360s" && r["sensor_model"] == "livox_mid360s" &&
              r["recording_format"] == 3 && r["protocol"] == 1 && !r.contains("hostname"),
          "info fields");
    j = Check(EncodeInfo(5, {"0e1e413", "unitree_l2", "unitree_l2", 3, "dlidar-01"}), "info with hostname");
    CHECK(j["result"]["hostname"] == "dlidar-01", "hostname");
}

void TestEvents()
{
    printf("events\n");
    DeviceStatus st;
    st.state = DeviceState::Finalizing;
    st.chunks = 3;
    st.points = 42;
    st.location = "/x";
    Json j = Check(EncodeStateEvent(1, 0, st), "state");
    CHECK(j["event"] == "state" && j["seq"] == 1 && !j.contains("dropped") && !j.contains("id"), "state shape");
    CHECK(j["data"]["state"] == "finalizing" && j["data"]["chunks"] == 3 && j["data"]["points"] == 42 &&
              j["data"]["last_ok"] == true && j["data"]["location"] == "/x" && !j["data"].contains("free_bytes"),
          "state data");

    j = Check(EncodeProgressEvent(2, 5, 9, 1234), "progress");
    CHECK(j["seq"] == 2 && j["dropped"] == 5 && j["data"]["chunks"] == 9 && j["data"]["points"] == 1234, "progress");
    CHECK(j["data"]["rec_t"].is_null(), "progress without points: rec_t null");
    j = Check(EncodeProgressEvent(2, 0, 9, 1234, 61.5), "progress with rec_t");
    CHECK(j["data"]["rec_t"] == 61.5, "progress rec_t");

    PassageEvent start;
    start.t = 12;
    start.decided_t = 15;
    start.since = 12;
    start.axis = {0.98, 0.1, 0.05};
    start.reading = "l_min";
    start.value = 3.2;
    start.l_min = 3.2;
    start.ratio = 0.004;
    std::string line = EncodeWarningEvent(7, 0, {WarningKind::BlindPassage, "WARNING: blind passage along (0.98, 0.10, 0.05) since 12.0 s", start});
    CHECK(line == "{\"event\":\"warning\",\"seq\":7,\"data\":{\"kind\":\"blind_passage\",\"text\":\"WARNING: blind passage "
                  "along (0.98, 0.10, 0.05) since 12.0 s\",\"passage\":{\"t\":12.0,\"decided_t\":15.0,\"since\":12.0,"
                  "\"axis\":[0.98,0.1,0.05],\"reading\":\"l_min\",\"value\":3.2,\"l_min\":3.2,\"ratio\":0.004}}}\n",
          "blind_passage line: %s", line.c_str());
    PassageEvent end = start;
    end.start = false;
    end.t = 20;
    end.decided_t = 23;
    end.value = 41;
    end.l_min = 41;
    end.ratio = 0.12;
    end.duration = 8;
    end.note = "recording_end";
    j = Check(EncodeWarningEvent(8, 0, {WarningKind::BlindPassageEnd, "blind passage ended after 8.0 s", end}), "end");
    CHECK(j["data"]["kind"] == "blind_passage_end" && j["data"]["passage"]["duration"] == 8 &&
              j["data"]["passage"]["since"] == 12 && j["data"]["passage"]["note"] == "recording_end",
          "blind_passage_end: %s", j.dump().c_str());

    j = Check(EncodeWarningEvent(3, 0, {WarningKind::StorageSlow, "chunks pile up"}), "warning");
    CHECK(j["event"] == "warning" && j["data"]["kind"] == "storage_slow" && j["data"]["text"] == "chunks pile up",
          "warning");

    RecordingSummary s;
    s.mode = ImuTimeline::Mode::Sensor;
    s.decision = "sensor stamps good";
    j = Check(EncodeSummaryEvent(4, 0, s), "summary");
    CHECK(j["event"] == "summary" && j["data"]["imu_mode"] == "sensor", "summary");

    SensorStatus sensor;
    sensor.connected = true;
    sensor.health = SensorHealth{true, "Mid-360S state error, ...", 2, "error", true, 1, 55.86};
    j = Check(EncodeSensorEvent(9, 0, sensor), "sensor");
    CHECK(j["data"]["core_temp_c"] == 55.86, "core_temp_c: %s", j.dump().c_str());
    CHECK(j["event"] == "sensor" && j["data"]["connected"] == true && j["data"]["state"] == "error" &&
              j["data"]["fault"] == true && j["data"]["warning"] == true && j["data"]["text"] == "Mid-360S state error, ..." &&
              j["data"]["cause"].is_null(),
          "sensor: %s", j.dump().c_str());
    sensor = SensorStatus();
    sensor.cause = "the sensor sends no status.";
    j = Check(EncodeSensorEvent(10, 0, sensor), "sensor gone");
    CHECK(j["data"]["connected"] == false && j["data"]["state"].is_null() && j["data"]["text"].is_null() &&
              j["data"]["core_temp_c"].is_null() &&
              j["data"]["fault"] == false && j["data"]["cause"] == "the sensor sends no status.",
          "sensor gone: %s", j.dump().c_str());

    SystemHealth system;
    system.cpu_temp_c = 47.9;
    system.fan_percent = 29;
    system.fan_rpm = 3180;
    system.fan_stopped = false;
    j = Check(EncodeSystemEvent(11, 0, system), "system");
    CHECK(j["event"] == "system" && j["seq"] == 11 && j["data"]["cpu_temp_c"] == 47.9 && j["data"]["fan_percent"] == 29 &&
              j["data"]["fan_rpm"] == 3180 && j["data"]["fan_stopped"] == false && j["data"].size() == 4,
          "system: %s", j.dump().c_str());
    j = Check(EncodeSystemEvent(12, 2, SystemHealth()), "system empty");
    CHECK(j["data"]["cpu_temp_c"].is_null() && j["data"]["fan_percent"].is_null() && j["data"]["fan_rpm"].is_null() &&
              j["data"]["fan_stopped"].is_null() &&
              j["dropped"] == 2,
          "system empty: %s", j.dump().c_str());

    j = Check(EncodeResultEvent(5, 0, 12, R"({"connected":true})"), "result ok");
    CHECK(j["event"] == "result" && j["op"] == 12 && j["ok"] == true && j["result"]["connected"] == true, "result ok");
    j = Check(EncodeResultEvent(6, 1, 13, "wrong_password", "the password was rejected"), "result error");
    CHECK(j["op"] == 13 && j["ok"] == false && j["error"]["code"] == "wrong_password" && j["dropped"] == 1,
          "result error");
}

void TestWarningKinds()
{
    printf("every WarningKind named\n");
    const WarningKind kinds[] = {WarningKind::LensDirty,       WarningKind::StorageFailed, WarningKind::StorageSlow,
                                 WarningKind::StorageLowSpace, WarningKind::SensorFailed,  WarningKind::SensorSilent,
                                 WarningKind::RecordingFailed, WarningKind::BlindPassage,  WarningKind::BlindPassageEnd,
                                 WarningKind::BlindPassageFailed, WarningKind::SensorFault, WarningKind::SensorWarning};
    const char *names[] = {"lens_dirty",       "storage_failed", "storage_slow",      "storage_low_space",
                           "sensor_failed",    "sensor_silent",  "recording_failed",  "blind_passage",
                           "blind_passage_end", "blind_passage_failed", "sensor_fault", "sensor_warning"};
    // The levels of openspec scans-summary.
    const char *levels[] = {"warning", "error", "warning", "warning", "error",
                            "error",   "error", "warning", "warning", "error", "error", "warning"};
    for (size_t i = 0; i < sizeof kinds / sizeof kinds[0]; i++)
    {
        CHECK(std::string(WarningKindName(kinds[i])) == names[i], "%s", names[i]);
        CHECK(std::string(LevelName(Level(kinds[i]))) == levels[i], "%s is %s", names[i], levels[i]);
        CHECK(WarningKindFromName(names[i]) == kinds[i], "%s parses", names[i]);
    }
    CHECK(!WarningKindFromName("start"), "unknown name");
}

// The scans.summary example of docs/phone-protocol.md.
ScanSummary ExampleScanSummary()
{
    ScanSummary s;
    s.summary = ScanRecordingSummary{"sensor", "sensor stamps accepted", 6934, 6934, 0};
    ScanEvent lens;
    lens.t = 12.0;
    lens.kind = WarningKind::LensDirty;
    lens.text = "WARNING: lens dirty percentage = 7.5 % (threshold 5 %) - clean the sensor housing, points may be degraded.";
    ScanEvent passage;
    passage.t = 30.0;
    passage.kind = WarningKind::BlindPassage;
    passage.text = "WARNING: blind passage along (0.98, 0.10, 0.05) since 30.0 s";
    PassageEvent e;
    e.t = 30.0;
    e.decided_t = 33.0;
    e.since = 30.0;
    e.axis = {0.98, 0.1, 0.05};
    e.reading = "l_min";
    e.value = 3.25;
    e.l_min = 3.25;
    e.ratio = 0.004;
    passage.passage = e;
    passage.duration = 11.0;
    passage.note = "recording_end";
    s.events = {lens, passage};
    s.events_recorded = true;
    return s;
}

void TestScanSummary()
{
    printf("scans.summary: the answer, null summary, no end, the 16 KiB cut\n");
    CHECK(EncodeScanSummary(26, ExampleScanSummary()) ==
              "{\"id\":26,\"ok\":true,\"result\":{\"summary\":{\"imu_mode\":\"sensor\",\"decision\":\"sensor stamps accepted\","
              "\"imu_in\":6934,\"imu_out\":6934,\"lost_samples\":0},\"events\":[{\"t\":12.0,\"level\":\"warning\","
              "\"kind\":\"lens_dirty\",\"text\":\"WARNING: lens dirty percentage = 7.5 % (threshold 5 %) - clean the sensor "
              "housing, points may be degraded.\"},{\"t\":30.0,\"level\":\"warning\",\"kind\":\"blind_passage\",\"text\":"
              "\"WARNING: blind passage along (0.98, 0.10, 0.05) since 30.0 s\",\"passage\":{\"t\":30.0,\"decided_t\":33.0,"
              "\"since\":30.0,\"axis\":[0.98,0.1,0.05],\"reading\":\"l_min\",\"value\":3.25,\"l_min\":3.25,\"ratio\":0.004,"
              "\"duration\":11.0,\"note\":\"recording_end\"}}],\"events_recorded\":true}}\n",
          "example:\n%s", EncodeScanSummary(26, ExampleScanSummary()).c_str());

    ScanSummary old;
    ScanEvent open;
    open.kind = WarningKind::BlindPassage;
    open.text = "x";
    open.passage = PassageEvent();
    old.events = {open};
    Json j = Json::parse(EncodeScanSummary(3, old));
    CHECK(j["result"]["summary"].is_null() && j["result"]["events_recorded"] == false && j["result"]["events"][0]["t"].is_null() &&
              j["result"]["events"][0]["passage"]["duration"].is_null() && !j["result"]["events"][0]["passage"].contains("note") &&
              !j["result"].contains("truncated"),
          "null summary, t null, duration null: %s", j.dump().c_str());

    // 500 long events: as many as fit, in order, the rest counted.
    ScanSummary many;
    many.events_recorded = true;
    for (int i = 0; i < 500; i++)
    {
        ScanEvent e;
        e.t = i;
        e.kind = i % 2 ? WarningKind::StorageFailed : WarningKind::LensDirty;
        e.text = std::string(600, '"'); // clipped to 512 bytes, then escaped
        many.events.push_back(e);
    }
    std::string line = EncodeScanSummary(4, many);
    j = Json::parse(line);
    size_t listed = j["result"]["events"].size();
    CHECK(line.size() <= kMaxMessageBytes && listed > 5 && listed < 500 &&
              j["result"]["truncated"].get<size_t>() + listed == 500 && j["result"]["events"][listed - 1]["t"] == (double)(listed - 1) &&
              j["result"]["events"][1]["level"] == "error",
          "%zu bytes, %zu listed, truncated %s", line.size(), listed, j["result"]["truncated"].dump().c_str());
}

void TestTextAndLimits()
{
    printf("UTF-8, newlines in text, the 16384-byte limit\n");
    Json j = Check(EncodeWarningEvent(1, 0, {WarningKind::LensDirty, "line one\nline two: ű é ✓"}), "newline in text");
    CHECK(j["data"]["text"] == "line one\nline two: ű é ✓", "text kept, newline escaped");

    j = Check(EncodeWarningEvent(1, 0, {WarningKind::LensDirty, std::string("bad \xff\xfe byte")}), "invalid UTF-8");
    CHECK(j["data"]["text"].get<std::string>().find("bad") == 0, "invalid UTF-8 replaced, not thrown");

    // The largest status: 16 long warnings (2-byte characters, so clipping
    // must not split one), a long decision and location.
    std::string long_text;
    for (int i = 0; i < 3000; i++)
        long_text += "é";
    StatusView v;
    v.status.location = long_text;
    v.free_bytes = UINT64_MAX - 1;
    std::vector<DeviceWarning> ws(16, DeviceWarning{WarningKind::StorageLowSpace, long_text});
    RecordingSummary s;
    s.decision = long_text;
    s.stats.imu_in = UINT64_MAX;
    v.status.rec_t = 1e9;
    v.status.passage_monitor = true;
    v.blind_passage = PassageEvent{};
    v.blind_passage->reading = "ratio";
    v.blind_passage->note = "detector_stopped";
    v.blind_passage->value = v.blind_passage->l_min = v.blind_passage->ratio = 1.0 / 3;
    j = Check(EncodeStatus(kMaxId, v, ws, s), "largest status");
    CHECK(j["result"]["warnings"].size() == 16, "all 16 warnings kept");
    CHECK(Json::parse(EncodeWarningEvent(1, 0, ws[0]))["data"]["text"].get<std::string>().size() <= 512,
          "warning text clipped");
    Check(EncodeError(kMaxId, kBadRequest, long_text), "long error");
    Check(EncodeInfo(1, {long_text, "unitree_l2", "unitree_l2", 3}), "long version");
}
// docs/phone-protocol.md: every example request decodes (or its error is
// shown in the document, byte for byte), every example message from dLidar
// is a valid message, and the encoders produce the document's hello and
// error lines exactly.
void TestDocumentExamples()
{
    printf("docs/phone-protocol.md examples\n");
    std::ifstream in(DLIDAR_SOURCE_DIR "/docs/phone-protocol.md");
    CHECK(in.good(), "cannot read docs/phone-protocol.md");
    std::vector<std::string> requests;
    std::set<std::string> replies;
    std::string line;
    const std::string to = "\xe2\x86\x92 ", from = "\xe2\x86\x90 "; // "→ ", "← "
    while (std::getline(in, line))
    {
        if (line.compare(0, to.size(), to) == 0 && line.compare(to.size(), 1, "{") == 0)
            requests.push_back(line.substr(to.size()));
        else if (line.compare(0, from.size(), from) == 0)
            replies.insert(line.substr(from.size()) + "\n");
    }
    CHECK(requests.size() >= 8 && replies.size() >= 15, "%zu requests, %zu replies", requests.size(), replies.size());

    for (const std::string &r : replies)
    {
        Json j = Check(r, r.c_str());
        CHECK((j.contains("id") && j.contains("ok")) || (j.contains("event") && j.contains("seq")), "shape: %s",
              r.c_str());
        if (j.contains("event") && j["event"] != "result")
            CHECK(j["data"].is_object(), "data: %s", r.c_str());
    }

    static const std::vector<std::string> wifi{"ssid", "psk", "security"}, log{"before", "limit", "level"},
        list{"before", "limit"}, rename{"name", "new_name"}, del{"name"};
    auto args = [](const std::string &cmd) -> const std::vector<std::string> * {
        return cmd == "wifi.connect"      ? &wifi
               : cmd == "wifi.status"     ? &kNoArgs
               : cmd == "system.shutdown" ? &kNoArgs
               : cmd == "scans.list"      ? &list
               : cmd == "scans.rename"    ? &rename
               : cmd == "scans.delete"    ? &del
               : cmd == "scans.summary"   ? &del
               : cmd == "log.get"     ? &log
                                      : Args(cmd);
    };
    for (const std::string &q : requests)
    {
        Request r;
        DecodeError e;
        if (!DecodeRequest(q, args, r, e))
            CHECK(replies.count(EncodeError(e)), "%s: its error %s is not in the document", q.c_str(),
                  EncodeError(e).c_str());
    }
    Request r;
    DecodeError e;
    CHECK(!DecodeRequest("this is not JSON", args, r, e) && replies.count(EncodeError(e)), "not JSON example");
    CHECK(replies.count(EncodeHello(1,
                                    {"hello", "status.get", "info.get", "recording.start", "recording.stop",
                                     "system.shutdown", "wifi.connect", "wifi.status", "log.get", "scans.list",
                                     "scans.rename", "scans.delete", "scans.summary"},
                                    {"state", "warning", "progress", "summary", "sensor", "system"})),
          "hello example");
    CHECK(replies.count(EncodeCommandResult(5, true, DeviceState::Idle)), "recording.start example");
    CHECK(replies.count(EncodeShutdownResult(9, true)), "system.shutdown example");
    CHECK(replies.count(EncodeEmptyResult(22)) && replies.count(EncodeEmptyResult(25)), "scans.rename / scans.delete examples");
    ScanPage page;
    page.scans.push_back({"dLidar-scan-0002", 1796640375, 43239561, "1796640375/dLidar-scan-0002"});
    CHECK(replies.count(EncodeScanPage(21, page, std::string("dLidar-scan-0004"))), "scans.list last page example");
    CHECK(replies.count(EncodeScanSummary(26, ExampleScanSummary())), "scans.summary example");
    CHECK(replies.count(EncodeCommandResult(6, false, DeviceState::Recording)), "start ignored example");
    CHECK(replies.count(EncodeCommandResult(7, true, DeviceState::Recording)), "recording.stop example");
    CHECK(replies.count(EncodeCommandResult(8, false, DeviceState::Idle)), "stop ignored example");
    CHECK(replies.count(EncodeError(9, kBusy, "the last recording is still being saved; try again when it is idle")),
          "busy example");
    CHECK(replies.count(EncodeError(std::nullopt, kTooManyClients, "another client is connected")),
          "too_many_clients example");

    // Wi-Fi (openspec phone-link-wifi): the answers and results as the code makes them.
    CHECK(replies.count(EncodeWifiAccepted(12, kWifiConnectLimit)), "results-later example: accepted");
    CHECK(replies.count(EncodeWifiResultEvent(14, 0, 12, "Home", WifiResult{WifiOutcome::WrongPassword, "", ""})),
          "results-later example: wrong_password");
    CHECK(replies.count(EncodeWifiAccepted(20, kWifiConnectLimit)), "wifi.connect example: accepted");
    CHECK(replies.count(EncodeWifiResultEvent(4, 0, 20, "Home", WifiResult{WifiOutcome::Connected, "192.168.1.50", ""})),
          "wifi.connect example: connected");
    CHECK(replies.count(EncodeError(21, kBusy, "another Wi-Fi join is still running; try again when it has ended")),
          "wifi.connect example: busy");
    WifiNetwork n;
    std::optional<WifiArgError> bad = WifiSetup::Check(std::string("Home"), WifiSecurity::Wpa2Psk, std::string("short"), n);
    CHECK(bad && replies.count(EncodeError(22, kBadRequest, bad->message)), "wifi.connect example: bad psk");
    WifiStatusView v;
    v.link = WifiLink{WifiState::Connecting, "Home", ""};
    v.last = WifiLast{"Home", std::nullopt};
    CHECK(replies.count(EncodeWifiStatus(23, v)), "wifi.status example: pending");
    v.link = WifiLink{WifiState::Connected, "Home", "192.168.1.50"};
    v.last = WifiLast{"Home", WifiOutcome::Connected};
    CHECK(replies.count(EncodeWifiStatus(24, v)), "wifi.status example: connected");

    // log.get (openspec phone-link-logs): the pages, the bad limit, unavailable.
    const std::string c1 = "s=3e6faae9ca9e45fb808bd1e603aa7e2d;i=3fa91;b=36276c9730b3433b91d86044fa35fc8a;m=8f1e2a;t=65f6ee2e1c4a2;x=7d1c0e5f3a9b2c44",
                      c2 = "s=3e6faae9ca9e45fb808bd1e603aa7e2d;i=3fa8e;b=36276c9730b3433b91d86044fa35fc8a;m=8b0c11;t=65f6ee2d4f8a0;x=1a2b3c4d5e6f7081",
                      c3 = "s=3e6faae9ca9e45fb808bd1e603aa7e2d;i=3fac7;b=36276c9730b3433b91d86044fa35fc8a;m=c1efbf;t=65f6ee330bd6f;x=22fe7aa7b597862e";
    const LogEntry ready{1793781326123, "36276c97", LogLevel::Info, LogSource::Dlidar,
                         "Ready: start and stop recordings from the phone.", "c4"},
        gone{1793781325870, "36276c97", LogLevel::Warning, LogSource::Dlidar,
             "WARNING: Bluetooth (bluetoothd) is gone; the phone link waits for it", c3},
        started{1793781320410, "36276c97", LogLevel::Info, LogSource::System,
                "Started dlidar.service - dLidar LiDAR scanner (phone link, pairing button).", c1},
        scheduled{1793781315402, "36276c97", LogLevel::Info, LogSource::System,
                  "dlidar.service: Scheduled restart job, restart counter is at 1.", "c5"},
        failed{1793781310398, "36276c97", LogLevel::Warning, LogSource::System,
               "dlidar.service: Failed with result 'signal'.", c2};
    CHECK(replies.count(EncodeLogPage(30, LogPage{{ready, gone, started}, c1})), "log.get example: first page");
    CHECK(replies.count(EncodeLogPage(31, LogPage{{scheduled, failed}, c2})), "log.get example: next page");
    CHECK(replies.count(EncodeLogPage(32, LogPage{{gone}, c3})), "log.get example: warnings");
    CHECK(DecodeRequest(R"({"v":1,"id":33,"cmd":"log.get","args":{"limit":500}})", args, r, e), "decoded");
    LogQuery q;
    std::string message;
    CHECK(!DecodeLogGetArgs(r, q, message) && replies.count(EncodeError(33, kBadRequest, message)),
          "log.get example: bad limit");
    CHECK(replies.count(EncodeError(34, kUnavailable, "cannot open the journal: Permission denied")),
          "log.get example: unavailable");
}
void TestWifi()
{
    printf("wifi.connect arguments, wifi.status, the result event\n");
    static const std::vector<std::string> wifi{"ssid", "psk", "security"};
    auto args = [](const std::string &cmd) -> const std::vector<std::string> * {
        return cmd == "wifi.connect" ? &wifi : Args(cmd);
    };
    Request r;
    DecodeError e;
    WifiConnectArgs a;
    std::string message;
    CHECK(DecodeRequest(R"({"v":1,"id":12,"cmd":"wifi.connect","args":{"ssid":"Home","security":"wpa2-psk","psk":"secret123"}})",
                        args, r, e),
          "decoded");
    CHECK(DecodeWifiConnectArgs(r, a, message), "args: %s", message.c_str());
    CHECK(a.ssid == std::string("Home") && a.security == std::string("wpa2-psk") && a.psk == std::string("secret123"),
          "the three arguments");
    CHECK(DecodeRequest(R"({"v":1,"id":13,"cmd":"wifi.connect","args":{"ssid":"Café","security":"open"}})", args, r, e),
          "decoded");
    CHECK(DecodeWifiConnectArgs(r, a, message) && a.ssid == std::string("Café") && !a.psk, "psk left out");
    CHECK(DecodeRequest(R"({"v":1,"id":14,"cmd":"wifi.connect","args":{"ssid":"Home","psk":12345678}})", args, r, e),
          "decoded");
    CHECK(!DecodeWifiConnectArgs(r, a, message) && message == "\"psk\" must be a string" &&
              message.find("12345678") == std::string::npos,
          "not a string: %s", message.c_str());

    CHECK(WifiSecurityFromName("wpa2-psk") == WifiSecurity::Wpa2Psk && WifiSecurityFromName("wpa3-sae") == WifiSecurity::Wpa3Sae &&
              WifiSecurityFromName("open") == WifiSecurity::Open && !WifiSecurityFromName("wep") &&
              !WifiSecurityFromName("WPA2-PSK"),
          "security names");

    CHECK(EncodeWifiAccepted(12, std::chrono::seconds(60)) == "{\"id\":12,\"ok\":true,\"result\":{\"accepted\":true,\"timeout_s\":60}}\n",
          "accepted: %s", EncodeWifiAccepted(12, std::chrono::seconds(60)).c_str());

    WifiStatusView v;
    v.link = WifiLink{WifiState::Connected, "Home", "192.168.1.50"};
    v.last = WifiLast{"Home", WifiOutcome::Connected};
    CHECK(EncodeWifiStatus(15, v) ==
              "{\"id\":15,\"ok\":true,\"result\":{\"state\":\"connected\",\"ssid\":\"Home\",\"ip\":\"192.168.1.50\",\"last\":{\"ssid\":\"Home\",\"result\":\"connected\"}}}\n",
          "status connected: %s", EncodeWifiStatus(15, v).c_str());
    v.link = WifiLink{WifiState::Connecting, "Site", ""};
    v.last = WifiLast{"Site", std::nullopt};
    CHECK(EncodeWifiStatus(16, v) ==
              "{\"id\":16,\"ok\":true,\"result\":{\"state\":\"connecting\",\"ssid\":\"Site\",\"ip\":null,\"last\":{\"ssid\":\"Site\",\"result\":\"pending\"}}}\n",
          "status pending: %s", EncodeWifiStatus(16, v).c_str());
    v.link = WifiLink{WifiState::Unavailable, "", ""};
    v.last.reset();
    CHECK(EncodeWifiStatus(17, v) ==
              "{\"id\":17,\"ok\":true,\"result\":{\"state\":\"unavailable\",\"ssid\":null,\"ip\":null,\"last\":null}}\n",
          "status unavailable: %s", EncodeWifiStatus(17, v).c_str());
    v.link = WifiLink{WifiState::Disconnected, "", ""};
    v.last = WifiLast{"Site", WifiOutcome::WrongPassword};
    Json s = Check(EncodeWifiStatus(18, v), "status disconnected");
    CHECK(s["result"]["state"] == "disconnected" && s["result"]["last"]["result"] == "wrong_password", "disconnected");

    CHECK(EncodeWifiResultEvent(14, 0, 12, "Home", WifiResult{WifiOutcome::Connected, "192.168.1.50", ""}) ==
              "{\"event\":\"result\",\"seq\":14,\"op\":12,\"ok\":true,\"result\":{\"ssid\":\"Home\",\"ip\":\"192.168.1.50\"}}\n",
          "result connected");
    CHECK(EncodeWifiResultEvent(3, 2, 12, "Home", WifiResult{WifiOutcome::Connected, "", ""}) ==
              "{\"event\":\"result\",\"seq\":3,\"dropped\":2,\"op\":12,\"ok\":true,\"result\":{\"ssid\":\"Home\",\"ip\":null}}\n",
          "result connected, no address");
    CHECK(EncodeWifiResultEvent(14, 0, 12, "Home", WifiResult{WifiOutcome::WrongPassword, "", ""}) ==
              "{\"event\":\"result\",\"seq\":14,\"op\":12,\"ok\":false,\"error\":{\"code\":\"wrong_password\",\"message\":\"the network rejected the password\"}}\n",
          "result wrong_password");
    const WifiOutcome errors[] = {WifiOutcome::NotFound, WifiOutcome::Timeout, WifiOutcome::Failed};
    const char *codes[] = {"not_found", "timeout", "failed"};
    for (int i = 0; i < 3; i++)
    {
        Json j = Check(EncodeWifiResultEvent(1, 0, 5, "Home", WifiResult{errors[i], "", ""}), codes[i]);
        CHECK(j["ok"] == false && j["error"]["code"] == codes[i] && !j["error"]["message"].get<std::string>().empty(),
              "%s", codes[i]);
    }
    Json f = Check(EncodeWifiResultEvent(1, 0, 5, "Home", WifiResult{WifiOutcome::Failed, "", std::string(5000, 'm')}),
                   "long message");
    CHECK(f["error"]["message"].get<std::string>().size() <= 1024, "message clipped");
}

LogEntry Entry(int64_t t, LogLevel level, LogSource source, const std::string &text, const std::string &cursor)
{
    return LogEntry{t, "36276c97", level, source, text, cursor};
}

void TestLogGet()
{
    printf("log.get arguments and pages\n");
    static const std::vector<std::string> log{"before", "limit", "level"};
    auto args = [](const std::string &cmd) -> const std::vector<std::string> * {
        return cmd == "log.get" ? &log : Args(cmd);
    };
    auto decode = [&](const std::string &a, LogQuery &q, std::string &message) {
        Request r;
        DecodeError e;
        CHECK(DecodeRequest(R"({"v":1,"id":30,"cmd":"log.get","args":)" + a + "}", args, r, e), "decoded %s", a.c_str());
        return DecodeLogGetArgs(r, q, message);
    };
    LogQuery q;
    std::string message;
    CHECK(decode("{}", q, message) && !q.before && q.limit == 50 && q.min_level == LogLevel::Info, "defaults");
    CHECK(decode(R"({"before":"s=1;i=2","limit":200,"level":"warning"})", q, message) &&
              q.before == std::string("s=1;i=2") && q.limit == 200 && q.min_level == LogLevel::Warning,
          "all three");
    CHECK(decode(R"({"limit":1,"level":"error"})", q, message) && q.limit == 1 && q.min_level == LogLevel::Error,
          "limit 1, error");
    CHECK(decode(R"({"level":"info"})", q, message) && q.min_level == LogLevel::Info, "info");
    for (const char *bad : {R"({"limit":0})", R"({"limit":201})", R"({"limit":-5})", R"({"limit":50.5})",
                            R"({"limit":"50"})", R"({"limit":null})"})
    {
        CHECK(!decode(bad, q, message) && message == "\"limit\" must be an integer from 1 to 200", "%s: %s", bad,
              message.c_str());
    }
    for (const char *bad : {R"({"level":"debug"})", R"({"level":"WARNING"})", R"({"level":2})"})
        CHECK(!decode(bad, q, message) && message == "\"level\" must be info, warning or error", "%s: %s", bad,
              message.c_str());
    for (const char *bad : {R"({"before":12})", R"({"before":null})", R"({"before":["a"]})"})
        CHECK(!decode(bad, q, message) && message == "\"before\" must be a string", "%s: %s", bad, message.c_str());

    LogPage page;
    page.entries.push_back(Entry(1762246526123, LogLevel::Warning, LogSource::Dlidar,
                                 "WARNING: Bluetooth (bluetoothd) is gone; the phone link waits for it", "c2"));
    page.entries.push_back(Entry(1762246520000, LogLevel::Info, LogSource::System, "Started dlidar.service.", "c1"));
    page.more = "c1";
    CHECK(EncodeLogPage(31, page) ==
              "{\"id\":31,\"ok\":true,\"result\":{\"entries\":[{\"t\":1762246526123,\"boot\":\"36276c97\",\"level\":\"warning\","
              "\"source\":\"dlidar\",\"text\":\"WARNING: Bluetooth (bluetoothd) is gone; the phone link waits for it\"},"
              "{\"t\":1762246520000,\"boot\":\"36276c97\",\"level\":\"info\",\"source\":\"system\",\"text\":\"Started "
              "dlidar.service.\"}],\"more\":\"c1\"}}\n",
          "page: %s", EncodeLogPage(31, page).c_str());
    CHECK(EncodeLogPage(32, LogPage{}) == "{\"id\":32,\"ok\":true,\"result\":{\"entries\":[],\"more\":null}}\n",
          "empty page");

    // D5: 200 long lines are cut to fit, `more` at the last entry kept.
    LogPage big;
    const std::string cursor(130, 'x');
    for (int i = 0; i < 200; i++)
        big.entries.push_back(Entry(1762246526123 - i, LogLevel::Info, LogSource::Dlidar, std::string(1024, 'a' + i % 26),
                                    cursor + std::to_string(i)));
    big.more = "end";
    Json j = Check(EncodeLogPage(33, big), "big page");
    size_t kept = j["result"]["entries"].size();
    CHECK(kept >= 13 && kept < 200, "kept %zu", kept);
    CHECK(j["result"]["more"] == cursor + std::to_string(kept - 1), "more at the cut");
    // Control characters escape to 6 bytes each: still within the limit.
    for (LogEntry &e : big.entries)
        e.text = std::string(1024, '\x01');
    j = Check(EncodeLogPage(34, big), "escaped page");
    kept = j["result"]["entries"].size();
    CHECK(kept >= 2 && j["result"]["more"] == cursor + std::to_string(kept - 1), "escaped: kept %zu", kept);
    // Everything fits: `more` is the page's own.
    big.entries.resize(3);
    for (LogEntry &e : big.entries)
        e.text = "short";
    j = Check(EncodeLogPage(35, big), "small page");
    CHECK(j["result"]["entries"].size() == 3 && j["result"]["more"] == "end", "page's more");
    big.more.reset();
    j = Check(EncodeLogPage(36, big), "last page");
    CHECK(j["result"]["more"].is_null(), "head of the log");
}
} // namespace

int main()
{
    TestWifi();
    TestLogGet();
    TestRequests();
    TestErrors();
    TestResponses();
    TestEvents();
    TestWarningKinds();
    TestScanSummary();
    TestTextAndLimits();
    TestDocumentExamples();
    return FinishTests("protocol_codec");
}
