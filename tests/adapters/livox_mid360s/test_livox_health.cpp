// The Mid-360S's own status (openspec livox-diagnostics): the SDK's status
// JSON and the internal-info key-value list are parsed, the HMS codes get
// Livox's meanings, and the tracker gives one journal line per change and a
// new health generation per new fault. The statuses are those seen on
// 2026-12-09 (a nearly empty battery, then idle after the battery swap).
#include "adapters/livox_mid360s/livox_health.h"
#include "../../check.h"

#include <cstring>
#include <string>
#include <vector>

using namespace dlidar;
using namespace dlidar::livox;

namespace
{
// What the pinned Livox-SDK2's ParseLidarStateInfo::LivoxLidarStateInfoToJson
// writes (rapidjson PrettyWriter, 4-space indent) for a Mid-360S push: nested
// objects, strings and other keys around the ones dLidar reads.
std::string StatusJson(unsigned state, int temp, const std::string &hms)
{
    return std::string("{\n"
                       "    \"pcl_data_type\": 1,\n"
                       "    \"pattern_mode\": 0,\n"
                       "    \"lidar_ipcfg\": {\n"
                       "        \"lidar_ip\": \"192.168.1.109\",\n"
                       "        \"lidar_subnet_mask\": \"255.255.255.0\",\n"
                       "        \"lidar_gateway\": \"192.168.1.1\"\n"
                       "    },\n"
                       "    \"install_attitude\": {\n"
                       "        \"roll_deg\": 0.0,\n"
                       "        \"pitch_deg\": -1.5e-3,\n"
                       "        \"yaw_deg\": 0.0\n"
                       "    },\n"
                       "    \"sn\": \"ARMCP9U0031509\",\n"
                       "    \"product_info\": \"DevType:Mid-360s FmType:App FmVer:35010113 BuildTime:2026/09/18\",\n"
                       "    \"mac\": [\n        52,\n        145,\n        240,\n        238,\n        204,\n        127\n    ],\n"
                       "    \"cur_work_state\": ") +
           std::to_string(state) +
           ",\n"
           "    \"core_temp\": " +
           std::to_string(temp) +
           ",\n"
           "    \"powerup_cnt\": 52,\n"
           "    \"local_time_now\": 23265571000,\n"
           "    \"time_offset\": -7,\n"
           "    \"status_code\": \"0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0\",\n"
           "    \"lidar_diag_status\": 0,\n"
           "    \"FW_TYPE\": 1,\n"
           "    \"hms_code\": [\n" +
           hms +
           "\n    ]\n"
           "}";
}

const char *kBatteryHms = "        18219012,\n        34996227,\n        34603011,\n        67174402,\n"
                          "        0,\n        0,\n        0,\n        0"; // 0x01160004 0x02160003 0x02100003 0x04010002
const char *kLinkHms = "        67174402,\n        0,\n        0,\n        0,\n        0,\n        0,\n        0,\n        0";
const char *kNoHms = "        0,\n        0,\n        0,\n        0,\n        0,\n        0,\n        0,\n        0";

void TestParse()
{
    printf("the SDK's status JSON\n");
    LivoxStatus s;
    CHECK(ParseStatusJson(StatusJson(4, 5586, kBatteryHms).c_str(), s), "parses");
    CHECK(s.work_state == 4u && s.core_temp_centi == 5586 && s.diag_status == 0u, "state, temperature, diag");
    CHECK(s.hms && (*s.hms)[0] == 0x01160004u && (*s.hms)[1] == 0x02160003u && (*s.hms)[2] == 0x02100003u &&
              (*s.hms)[3] == 0x04010002u && (*s.hms)[4] == 0,
          "codes");

    std::string good = StatusJson(2, 5475, kLinkHms);
    const char *bad[] = {
        "",
        "[]",
        "{\"sn\": \"x\"}",                                  // none of the keys
        "{\"cur_work_state\": 2,}",                         // trailing comma
        "{\"cur_work_state\": -1}",                         // negative
        "{\"cur_work_state\": 2.5}",                        // a fraction
        "{\"core_temp\": 99999999999}",                     // past int32
        "{\"hms_code\": [1, 2, 3]}",                        // 3 codes, not 8
        "{\"hms_code\": [1, 2, 3, 4, 5, 6, 7, 8, 9]}",      // 9 codes
        "{\"cur_work_state\": 2} x",                        // text after the object
        "{\"a\": {\"b\": {\"c\": {\"d\": {\"e\": {\"f\": {\"g\": {\"h\": {\"i\": {\"j\": {\"k\": {\"l\": {\"m\": "
        "{\"n\": {\"o\": {\"p\": {\"q\": 1}}}}}}}}}}}}}}}}}, \"cur_work_state\": 2}", // nested too deep
    };
    for (const char *b : bad)
    {
        LivoxStatus x;
        CHECK(!ParseStatusJson(b, x), "rejects %s", b);
    }
    for (size_t cut = 0; cut < good.size(); cut += 7) // a message cut anywhere
    {
        LivoxStatus x;
        CHECK(!ParseStatusJson(good.substr(0, cut).c_str(), x), "rejects the first %zu bytes", cut);
    }
    LivoxStatus x;
    CHECK(!ParseStatusJson(nullptr, x), "null");
    CHECK(ParseStatusJson("{\"cur_work_state\": 1, \"note\": \"a \\\"quoted\\\" } text\"}", x) && x.work_state == 1u,
          "escaped quotes and braces inside strings");
}

void TestInternalInfo()
{
    printf("the internal-info key-value list\n");
    std::vector<uint8_t> d;
    auto kv = [&](uint16_t key, const std::vector<uint8_t> &value) {
        d.push_back(key & 0xff);
        d.push_back(key >> 8);
        d.push_back(value.size() & 0xff);
        d.push_back(value.size() >> 8);
        d.insert(d.end(), value.begin(), value.end());
    };
    auto le32 = [](uint32_t v) {
        return std::vector<uint8_t>{(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    };
    kv(0x8000, std::vector<uint8_t>(16, 'A')); // sn: skipped
    kv(0x8006, {4});
    kv(0x8007, le32(5586));
    kv(0x800E, {0x20, 0x00});
    std::vector<uint8_t> hms;
    for (uint32_t c : {0x01160004u, 0x02160003u, 0x02100003u, 0x04010002u, 0u, 0u, 0u, 0u})
    {
        std::vector<uint8_t> b = le32(c);
        hms.insert(hms.end(), b.begin(), b.end());
    }
    kv(0x8011, hms);
    LivoxStatus s;
    CHECK(ParseInternalInfo(d.data(), d.size(), 5, s), "parses");
    CHECK(s.work_state == 4u && s.core_temp_centi == 5586 && s.diag_status == 0x20u && s.hms &&
              (*s.hms)[0] == 0x01160004u && (*s.hms)[3] == 0x04010002u,
          "the same status as the push");
    CHECK(!ParseInternalInfo(d.data(), d.size() - 1, 5, s), "an entry past the end");
    CHECK(!ParseInternalInfo(d.data(), d.size(), 6, s), "more entries than data");
    CHECK(!ParseInternalInfo(d.data(), 20, 1, s), "only keys dLidar does not read");
}

void TestDescribe()
{
    printf("Livox's meanings\n");
    CHECK(DescribeCode(0x01160004) == "fatal 0x0116 abnormal external voltage: check the external voltage (battery, cable)",
          "%s", DescribeCode(0x01160004).c_str());
    CHECK(DescribeCode(0x02160003) ==
              "error 0x0216 scan module abnormal, trying to recover: wait; if it lasts too long, restart the device",
          "%s", DescribeCode(0x02160003).c_str());
    CHECK(DescribeCode(0x02160004) == "fatal 0x0216 scan module abnormal: restart the device", "%s",
          DescribeCode(0x02160004).c_str());
    CHECK(DescribeCode(0x01160003) == "error 0x0116 abnormal external voltage: check the external voltage (battery, cable)",
          "another level of a known ID keeps its meaning");
    CHECK(DescribeCode(0x0abc0003) == "error 0x0abc (not in Livox's table)", "%s", DescribeCode(0x0abc0003).c_str());
    CHECK(DescribeCode(0x0abc0009) == "level 9 0x0abc (not in Livox's table)", "%s", DescribeCode(0x0abc0009).c_str());
    CHECK(WorkStateName(2) == "idle" && WorkStateName(4) == "error" && WorkStateName(7) == "state 7", "states");
}

void TestFreshness()
{
    printf("state, freshness: no status for 5 s means unknown\n");
    using namespace std::chrono;
    LivoxHealthTracker t;
    LivoxStatus s;
    CHECK(ParseStatusJson(StatusJson(1, 4000, kNoHms).c_str(), s), "sampling");
    steady_clock::time_point t0 = steady_clock::now();
    t.Update(s, t0);
    std::optional<SensorHealth> h = t.Health(t0 + seconds(5));
    CHECK(h && h->state == "sampling" && !h->fault, "state named");
    CHECK(t.WorkState(t0 + seconds(5)) == 1u, "work state 1");
    CHECK(!t.Health(t0 + seconds(6)) && !t.WorkState(t0 + seconds(6)) && t.HasStatus(), "stale: unknown");
    CHECK(ParseStatusJson(StatusJson(2, 4000, kNoHms).c_str(), s), "idle");
    t.Update(s, t0 + seconds(7));
    h = t.Health(t0 + seconds(7));
    CHECK(h && h->state == "idle", "fresh again, idle");
}

void TestTracker()
{
    printf("journal lines and health generations\n");
    LivoxHealthTracker t;
    CHECK(!t.Health() && !t.HasStatus(), "nothing before the first status");
    LivoxStatus s;

    // The battery fault (2026-12-09).
    CHECK(ParseStatusJson(StatusJson(4, 5586, kBatteryHms).c_str(), s), "battery status");
    std::optional<std::string> line = t.Update(s);
    const std::string battery =
        "Mid-360S state error, core 55.86 C; fatal 0x0116 abnormal external voltage: check the external voltage "
        "(battery, cable); error 0x0210 scan module abnormal, trying to recover: wait; if it lasts too long, restart "
        "the device; error 0x0216 scan module abnormal, trying to recover: wait; if it lasts too long, restart the "
        "device; warning 0x0401 communication link was down, now recovered: check the communication link";
    CHECK(line && *line == "ERROR: " + battery, "%s", line ? line->c_str() : "no line");
    std::optional<SensorHealth> h = t.Health();
    CHECK(h && h->fault && h->generation == 1 && h->text == battery, "fault, generation 1");

    // The same again, warmer: no line, same generation.
    CHECK(ParseStatusJson(StatusJson(4, 5600, kBatteryHms).c_str(), s), "again");
    CHECK(!t.Update(s), "no line for the same state and codes");
    h = t.Health();
    CHECK(h && h->fault && h->generation == 1 && h->text.find("core 56.00 C") != std::string::npos, "same generation");
    CHECK(h && h->core_temp_c && *h->core_temp_c == 56.0, "core temperature as a number");

    // A new error code appears: a new generation.
    std::string more = "        18219012,\n        34996227,\n        34996227,\n        0,\n"
                       "        0,\n        0,\n        0,\n        0"; // 0x01160004, 0x02160003 twice
    CHECK(ParseStatusJson(StatusJson(4, 5600, more).c_str(), s), "fewer codes");
    CHECK(t.Update(s) && t.Health()->generation == 1, "codes gone: a line, no new fault");
    CHECK(ParseStatusJson(StatusJson(4, 5600, kBatteryHms).c_str(), s), "codes back");
    CHECK(t.Update(s) && t.Health()->generation == 2, "an error code back: a new fault");

    // After the battery swap: idle with the link warning only.
    CHECK(ParseStatusJson(StatusJson(2, 5475, kLinkHms).c_str(), s), "idle");
    line = t.Update(s);
    CHECK(line && *line == "Mid-360S state idle, core 54.75 C; warning 0x0401 communication link was down, now "
                           "recovered: check the communication link",
          "%s", line ? line->c_str() : "no line");
    h = t.Health();
    CHECK(h && !h->fault && h->generation == 2, "no fault");

    // Cleared.
    CHECK(ParseStatusJson(StatusJson(2, 5475, kNoHms).c_str(), s), "clear");
    line = t.Update(s);
    CHECK(line && *line == "Mid-360S state idle, core 54.75 C, no fault codes", "%s", line ? line->c_str() : "no line");

    // The error state alone is a fault; a status without a state keeps the last one.
    CHECK(ParseStatusJson(StatusJson(4, 5475, kNoHms).c_str(), s), "error state");
    line = t.Update(s);
    CHECK(line && line->rfind("ERROR: Mid-360S state error", 0) == 0 && t.Health()->fault && t.Health()->generation == 3,
          "error state: a new fault");
    LivoxStatus partial;
    partial.core_temp_centi = 5000;
    CHECK(!t.Update(partial) && t.Health()->fault && t.Health()->text.find("state error, core 50.00 C") != std::string::npos,
          "keys missing keep their values");

    // A warning code warns once, where it appears: the Mid-360S keeps 0x0401
    // until its next power-up, through every state change of a recording.
    {
        LivoxHealthTracker w;
        CHECK(ParseStatusJson(StatusJson(2, 5598, kLinkHms).c_str(), s), "idle with the link warning");
        line = w.Update(s);
        CHECK(line && line->rfind("WARNING: Mid-360S state idle, core 55.98 C; warning 0x0401", 0) == 0, "%s",
              line ? line->c_str() : "no line");
        CHECK(ParseStatusJson(StatusJson(6, 5610, kLinkHms).c_str(), s), "motor start-up");
        line = w.Update(s);
        CHECK(line && line->rfind("Mid-360S state motor start-up, core 56.10 C; warning 0x0401", 0) == 0, "%s",
              line ? line->c_str() : "no line");
        CHECK(ParseStatusJson(StatusJson(1, 5623, kLinkHms).c_str(), s), "sampling");
        line = w.Update(s);
        CHECK(line && line->rfind("Mid-360S state sampling", 0) == 0 && !w.Health()->fault, "%s",
              line ? line->c_str() : "no line");
        // A held error code keeps ERROR on every line, even after the state changes.
        std::string err = "        34603011,\n        67174402,\n        0,\n        0,\n        0,\n        0,\n"
                          "        0,\n        0"; // 0x02100003, 0x04010002
        CHECK(ParseStatusJson(StatusJson(1, 5623, err).c_str(), s), "an error code appears");
        line = w.Update(s);
        CHECK(line && line->rfind("ERROR: Mid-360S state sampling", 0) == 0 && w.Health()->fault, "%s",
              line ? line->c_str() : "no line");
        CHECK(ParseStatusJson(StatusJson(2, 5623, err).c_str(), s), "idle, error still held");
        line = w.Update(s);
        CHECK(line && line->rfind("ERROR: Mid-360S state idle", 0) == 0, "%s", line ? line->c_str() : "no line");
    }

    // Warnings for the phone: a warning code other than 0x0401, once per appearance.
    {
        LivoxHealthTracker w;
        CHECK(ParseStatusJson(StatusJson(2, 5598, kLinkHms).c_str(), s), "link only");
        w.Update(s);
        CHECK(!w.Health()->warning && w.Health()->warning_generation == 0, "0x0401 is journal-only");
        std::string dirty = "        67174402,\n        17039362,\n        0,\n        0,\n        0,\n        0,\n"
                            "        0,\n        0"; // 0x04010002, 0x01040002
        CHECK(ParseStatusJson(StatusJson(1, 5600, dirty).c_str(), s), "window dirty");
        line = w.Update(s);
        CHECK(line && line->rfind("WARNING: Mid-360S state sampling", 0) == 0 &&
                  line->find("warning 0x0104 window dirty, point cloud less reliable: clean the window") != std::string::npos,
              "%s", line ? line->c_str() : "no line");
        CHECK(w.Health()->warning && !w.Health()->fault && w.Health()->warning_generation == 1, "a warning, generation 1");
        CHECK(ParseStatusJson(StatusJson(2, 5600, dirty).c_str(), s), "still dirty");
        w.Update(s);
        CHECK(w.Health()->warning && w.Health()->warning_generation == 1, "held: the same generation");
        CHECK(ParseStatusJson(StatusJson(2, 5600, kLinkHms).c_str(), s), "cleaned");
        w.Update(s);
        CHECK(!w.Health()->warning && w.Health()->warning_generation == 1, "cleaned: no warning");
        CHECK(ParseStatusJson(StatusJson(2, 5600, dirty).c_str(), s), "dirty again");
        w.Update(s);
        CHECK(w.Health()->warning && w.Health()->warning_generation == 2, "back: a new generation");
        LivoxHealthTracker start;
        start.Update(s);
        CHECK(start.Health()->warning && start.Health()->warning_generation == 1, "held at the first status: new");
    }

    // The first status of a healthy sensor: a line without a prefix, no fault.
    LivoxHealthTracker fresh;
    CHECK(ParseStatusJson(StatusJson(1, 5000, kNoHms).c_str(), s), "sampling");
    line = fresh.Update(s);
    CHECK(line && *line == "Mid-360S state sampling, core 50.00 C, no fault codes" && !fresh.Health()->fault &&
              fresh.Health()->generation == 0,
          "%s", line ? line->c_str() : "no line");
}
}

int main()
{
    TestFreshness();
    TestParse();
    TestInternalInfo();
    TestDescribe();
    TestTracker();
    return FinishTests("livox_health");
}
