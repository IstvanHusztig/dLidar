// PhoneServer + Mailbox (openspec phone-link-core, design D4/D5, specs/phone-api)
// with a fake Connection and a fake clock, no sockets: order and seq,
// progress at most 1 Hz and flushed before finalizing, dropped with the
// latest state kept, status.get never older than the events sent,
// pipelined responses in order, warnings and summary in status.get.
#include "adapters/phone/phone_server.h"
#include "adapters/phone/protocol_codec.h"
#include "../../check.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace dlidar;
using namespace dlidar::phone;
using Json = nlohmann::json;
using namespace std::chrono_literals;

namespace
{
struct FakeControl : DeviceControl
{
    DeviceStatus status;
    int starts = 0, stops = 0;
    DeviceStatus Status() const override { return status; }
    bool StartRecording(DeviceState *seen) override
    {
        if (seen)
            *seen = status.state;
        if (status.state != DeviceState::Idle && status.state != DeviceState::Error)
            return false;
        starts++;
        status.state = DeviceState::Preparing;
        return true;
    }
    void StopRecording() override { stops++; }
};

struct FakeSpace : StorageSpace
{
    std::optional<uint64_t> FreeBytes() const override { return 1000; }
};

struct FakeClock : ServerClock
{
    TimePoint now{};
    std::vector<TimePoint> wakes;
    TimePoint Now() const override { return now; }
    void WakeAt(TimePoint t) override { wakes.push_back(t); }
};

// Keeps what was sent; `stalled` means the client does not read.
struct FakeConnection : Connection
{
    std::string out;
    size_t taken = 0; // bytes of `out` already looked at by Lines()
    bool stalled = false;
    size_t unread = 0;
    bool closed = false;
    const char *Kind() const override { return "phone"; }

    void Send(const std::string &bytes) override
    {
        out += bytes;
        if (stalled)
            unread += bytes.size();
    }
    size_t Pending() const override { return unread; }
    void Close() override { closed = true; }

    // The messages sent since the last call.
    std::vector<Json> Lines()
    {
        std::vector<Json> v;
        size_t nl;
        while ((nl = out.find('\n', taken)) != std::string::npos)
        {
            v.push_back(Json::parse(out.substr(taken, nl - taken)));
            taken = nl + 1;
        }
        return v;
    }
};

struct Rig
{
    FakeControl control;
    FakeSpace space;
    DeviceApi api{control, &space, DeviceInfo{"v1", "unitree_l2", "unitree_l2", 3}};
    FakeClock clock;
    int wakes = 0;
    std::shared_ptr<Mailbox> mailbox = std::make_shared<Mailbox>([this] { wakes++; });
    PhoneEvents events{mailbox};
    PhoneServer server{api, mailbox, clock};
};

DeviceStatus Status(DeviceState state, int chunks = 0, uint64_t points = 0)
{
    DeviceStatus s;
    s.state = state;
    s.chunks = chunks;
    s.points = points;
    s.location = "/rec/";
    return s;
}

std::string Event(const Json &j)
{
    if (!j.contains("event"))
        return "response";
    if (j["event"] == "state")
        return "state:" + j["data"]["state"].get<std::string>();
    return j["event"].get<std::string>();
}

void TestOrderAndSeq()
{
    printf("a whole recording: order and seq\n");
    Rig r;
    FakeConnection c;
    r.server.OnOpen(c);
    r.events.OnState(Status(DeviceState::Preparing));
    r.events.OnState(Status(DeviceState::Recording));
    r.events.OnProgress(Status(DeviceState::Recording, 1, 100));
    r.events.OnWarning({WarningKind::LensDirty, "lens dirty"});
    r.events.OnState(Status(DeviceState::Finalizing, 1, 100));
    RecordingSummary sum;
    sum.decision = "ok";
    r.events.OnSummary(sum);
    r.events.OnState(Status(DeviceState::Idle, 1, 100));
    CHECK(r.wakes == 1, "one wake for the batch (%d)", r.wakes);
    r.server.OnMailbox();

    std::vector<Json> v = c.Lines();
    std::vector<std::string> want{"state:preparing", "state:recording", "progress", "warning",
                                  "state:finalizing", "summary", "state:idle"};
    CHECK(v.size() == want.size(), "%zu events", v.size());
    for (size_t i = 0; i < v.size() && i < want.size(); i++)
    {
        CHECK(Event(v[i]) == want[i], "event %zu: %s", i, Event(v[i]).c_str());
        CHECK(v[i]["seq"] == i + 1 && !v[i].contains("dropped"), "seq %zu", i);
    }

    // A second batch wakes again; a new connection counts from 1.
    FakeConnection c2;
    r.server.OnOpen(c2);
    r.events.OnState(Status(DeviceState::Preparing));
    CHECK(r.wakes == 2, "second batch wakes");
    r.server.OnMailbox();
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["seq"] == 8, "first connection goes on");
    v = c2.Lines();
    CHECK(v.size() == 1 && v[0]["seq"] == 1, "a new connection starts at 1");
}

void TestProgressRate()
{
    printf("progress at most once per second, the last before finalizing\n");
    Rig r;
    FakeConnection c;
    r.server.OnOpen(c);
    r.events.OnState(Status(DeviceState::Recording));
    r.server.OnMailbox();
    c.Lines();

    // 14 chunks per second for 10 s; the loop runs every chunk and at wakes.
    int chunks = 0;
    for (int step = 0; step < 140; step++)
    {
        r.clock.now = ServerClock::TimePoint{} + std::chrono::milliseconds(step * 1000 / 14);
        chunks++;
        r.events.OnProgress(Status(DeviceState::Recording, chunks, chunks * 14000ull));
        r.server.OnMailbox();
        while (!r.clock.wakes.empty() && r.clock.wakes.front() <= r.clock.now)
        {
            r.clock.wakes.erase(r.clock.wakes.begin());
            r.server.OnWake();
        }
    }
    r.events.OnState(Status(DeviceState::Finalizing, chunks, chunks * 14000ull));
    r.server.OnMailbox();
    std::vector<Json> v = c.Lines();
    int progress = 0;
    for (size_t i = 0; i + 1 < v.size(); i++)
        progress += Event(v[i]) == "progress";
    CHECK(progress >= 9 && progress <= 11, "%d progress events in 10 s", progress);
    CHECK(v.size() >= 2 && Event(v[v.size() - 2]) == "progress" && v[v.size() - 2]["data"]["chunks"] == chunks,
          "the final count right before finalizing");
    CHECK(Event(v.back()) == "state:finalizing", "then finalizing");
    for (size_t i = 0; i < v.size(); i++)
        CHECK(v[i]["seq"] == i + 2, "seq without gaps (the recording state was 1)");

    r.server.OnWake();
    CHECK(c.Lines().empty(), "no progress after finalizing");
}

void TestDropped()
{
    printf("a client that does not read: dropped, latest state kept\n");
    Rig r;
    FakeConnection slow, fast;
    r.server.OnOpen(slow);
    r.server.OnOpen(fast);
    slow.stalled = true;
    slow.unread = PhoneServer::kEventBacklogBytes + 1;

    r.events.OnState(Status(DeviceState::Preparing));
    r.events.OnState(Status(DeviceState::Recording));
    r.server.OnMailbox();
    for (int i = 1; i <= 5; i++)
    {
        r.clock.now += 2s;
        r.events.OnProgress(Status(DeviceState::Recording, i, i * 10ull));
        r.server.OnMailbox();
    }
    r.events.OnWarning({WarningKind::StorageSlow, "slow"});
    r.events.OnState(Status(DeviceState::Finalizing, 5, 50));
    r.events.OnSummary(RecordingSummary());
    r.events.OnState(Status(DeviceState::Idle, 5, 50));
    r.server.OnMailbox();

    CHECK(slow.Lines().empty(), "nothing sent while backlogged");
    CHECK(!r.server.Drained(), "held events count as not drained");
    std::vector<Json> f = fast.Lines();
    CHECK(f.size() == 11, "the other client gets everything (%zu)", f.size());

    // The client reads again: only the latest state, with the gap counted.
    slow.stalled = false;
    slow.unread = 0;
    r.server.OnWritable(slow);
    std::vector<Json> v = slow.Lines();
    CHECK(v.size() == 1 && Event(v[0]) == "state:idle", "latest state (%zu events)", v.size());
    CHECK(v.size() == 1 && v[0]["seq"] == 1 && v[0].value("dropped", 0) == 10, "dropped %d",
          v.empty() ? -1 : v[0].value("dropped", 0));
    CHECK(r.server.Drained(), "drained");

    // Responses are never dropped while backlogged.
    slow.stalled = true;
    slow.unread = PhoneServer::kEventBacklogBytes + 1;
    r.server.OnBytes(slow, "{\"v\":1,\"id\":5,\"cmd\":\"info.get\"}\n");
    v = slow.Lines();
    CHECK(v.size() == 1 && v[0]["id"] == 5, "response sent despite the backlog");

    // Backlogged during a recording: the latest progress is kept and comes
    // after the held state.
    r.events.OnState(Status(DeviceState::Preparing));
    r.events.OnState(Status(DeviceState::Recording));
    r.events.OnProgress(Status(DeviceState::Recording, 7, 70));
    r.server.OnMailbox();
    slow.unread = 0;
    r.clock.now += 2s;
    r.server.OnWritable(slow);
    v = slow.Lines();
    CHECK(v.size() == 2 && Event(v[0]) == "state:recording" && v[0].value("dropped", 0) == 1 &&
              Event(v[1]) == "progress" && v[1]["data"]["chunks"] == 7,
          "held state, then the held progress");
}

void TestMailboxOverflow()
{
    printf("mailbox overflow: counted for every client, latest state kept\n");
    Rig r;
    FakeConnection c;
    r.server.OnOpen(c);
    r.events.OnState(Status(DeviceState::Recording));
    for (size_t i = 0; i < Mailbox::kMaxEvents + 9; i++)
        r.events.OnWarning({WarningKind::StorageSlow, "slow " + std::to_string(i)});
    r.server.OnMailbox();
    std::vector<Json> v = c.Lines();
    CHECK(v.size() == Mailbox::kMaxEvents, "%zu events", v.size());
    CHECK(!v.empty() && Event(v[0]) == "state:recording" && v[0].value("dropped", 0) == 10,
          "the state kept, 10 dropped (%d)", v.empty() ? -1 : v[0].value("dropped", 0));

    // The latest sensor status is kept like the latest state.
    SensorStatus s;
    s.cause = "gone.";
    r.events.OnSensor(s);
    for (size_t i = 0; i < Mailbox::kMaxEvents + 1; i++)
        r.events.OnWarning({WarningKind::StorageSlow, "slow " + std::to_string(i)});
    r.server.OnMailbox();
    v = c.Lines();
    CHECK(!v.empty() && v[0]["event"] == "sensor" && v[0]["data"]["cause"] == "gone.", "the sensor status kept");

    // And the latest system health.
    SystemHealth h;
    h.cpu_temp_c = 61.5;
    r.events.OnSystem(h);
    for (size_t i = 0; i < Mailbox::kMaxEvents + 1; i++)
        r.events.OnWarning({WarningKind::StorageSlow, "slow " + std::to_string(i)});
    r.server.OnMailbox();
    v = c.Lines();
    CHECK(!v.empty() && v[0]["event"] == "system" && v[0]["data"]["cpu_temp_c"] == 61.5, "the system health kept");
}

void TestSystemHealth()
{
    printf("system: event, status.get field, hello, latest kept for a backlogged client\n");
    Rig r;
    FakeConnection c, slow;
    r.server.OnOpen(c);
    r.server.OnBytes(c, "{\"v\":1,\"id\":1,\"cmd\":\"status.get\"}\n");
    std::vector<Json> v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"].contains("system") && v[0]["result"]["system"].is_null(),
          "no reading yet: null");
    r.server.OnBytes(c, "{\"v\":1,\"id\":2,\"cmd\":\"hello\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["events"].size() == 6 && v[0]["result"]["events"][5] == "system",
          "hello lists the system event");

    r.server.OnOpen(slow);
    slow.stalled = true;
    slow.unread = PhoneServer::kEventBacklogBytes + 1;
    SystemHealth warm, hot;
    warm.cpu_temp_c = 47.9;
    warm.fan_percent = 29;
    warm.fan_rpm = 3180;
    hot.cpu_temp_c = 71.0;
    hot.fan_percent = 69;
    r.events.OnSystem(warm);
    r.events.OnSystem(hot);
    r.server.OnMailbox();
    v = c.Lines();
    CHECK(v.size() == 2 && v[0]["event"] == "system" && v[0]["data"]["cpu_temp_c"] == 47.9 &&
              v[0]["data"]["fan_percent"] == 29 && v[0]["data"]["fan_rpm"] == 3180,
          "the first reading");
    CHECK(v.size() == 2 && v[1]["data"]["fan_percent"] == 69 && v[1]["data"]["fan_rpm"].is_null(), "no rpm: null");
    r.server.OnBytes(c, "{\"v\":1,\"id\":3,\"cmd\":\"status.get\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["system"]["cpu_temp_c"] == 71.0, "status.get has the latest");

    slow.stalled = false;
    slow.unread = 0;
    CHECK(!r.server.Drained(), "a held system health counts as not drained");
    r.server.OnWritable(slow);
    CHECK(r.server.Drained(), "drained");
    v = slow.Lines();
    CHECK(v.size() == 1 && v[0]["event"] == "system" && v[0]["data"]["cpu_temp_c"] == 71.0 &&
              v[0].value("dropped", 0) == 1,
          "a backlogged client gets the latest, the older one counted");
}

void TestSensorStatus()
{
    printf("sensor: event, status.get field, latest kept for a backlogged client\n");
    Rig r;
    FakeConnection c, slow;
    r.server.OnOpen(c);
    r.server.OnBytes(c, "{\"v\":1,\"id\":1,\"cmd\":\"status.get\"}\n");
    std::vector<Json> v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["sensor"].is_null(), "no sensor status yet: null");
    r.server.OnBytes(c, "{\"v\":1,\"id\":2,\"cmd\":\"hello\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["events"].size() == 6 && v[0]["result"]["events"][4] == "sensor",
          "hello lists the sensor event");

    r.server.OnOpen(slow);
    slow.stalled = true;
    slow.unread = PhoneServer::kEventBacklogBytes + 1;
    SensorStatus gone;
    gone.cause = "the sensor sends no status: check its power and its Ethernet cable.";
    SensorStatus up;
    up.connected = true;
    up.health = SensorHealth{false, "Mid-360S state idle, no fault codes", 0, "idle"};
    r.events.OnSensor(gone);
    r.events.OnSensor(up);
    r.server.OnMailbox();
    v = c.Lines();
    CHECK(v.size() == 2 && v[0]["event"] == "sensor" && v[0]["data"]["connected"] == false &&
              v[0]["data"]["state"].is_null() && v[0]["data"]["cause"] == gone.cause,
          "not connected, with the cause");
    CHECK(v.size() == 2 && v[1]["data"]["connected"] == true && v[1]["data"]["state"] == "idle" &&
              v[1]["data"]["fault"] == false && v[1]["data"]["cause"].is_null(),
          "connected, idle");
    r.server.OnBytes(c, "{\"v\":1,\"id\":3,\"cmd\":\"status.get\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["sensor"]["state"] == "idle", "status.get has the latest");

    slow.stalled = false;
    slow.unread = 0;
    CHECK(!r.server.Drained(), "a held sensor status counts as not drained");
    r.server.OnWritable(slow);
    CHECK(r.server.Drained(), "drained");
    v = slow.Lines();
    CHECK(v.size() == 1 && v[0]["event"] == "sensor" && v[0]["data"]["state"] == "idle" && v[0].value("dropped", 0) == 1,
          "a backlogged client gets the latest, the older one counted");
}

void TestStatusAndRequests()
{
    printf("status.get from the events seen, pipelined requests in order\n");
    Rig r;
    r.control.status = Status(DeviceState::Idle);
    FakeConnection c;
    r.server.OnOpen(c);

    // The controller's idle is older than the preparing event already sent.
    r.events.OnState(Status(DeviceState::Preparing));
    r.server.OnMailbox();
    c.Lines();
    r.server.OnBytes(c, "{\"v\":1,\"id\":1,\"cmd\":\"status.get\"}\n");
    std::vector<Json> v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["state"] == "preparing", "never older than the events sent");
    CHECK(v.size() == 1 && v[0]["result"]["free_bytes"] == 1000, "free bytes live");

    // Pieces, several requests per write, an unreadable line between them.
    r.server.OnBytes(c, "{\"v\":1,\"id\":2,\"cmd\":\"hel");
    CHECK(c.Lines().empty(), "nothing before the newline");
    r.server.OnBytes(c, "lo\"}\n{\"v\":1,\"id\":3,\"cmd\":\"info.get\"}\nnot json\n{\"v\":1,\"id\":4,\"cmd\":\"status.get\"}\n"
                        "{\"v\":1,\"id\":5,\"cmd\":\"nope\"}\n");
    v = c.Lines();
    CHECK(v.size() == 5, "%zu responses", v.size());
    if (v.size() == 5)
    {
        CHECK(v[0]["id"] == 2 && v[0]["result"]["commands"].size() == 5, "hello");
        CHECK(v[1]["id"] == 3 && v[1]["result"]["sensor"] == "unitree_l2", "info.get");
        CHECK(v[2]["id"].is_null() && v[2]["error"]["code"] == "bad_request", "unreadable line in its place");
        CHECK(v[3]["id"] == 4 && v[3]["ok"] == true, "status.get");
        CHECK(v[4]["id"] == 5 && v[4]["error"]["code"] == "unknown_command", "unknown command");
    }
    r.server.OnBytes(c, std::string(5000, 'x') + "\n{\"v\":1,\"id\":6,\"cmd\":\"hello\"}\n");
    v = c.Lines();
    CHECK(v.size() == 2 && v[0]["error"]["code"] == "too_large" && v[0]["id"].is_null() && v[1]["id"] == 6,
          "too_large, then the next request");

    // Warnings and summary, recoverable; a new recording empties the warnings.
    r.events.OnWarning({WarningKind::LensDirty, "dirty"});
    RecordingSummary sum;
    sum.decision = "fine";
    r.events.OnSummary(sum);
    r.events.OnState(Status(DeviceState::Idle, 3, 30));
    r.server.OnMailbox();
    c.Lines();
    r.server.OnBytes(c, "{\"v\":1,\"id\":7,\"cmd\":\"status.get\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["warnings"].size() == 1 && v[0]["result"]["warnings"][0]["kind"] == "lens_dirty",
          "warning in status.get");
    CHECK(v.size() == 1 && v[0]["result"]["summary"]["decision"] == "fine" && v[0]["result"]["chunks"] == 3,
          "summary in status.get");
    r.events.OnState(Status(DeviceState::Preparing));
    r.server.OnMailbox();
    c.Lines();
    r.server.OnBytes(c, "{\"v\":1,\"id\":8,\"cmd\":\"status.get\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["warnings"].empty() && !v[0]["result"]["summary"].is_null(),
          "warnings emptied by a new recording, summary kept");

    r.server.OnClosed(c);
    CHECK(r.server.Connections() == 0, "closed");
    r.events.OnState(Status(DeviceState::Idle));
    r.server.OnMailbox(); // no client: nothing to deliver, no crash
    CHECK(r.server.Drained(), "drained without clients");
}
void TestRecordingCommands()
{
    printf("recording.start and recording.stop: answers, busy, log lines, hello\n");
    Rig r;
    FakeConnection c;
    r.server.OnOpen(c);
    std::ostringstream log;
    std::streambuf *old = std::cout.rdbuf(log.rdbuf());
    auto ask = [&](int id, const char *cmd, const char *extra = "") {
        r.server.OnBytes(c, "{\"v\":1,\"id\":" + std::to_string(id) + ",\"cmd\":\"" + cmd + "\"" + extra + "}\n");
        std::vector<Json> v = c.Lines();
        return v.empty() ? Json() : v.back();
    };

    r.control.status.state = DeviceState::Idle;
    Json j = ask(1, "recording.start");
    CHECK(j["id"] == 1 && j["ok"] == true && j["result"]["accepted"] == true && j["result"]["state"] == "idle",
          "start from idle: %s", j.dump().c_str());
    CHECK(r.control.starts == 1, "started once");
    r.control.status.state = DeviceState::Recording;
    j = ask(2, "recording.start");
    CHECK(j["result"]["accepted"] == false && j["result"]["state"] == "recording", "start while recording");
    j = ask(3, "recording.stop");
    CHECK(j["result"]["accepted"] == true && j["result"]["state"] == "recording" && r.control.stops == 1,
          "stop while recording");
    r.control.status.state = DeviceState::Finalizing;
    j = ask(4, "recording.start");
    CHECK(j["id"] == 4 && j["ok"] == false && j["error"]["code"] == "busy" &&
              j["error"]["message"].get<std::string>().find("saved") != std::string::npos,
          "busy while saving: %s", j.dump().c_str());
    j = ask(5, "recording.stop");
    CHECK(j["result"]["accepted"] == false && j["result"]["state"] == "finalizing", "stop while saving");
    r.control.status.state = DeviceState::Idle;
    j = ask(6, "recording.stop");
    CHECK(j["result"]["accepted"] == false && j["result"]["state"] == "idle", "stop while idle");
    j = ask(7, "recording.start", ",\"args\":{\"seconds\":10}");
    CHECK(j["ok"] == false && j["error"]["code"] == "bad_request", "unknown argument rejected");
    CHECK(r.control.starts == 1 && r.control.stops == 1, "nothing else called");
    j = ask(8, "hello");
    std::vector<std::string> cmds = j["result"]["commands"];
    CHECK(std::count(cmds.begin(), cmds.end(), "recording.start") == 1 &&
              std::count(cmds.begin(), cmds.end(), "recording.stop") == 1,
          "hello lists both");

    std::cout.rdbuf(old);
    std::string l = log.str();
    CHECK(l.find("phone: start\n") != std::string::npos, "log: start");
    CHECK(l.find("phone: start ignored, recording\n") != std::string::npos, "log: ignored");
    CHECK(l.find("phone: stop\n") != std::string::npos, "log: stop");
    CHECK(l.find("phone: start refused, the last recording is still being saved\n") != std::string::npos,
          "log: busy");
    CHECK(l.find("phone: stop ignored, idle\n") != std::string::npos, "log: stop ignored");
}
// A WifiManager whose joins end when the test says so.
struct FakeWifi : WifiManager
{
    WifiLink link{WifiState::Connected, "Home", "192.168.1.106"};
    std::vector<WifiNetwork> connects;
    std::function<void(const WifiResult &)> pending;
    std::optional<WifiResult> at_once; // ends inside Connect

    WifiLink Link() const override { return link; }
    void Connect(const WifiNetwork &n, std::chrono::seconds, std::function<void(const WifiResult &)> done) override
    {
        connects.push_back(n);
        if (at_once)
            done(*at_once);
        else
            pending = std::move(done);
    }
    void Finish(const WifiResult &r)
    {
        auto done = std::move(pending);
        pending = nullptr;
        done(r);
    }
};

// A server with Wi-Fi; posted functions wait in `posted` until RunPosted().
struct WifiRig : Rig
{
    FakeWifi wifi;
    WifiSetup setup{wifi};
    std::vector<std::function<void()>> posted;
    PhoneServer wserver{api, mailbox, clock, &setup, [this](std::function<void()> fn) { posted.push_back(std::move(fn)); }};

    void RunPosted()
    {
        std::vector<std::function<void()>> v;
        v.swap(posted);
        for (auto &fn : v)
            fn();
    }
};

Json Ask(PhoneServer &s, FakeConnection &c, int id, const std::string &cmd, const std::string &args = "")
{
    std::string line = "{\"v\":1,\"id\":" + std::to_string(id) + ",\"cmd\":\"" + cmd + "\"";
    if (!args.empty())
        line += ",\"args\":" + args;
    s.OnBytes(c, line + "}\n");
    std::vector<Json> v = c.Lines();
    return v.empty() ? Json() : v.back();
}

std::string WifiArgs(const std::string &ssid, const std::string &security, const std::string &psk)
{
    Json a;
    a["ssid"] = ssid;
    a["security"] = security;
    if (!psk.empty())
        a["psk"] = psk;
    return a.dump();
}

void TestWifiCommands()
{
    printf("wifi.connect and wifi.status: answers, busy, result to the requester only, log lines\n");
    {
        Rig plain;
        FakeConnection c;
        plain.server.OnOpen(c);
        std::vector<std::string> cmds = Ask(plain.server, c, 1, "hello")["result"]["commands"];
        CHECK(std::count(cmds.begin(), cmds.end(), "wifi.connect") == 0, "no Wi-Fi commands without a WifiSetup");
        CHECK(Ask(plain.server, c, 2, "wifi.status")["error"]["code"] == "unknown_command", "wifi.status unknown");
    }

    WifiRig r;
    FakeConnection c1, c2;
    r.wserver.OnOpen(c1);
    r.wserver.OnOpen(c2);
    std::ostringstream log;
    std::streambuf *old = std::cout.rdbuf(log.rdbuf());

    std::vector<std::string> cmds = Ask(r.wserver, c1, 1, "hello")["result"]["commands"];
    CHECK(std::count(cmds.begin(), cmds.end(), "wifi.connect") == 1 && std::count(cmds.begin(), cmds.end(), "wifi.status") == 1,
          "hello lists both");

    Json j = Ask(r.wserver, c1, 2, "wifi.status");
    CHECK(j["result"]["state"] == "connected" && j["result"]["ssid"] == "Home" && j["result"]["last"].is_null(),
          "status before: %s", j.dump().c_str());

    j = Ask(r.wserver, c1, 12, "wifi.connect", WifiArgs("Site", "wpa2-psk", "secret123"));
    CHECK(j["id"] == 12 && j["ok"] == true && j["result"]["accepted"] == true && j["result"]["timeout_s"] == 60,
          "accepted: %s", j.dump().c_str());
    CHECK(r.wifi.connects.size() == 1 && r.wifi.connects[0].ssid == "Site" &&
              r.wifi.connects[0].security == WifiSecurity::Wpa2Psk && r.wifi.connects[0].psk == "secret123",
          "passed on");
    j = Ask(r.wserver, c2, 3, "wifi.status");
    CHECK(j["result"]["state"] == "connecting" && j["result"]["ssid"] == "Site" && j["result"]["last"]["result"] == "pending",
          "status while joining: %s", j.dump().c_str());

    j = Ask(r.wserver, c2, 4, "wifi.connect", WifiArgs("Other", "open", ""));
    CHECK(j["id"] == 4 && j["ok"] == false && j["error"]["code"] == "busy", "busy: %s", j.dump().c_str());
    CHECK(r.wifi.connects.size() == 1, "the second join not started");

    // The result, while c1 is behind on its events: it goes out anyway.
    c1.stalled = true;
    c1.unread = PhoneServer::kEventBacklogBytes + 1;
    r.wifi.Finish(WifiResult{WifiOutcome::Connected, "192.168.1.50", ""});
    CHECK(c1.Lines().empty(), "nothing before the loop runs it");
    r.RunPosted();
    std::vector<Json> got = c1.Lines();
    CHECK(got.size() == 1 && got[0]["event"] == "result" && got[0]["op"] == 12 && got[0]["ok"] == true &&
              got[0]["result"]["ssid"] == "Site" && got[0]["result"]["ip"] == "192.168.1.50" && got[0]["seq"] == 1,
          "result to the requester: %s", got.empty() ? "none" : got[0].dump().c_str());
    CHECK(c2.Lines().empty(), "nothing to the other client");
    c1.stalled = false;
    c1.unread = 0;

    // Seq goes on for the requester only.
    r.events.OnState(Status(DeviceState::Preparing));
    r.wserver.OnMailbox();
    got = c1.Lines();
    CHECK(got.size() == 1 && got[0]["seq"] == 2, "c1's next event is seq 2");
    got = c2.Lines();
    CHECK(got.size() == 1 && got[0]["seq"] == 1, "c2's first event is seq 1");

    j = Ask(r.wserver, c2, 5, "wifi.status");
    CHECK(j["result"]["last"]["ssid"] == "Site" && j["result"]["last"]["result"] == "connected", "last connected");

    // A requester that closes before the result: only logged.
    j = Ask(r.wserver, c2, 6, "wifi.connect", WifiArgs("Cafe", "wpa3-sae", "jelszo-123"));
    CHECK(j["result"]["accepted"] == true, "accepted from c2");
    r.wserver.OnClosed(c2);
    r.wifi.Finish(WifiResult{WifiOutcome::WrongPassword, "", ""});
    r.RunPosted();
    CHECK(c1.Lines().empty(), "the other client gets nothing");
    j = Ask(r.wserver, c1, 7, "wifi.status");
    CHECK(j["result"]["last"]["ssid"] == "Cafe" && j["result"]["last"]["result"] == "wrong_password",
          "the lost result in status: %s", j.dump().c_str());

    // A join that ends inside Connect: the answer still comes first.
    r.wifi.at_once = WifiResult{WifiOutcome::Failed, "", "NetworkManager is not running"};
    r.wserver.OnBytes(c1, "{\"v\":1,\"id\":8,\"cmd\":\"wifi.connect\",\"args\":" + WifiArgs("Home", "open", "") + "}\n");
    r.RunPosted();
    got = c1.Lines();
    CHECK(got.size() == 2 && got[0]["id"] == 8 && got[1]["event"] == "result" && got[1]["op"] == 8 &&
              got[1]["error"]["code"] == "failed" && got[1]["error"]["message"] == "NetworkManager is not running",
          "answer, then result");

    std::cout.rdbuf(old);
    std::string l = log.str();
    CHECK(l.find("phone: wifi.connect Site (wpa2-psk)\n") != std::string::npos, "log: request");
    CHECK(l.find("phone: wifi.connect Other refused, another Wi-Fi join is running\n") != std::string::npos,
          "log: busy");
    CHECK(l.find("Wi-Fi: connected to Site, 192.168.1.50\n") != std::string::npos, "log: connected");
    CHECK(l.find("Wi-Fi: Cafe: wrong password\n") != std::string::npos, "log: wrong password");
    CHECK(l.find("Wi-Fi: Home: failed: NetworkManager is not running\n") != std::string::npos, "log: failed");
    CHECK(l.find("secret123") == std::string::npos && l.find("jelszo-123") == std::string::npos, "no password logged");
}

void TestWifiBadArguments()
{
    printf("wifi.connect arguments: bad_request names the argument, never the password\n");
    WifiRig r;
    FakeConnection c;
    r.wserver.OnOpen(c);
    std::ostringstream log;
    std::streambuf *old = std::cout.rdbuf(log.rdbuf());
    const std::string marker = "MARKER-pw-7f3a";

    struct Case
    {
        const char *what;
        std::string args;
        const char *names;
    } cases[] = {
        {"short psk", WifiArgs("Home", "wpa2-psk", "short7!"), "\"psk\""},
        {"psk with open", WifiArgs("Home", "open", marker), "\"psk\""},
        {"psk missing", WifiArgs("Home", "wpa3-sae", ""), "\"psk\""},
        {"unknown security", WifiArgs("Home", "wep", marker), "\"security\""},
        {"security missing", "{\"ssid\":\"Home\",\"psk\":\"" + marker + "\"}", "\"security\""},
        {"ssid missing", "{\"security\":\"wpa2-psk\",\"psk\":\"" + marker + "\"}", "\"ssid\""},
        {"ssid too long", WifiArgs(std::string(33, 's'), "wpa2-psk", marker), "\"ssid\""},
        {"psk not a string", "{\"ssid\":\"Home\",\"security\":\"wpa2-psk\",\"psk\":123456789}", "\"psk\""},
        {"psk with a control character", WifiArgs("Home", "wpa2-psk", marker + "\t"), "\"psk\""},
        {"unknown argument", "{\"ssid\":\"Home\",\"security\":\"wpa2-psk\",\"psk\":\"" + marker + "\",\"password\":1}",
         "\"password\""},
    };
    int id = 1;
    for (const Case &k : cases)
    {
        Json j = Ask(r.wserver, c, id++, "wifi.connect", k.args);
        CHECK(j["ok"] == false && j["error"]["code"] == "bad_request", "%s: %s", k.what, j.dump().c_str());
        CHECK(j["error"]["message"].get<std::string>().find(k.names) != std::string::npos, "%s: names %s: %s", k.what,
              k.names, j.dump().c_str());
    }
    CHECK(r.wifi.connects.empty(), "no join started");

    // The marker through every outcome of a valid request too.
    const WifiOutcome outcomes[] = {WifiOutcome::Connected, WifiOutcome::WrongPassword, WifiOutcome::NotFound,
                                    WifiOutcome::Timeout, WifiOutcome::Failed};
    for (WifiOutcome o : outcomes)
    {
        Json j = Ask(r.wserver, c, id++, "wifi.connect", WifiArgs("Home", "wpa2-psk", marker));
        CHECK(j["result"]["accepted"] == true, "accepted");
        Ask(r.wserver, c, id++, "wifi.connect", WifiArgs("Home", "wpa2-psk", marker)); // busy
        r.wifi.Finish(WifiResult{o, "192.168.1.50", ""});
        r.RunPosted();
        Ask(r.wserver, c, id++, "wifi.status");
    }
    std::cout.rdbuf(old);
    CHECK(c.out.find(marker) == std::string::npos, "the password in nothing sent");
    CHECK(log.str().find(marker) == std::string::npos, "the password in no log line");
}

struct FakeLog : LogReader
{
    std::vector<LogQuery> queries;
    enum
    {
        Page,
        BadCursor,
        Unavailable,
        Other
    } mode = Page;
    LogPage Read(const LogQuery &q) override
    {
        queries.push_back(q);
        if (mode == BadCursor)
            throw LogCursorError("\"before\" is not a log cursor");
        if (mode == Unavailable)
            throw LogUnavailable("cannot open the journal: Permission denied");
        if (mode == Other)
            throw std::runtime_error("something else");
        LogPage p;
        p.entries.push_back(LogEntry{1762246526123, "36276c97", LogLevel::Warning, LogSource::Dlidar, "WARNING: x", "c1"});
        p.more = "c1";
        return p;
    }
};

void TestLogGet()
{
    printf("log.get: the query passed through, the page, bad cursor, unavailable, hello\n");
    {
        Rig plain;
        FakeConnection c;
        plain.server.OnOpen(c);
        std::vector<std::string> cmds = Ask(plain.server, c, 1, "hello")["result"]["commands"];
        CHECK(std::count(cmds.begin(), cmds.end(), "log.get") == 0, "no log.get without a LogReader");
        CHECK(Ask(plain.server, c, 2, "log.get")["error"]["code"] == "unknown_command", "log.get unknown");
    }
    Rig r;
    FakeLog log;
    PhoneServer server{r.api, r.mailbox, r.clock, nullptr, nullptr, &log};
    FakeConnection c;
    server.OnOpen(c);
    std::ostringstream out;
    std::streambuf *old = std::cout.rdbuf(out.rdbuf());

    std::vector<std::string> cmds = Ask(server, c, 1, "hello")["result"]["commands"];
    CHECK(std::count(cmds.begin(), cmds.end(), "log.get") == 1, "hello lists log.get");

    Json j = Ask(server, c, 2, "log.get");
    CHECK(j["ok"] == true && j["result"]["entries"].size() == 1 && j["result"]["more"] == "c1" &&
              j["result"]["entries"][0]["level"] == "warning",
          "page: %s", j.dump().c_str());
    CHECK(log.queries.size() == 1 && !log.queries[0].before && log.queries[0].limit == 50 &&
              log.queries[0].min_level == LogLevel::Info,
          "defaults passed");
    Ask(server, c, 3, "log.get", R"({"before":"c1","limit":7,"level":"error"})");
    CHECK(log.queries.size() == 2 && log.queries[1].before == std::string("c1") && log.queries[1].limit == 7 &&
              log.queries[1].min_level == LogLevel::Error,
          "arguments passed");

    j = Ask(server, c, 4, "log.get", R"({"limit":0})");
    CHECK(j["error"]["code"] == "bad_request" && j["error"]["message"].get<std::string>().find("\"limit\"") != std::string::npos &&
              log.queries.size() == 2,
          "bad limit, nothing read: %s", j.dump().c_str());
    j = Ask(server, c, 5, "log.get", R"({"since":1})");
    CHECK(j["error"]["code"] == "bad_request", "unknown argument");

    log.mode = FakeLog::BadCursor;
    j = Ask(server, c, 6, "log.get", R"({"before":"garbage"})");
    CHECK(j["id"] == 6 && j["error"]["code"] == "bad_request" &&
              j["error"]["message"].get<std::string>().find("\"before\"") != std::string::npos,
          "bad cursor: %s", j.dump().c_str());
    log.mode = FakeLog::Unavailable;
    j = Ask(server, c, 7, "log.get");
    CHECK(j["error"]["code"] == "unavailable" && j["error"]["message"] == "cannot open the journal: Permission denied",
          "unavailable: %s", j.dump().c_str());
    log.mode = FakeLog::Other;
    j = Ask(server, c, 8, "log.get");
    CHECK(j["error"]["code"] == "unavailable", "any other failure: %s", j.dump().c_str());
    CHECK(Ask(server, c, 9, "status.get")["ok"] == true, "status.get still answers");
    std::cout.rdbuf(old);
    CHECK(out.str().empty(), "log.get prints nothing: %s", out.str().c_str());
}
} // namespace

// system.shutdown: only with power control; accepted at once, a second
// request while one is under way is not.
void TestShutdown()
{
    printf("system.shutdown: hello, answer, second request, log lines\n");
    {
        Rig plain;
        FakeConnection c;
        plain.server.OnOpen(c);
        std::vector<std::string> cmds = Ask(plain.server, c, 1, "hello")["result"]["commands"];
        CHECK(std::count(cmds.begin(), cmds.end(), "system.shutdown") == 0, "not listed without power control");
        CHECK(Ask(plain.server, c, 2, "system.shutdown")["error"]["code"] == "unknown_command", "unknown");
    }
    struct FakePower : PowerControl
    {
        int requests = 0;
        bool RequestShutdown() override { return ++requests == 1; }
    };
    Rig r;
    FakePower power;
    DeviceApi api{r.control, &r.space, DeviceInfo{"v1", "unitree_l2", "unitree_l2", 3}, &power};
    PhoneServer server{api, r.mailbox, r.clock};
    FakeConnection c;
    server.OnOpen(c);
    std::ostringstream out;
    std::streambuf *old = std::cout.rdbuf(out.rdbuf());
    std::vector<std::string> cmds = Ask(server, c, 1, "hello")["result"]["commands"];
    CHECK(std::count(cmds.begin(), cmds.end(), "system.shutdown") == 1, "hello lists it");
    r.control.status.state = DeviceState::Recording;
    Json j = Ask(server, c, 5, "system.shutdown");
    CHECK(j.dump() == "{\"id\":5,\"ok\":true,\"result\":{\"accepted\":true}}", "answer: %s", j.dump().c_str());
    j = Ask(server, c, 6, "system.shutdown");
    CHECK(j["ok"] == true && j["result"]["accepted"] == false && power.requests == 2, "second: %s", j.dump().c_str());
    j = Ask(server, c, 7, "system.shutdown", "{\"delay\":1}");
    CHECK(j["ok"] == false && j["error"]["code"] == "bad_request" && power.requests == 2, "argument rejected");
    std::cout.rdbuf(old);
    std::string l = out.str();
    CHECK(l.find("phone: shutdown, saving any recording and powering down\n") != std::string::npos, "log: shutdown");
    CHECK(l.find("phone: shutdown ignored, one is already under way\n") != std::string::npos, "log: ignored");
}

// A ScanStore with `n` folders scan-<i>, newest first, cursor = the name.
struct FakeScanStore : ScanStore
{
    std::vector<std::string> names;
    std::vector<std::string> deleted;
    bool List(const ScanQuery &q, ScanPage &page, std::string &error) override
    {
        page = ScanPage();
        size_t i = 0;
        if (q.before)
        {
            auto it = std::find(names.begin(), names.end(), *q.before);
            if (it == names.end())
                return error = "bad cursor", false;
            i = (size_t)(it - names.begin()) + 1;
        }
        for (; i < names.size() && (int)page.scans.size() < q.limit; i++)
            page.scans.push_back({names[i], 1765100000 + (int64_t)i, 1000 + i, names[i]});
        if (i < names.size())
            page.more = names[i - 1];
        return true;
    }
    ScanSummary summary; // what Summary gives for any listed name
    ScanResult Summary(const std::string &name, ScanSummary &out, std::string &) override
    {
        if (std::find(names.begin(), names.end(), name) == names.end())
            return ScanResult::NotFound;
        out = summary;
        return ScanResult::Ok;
    }
    ScanResult Rename(const std::string &name, const std::string &new_name, std::string &) override
    {
        auto it = std::find(names.begin(), names.end(), name);
        if (it == names.end())
            return ScanResult::NotFound;
        if (std::find(names.begin(), names.end(), new_name) != names.end())
            return ScanResult::Exists;
        *it = new_name;
        return ScanResult::Ok;
    }
    ScanResult Delete(const std::string &name, std::string &error) override
    {
        if (name == "stuck")
            return error = "cannot delete stuck: Permission denied", ScanResult::Failed;
        auto it = std::find(names.begin(), names.end(), name);
        if (it == names.end())
            return ScanResult::NotFound;
        names.erase(it);
        deleted.push_back(name);
        return ScanResult::Ok;
    }
    std::optional<std::string> FolderName(const std::string &location) const override
    {
        if (location.rfind("/rec/", 0) != 0 || location.size() == 5)
            return std::nullopt;
        return location.substr(5);
    }
};

void TestScans()
{
    printf("scans.list / scans.rename / scans.delete: hello, paging, size, errors, log lines\n");
    {
        Rig plain;
        FakeConnection c;
        plain.server.OnOpen(c);
        std::vector<std::string> cmds = Ask(plain.server, c, 1, "hello")["result"]["commands"];
        CHECK(std::count(cmds.begin(), cmds.end(), "scans.list") == 0, "not listed without Scans");
    }
    Rig r;
    FakeScanStore store;
    for (int i = 30; i >= 1; i--)
        store.names.push_back("dLidar-scan-" + std::to_string(10000 + i).substr(1));
    Scans scans(r.control, store);
    PhoneServer server{r.api, r.mailbox, r.clock, nullptr, nullptr, nullptr, &scans};
    FakeConnection c;
    server.OnOpen(c);
    std::ostringstream out, err;
    std::streambuf *old = std::cout.rdbuf(out.rdbuf());
    std::streambuf *old_err = std::cerr.rdbuf(err.rdbuf());

    std::vector<std::string> cmds = Ask(server, c, 1, "hello")["result"]["commands"];
    CHECK(std::count(cmds.begin(), cmds.end(), "scans.list") == 1 && std::count(cmds.begin(), cmds.end(), "scans.rename") == 1 &&
              std::count(cmds.begin(), cmds.end(), "scans.delete") == 1 &&
              std::count(cmds.begin(), cmds.end(), "scans.summary") == 1,
          "hello lists the four");

    r.control.status.state = DeviceState::Recording;
    r.control.status.location = "/rec/dLidar-scan-0030";
    Json j = Ask(server, c, 2, "scans.list");
    CHECK(j["ok"] == true && j["result"]["scans"].size() == 20 && j["result"]["more"] == "dLidar-scan-0011",
          "default page of 20: %s", j.dump().substr(0, 200).c_str());
    CHECK(j["result"]["scans"][0] ==
              Json::parse(R"({"name":"dLidar-scan-0030","modified":1765100000,"bytes":1000,"recording":true})"),
          "first entry: %s", j["result"]["scans"][0].dump().c_str());
    CHECK(j["result"]["scans"][1]["recording"] == false, "others not recording");
    j = Ask(server, c, 3, "scans.list", "{\"before\":\"dLidar-scan-0011\",\"limit\":50}");
    CHECK(j["result"]["scans"].size() == 10 && j["result"]["more"].is_null(), "last page");
    CHECK(Ask(server, c, 4, "scans.list", "{\"limit\":51}")["error"]["code"] == "bad_request", "limit too big");
    CHECK(Ask(server, c, 5, "scans.list", "{\"before\":7}")["error"]["code"] == "bad_request", "before not a string");
    CHECK(Ask(server, c, 6, "scans.list", "{\"before\":\"x\"}")["error"]["code"] == "bad_request", "unknown cursor");

    // Busy for the scan being recorded, with a warning in the log.
    j = Ask(server, c, 7, "scans.delete", "{\"name\":\"dLidar-scan-0030\"}");
    CHECK(j["ok"] == false && j["error"]["code"] == "busy", "delete busy: %s", j.dump().c_str());
    j = Ask(server, c, 8, "scans.rename", "{\"name\":\"dLidar-scan-0030\",\"new_name\":\"x\"}");
    CHECK(j["error"]["code"] == "busy", "rename busy");
    CHECK(Ask(server, c, 33, "scans.summary", "{\"name\":\"dLidar-scan-0030\"}")["error"]["code"] == "busy", "summary busy");
    out.str("");
    j = Ask(server, c, 34, "scans.summary", "{\"name\":\"dLidar-scan-0025\"}");
    CHECK(j["ok"] == true && j["result"]["summary"].is_null() && j["result"]["events"].empty() && out.str().empty(),
          "another scan's summary while recording, not printed: %s", j.dump().c_str());
    CHECK(Ask(server, c, 35, "scans.summary", "{\"name\":\"nope\"}")["error"]["code"] == "not_found", "summary not found");
    CHECK(Ask(server, c, 36, "scans.summary", "{\"name\":\"..\"}")["error"]["code"] == "bad_request", "summary ..");
    CHECK(Ask(server, c, 37, "scans.summary", "{}")["error"]["code"] == "bad_request", "summary without name");
    r.control.status.state = DeviceState::Idle;

    j = Ask(server, c, 9, "scans.rename", "{\"name\":\"dLidar-scan-0029\",\"new_name\":\"Cave entrance\"}");
    CHECK(j.dump() == "{\"id\":9,\"ok\":true,\"result\":{}}", "rename: %s", j.dump().c_str());
    CHECK(Ask(server, c, 10, "scans.rename", "{\"name\":\"dLidar-scan-0028\",\"new_name\":\"Cave entrance\"}")["error"]["code"] == "exists", "exists");
    j = Ask(server, c, 30, "scans.rename", "{\"name\":\"dLidar-scan-0027\",\"new_name\":\"szelek bejárat 50m\"}");
    CHECK(j["ok"] == true && std::count(store.names.begin(), store.names.end(), "szelek bejárat 50m") == 1, "UTF-8 name: %s", j.dump().c_str());
    j = Ask(server, c, 31, "scans.list", "{\"limit\":50}");
    bool listed = false;
    for (const auto &e : j["result"]["scans"])
        listed = listed || e["name"] == "szelek bejárat 50m";
    CHECK(listed, "listed as UTF-8: %s", j.dump().c_str());
    CHECK(Ask(server, c, 32, "scans.rename", "{\"name\":\"dLidar-scan-0026\",\"new_name\":\"a\\nb\"}")["error"]["code"] == "bad_request", "newline refused");
    CHECK(Ask(server, c, 11, "scans.rename", "{\"name\":\"nope\",\"new_name\":\"x\"}")["error"]["code"] == "not_found", "rename not found");
    CHECK(Ask(server, c, 12, "scans.rename", "{\"name\":\"dLidar-scan-0028\",\"new_name\":\"../x\"}")["error"]["code"] == "bad_request", "../x");
    CHECK(Ask(server, c, 13, "scans.rename", "{\"name\":\"dLidar-scan-0028\"}")["error"]["code"] == "bad_request", "new_name missing");
    j = Ask(server, c, 14, "scans.delete", "{\"name\":\"dLidar-scan-0028\"}");
    CHECK(j.dump() == "{\"id\":14,\"ok\":true,\"result\":{}}" && store.deleted == std::vector<std::string>{"dLidar-scan-0028"}, "delete");
    CHECK(Ask(server, c, 15, "scans.delete", "{\"name\":\"dLidar-scan-0028\"}")["error"]["code"] == "not_found", "deleted twice");
    CHECK(Ask(server, c, 16, "scans.delete", "{\"name\":\"..\"}")["error"]["code"] == "bad_request", "delete ..");
    CHECK(Ask(server, c, 17, "scans.delete", "{\"name\":\"a/b\"}")["error"]["code"] == "bad_request", "delete a/b");
    store.names.push_back("stuck");
    CHECK(Ask(server, c, 18, "scans.delete", "{\"name\":\"stuck\"}")["error"]["code"] == "unavailable", "file system refused");
    CHECK(store.deleted.size() == 1, "only one deleted");

    // Long names: a page stays within 16 KiB and continues where it stopped.
    store.names.clear();
    for (int i = 0; i < 50; i++)
        store.names.push_back(std::string(250, '"') + std::to_string(i)); // 500 bytes escaped
    std::string line;
    server.OnBytes(c, "{\"v\":1,\"id\":19,\"cmd\":\"scans.list\",\"args\":{\"limit\":50}}\n");
    line = c.out.substr(c.taken);
    std::vector<Json> v = c.Lines();
    CHECK(line.size() <= kMaxMessageBytes && v.size() == 1, "%zu bytes", line.size());
    size_t n = v[0]["result"]["scans"].size();
    CHECK(n > 10 && n < 50 && v[0]["result"]["more"] == store.names[n - 1], "%zu entries, more %s", n,
          v[0]["result"]["more"].dump().c_str());

    std::cout.rdbuf(old);
    std::cerr.rdbuf(old_err);
    std::string l = out.str(), e = err.str();
    CHECK(l.find("phone: rename dLidar-scan-0029 -> Cave entrance\n") != std::string::npos, "log: rename");
    CHECK(l.find("phone: delete dLidar-scan-0028\n") != std::string::npos, "log: delete");
    CHECK(l.find("phone: rename dLidar-scan-0027 -> szelek bejárat 50m\n") != std::string::npos, "log: UTF-8 rename");
    CHECK(e.find("WARNING: phone: delete of dLidar-scan-0030 refused, it is being recorded\n") != std::string::npos &&
              e.find("WARNING: phone: rename of dLidar-scan-0030 refused, it is being recorded\n") != std::string::npos,
          "log: refusals: %s", e.c_str());
    CHECK(e.find("WARNING: phone: delete of stuck failed: cannot delete stuck: Permission denied") != std::string::npos, "log: failure");
}

DeviceWarning Passage(bool start, double t, double since)
{
    PassageEvent e;
    e.start = start;
    e.t = t;
    e.decided_t = t + 3;
    e.since = since;
    e.axis = {0.98, 0.1, 0.05};
    e.reading = "l_min";
    e.value = start ? 3.2 : 41;
    e.l_min = e.value;
    e.ratio = e.value / 100;
    if (!start)
        e.duration = t - since;
    return {start ? WarningKind::BlindPassage : WarningKind::BlindPassageEnd, start ? "WARNING: blind passage" : "ended", e};
}

void TestBlindPassage()
{
    printf("blind passage: open stretch in status.get, kept out of warnings, never dropped\n");
    Rig r;
    FakeConnection c, slow;
    r.server.OnOpen(c);
    r.server.OnOpen(slow);
    DeviceStatus rec = Status(DeviceState::Recording, 3, 300);
    rec.rec_t = 12.5;
    rec.passage_monitor = true;
    r.events.OnState(Status(DeviceState::Preparing));
    r.events.OnState(rec);
    r.events.OnWarning({WarningKind::StorageFailed, "ERROR: the reason"});
    r.events.OnWarning(Passage(true, 10, 10));
    r.server.OnMailbox();
    std::vector<Json> v = c.Lines();
    CHECK(v.size() == 4 && v[3]["event"] == "warning" && v[3]["data"]["kind"] == "blind_passage", "start delivered");
    if (v.size() == 4)
    {
        const Json &p = v[3]["data"]["passage"];
        CHECK(p["t"] == 10 && p["decided_t"] == 13 && p["since"] == 10 && p["axis"] == Json::array({0.98, 0.1, 0.05}) &&
                  p["reading"] == "l_min" && p["value"] == 3.2 && p["l_min"] == 3.2 && p["ratio"] == 0.032 &&
                  !p.contains("duration") && !p.contains("note"),
              "passage of a start: %s", p.dump().c_str());
    }
    r.server.OnBytes(c, "{\"v\":1,\"id\":1,\"cmd\":\"status.get\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["blind_passage"]["since"] == 10 && v[0]["result"]["blind_passage_monitor"] == true &&
              v[0]["result"]["rec_t"] == 12.5,
          "status.get: open stretch, monitor, rec_t: %s", v.empty() ? "" : v[0].dump().c_str());
    CHECK(v.size() == 1 && v[0]["result"]["warnings"].size() == 1 && v[0]["result"]["warnings"][0]["kind"] == "storage_failed",
          "blind passages not in warnings");

    // 20 starts and ends never push the error reason out of the list.
    for (int i = 0; i < 10; i++)
    {
        r.events.OnWarning(Passage(false, 20 + 2 * i, 10));
        r.events.OnWarning(Passage(true, 21 + 2 * i, 21 + 2 * i));
    }
    r.events.OnWarning(Passage(false, 50, 39));
    r.server.OnMailbox();
    c.Lines();
    r.server.OnBytes(c, "{\"v\":1,\"id\":2,\"cmd\":\"status.get\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["blind_passage"].is_null() && v[0]["result"]["warnings"].size() == 1,
          "closed: null, the reason kept");

    // The detector's own failure: logged only, never sent.
    r.events.OnWarning({WarningKind::BlindPassageFailed, "ERROR: blind passage detector stopped: x"});
    r.server.OnMailbox();
    CHECK(c.Lines().empty(), "detector failure not sent");

    // A backlogged client: other warnings dropped, blind passages kept in order.
    slow.Lines();
    slow.stalled = true;
    slow.unread = PhoneServer::kEventBacklogBytes + 1;
    r.events.OnWarning({WarningKind::StorageSlow, "slow"});
    r.events.OnWarning(Passage(true, 60, 60));
    r.events.OnWarning({WarningKind::LensDirty, "dirty"});
    r.events.OnWarning(Passage(false, 70, 60));
    r.server.OnMailbox();
    CHECK(slow.Lines().empty() && !r.server.Drained(), "held while backlogged");
    slow.stalled = false;
    slow.unread = 0;
    r.server.OnWritable(slow);
    v = slow.Lines();
    CHECK(v.size() == 2 && v[0]["data"]["kind"] == "blind_passage" && v[0]["data"]["passage"]["t"] == 60 &&
              v[0].value("dropped", 0) == 2 && v[1]["data"]["kind"] == "blind_passage_end" &&
              v[1]["data"]["passage"]["duration"] == 10 && v[0]["seq"].get<int>() + 1 == v[1]["seq"].get<int>(),
          "start then end, the other warnings counted dropped: %s", v.empty() ? "" : v[0].dump().c_str());
    CHECK(slow.Lines().empty() && r.server.Drained(), "drained");

    // Mailbox overflow: the blind passages survive.
    c.Lines();
    for (size_t i = 0; i < Mailbox::kMaxEvents + 50; i++)
    {
        if (i == 3)
            r.events.OnWarning(Passage(true, 80, 80));
        r.events.OnWarning({WarningKind::StorageSlow, "slow " + std::to_string(i)});
    }
    r.server.OnMailbox();
    v = c.Lines();
    int starts = 0;
    for (const Json &j : v)
        starts += j["event"] == "warning" && j["data"]["kind"] == "blind_passage";
    CHECK(starts == 1, "the start survives the overflow (%zu events, %d starts, first %s)", v.size(), starts, v.empty() ? "" : v[0].dump().c_str());

    // A new recording clears the open stretch; the progress carries rec_t.
    r.events.OnState(Status(DeviceState::Preparing));
    DeviceStatus p = Status(DeviceState::Recording, 1, 100);
    p.rec_t = 0.75;
    r.events.OnProgress(p);
    r.server.OnMailbox();
    r.clock.now += 2s;
    r.server.OnWake();
    v = c.Lines();
    bool progress = false;
    for (const Json &j : v)
        progress = progress || (j["event"] == "progress" && j["data"]["rec_t"] == 0.75);
    CHECK(progress, "progress with rec_t");
    r.server.OnBytes(c, "{\"v\":1,\"id\":3,\"cmd\":\"status.get\"}\n");
    v = c.Lines();
    CHECK(v.size() == 1 && v[0]["result"]["blind_passage"].is_null(), "cleared by a new recording");
}

int main()
{
    TestBlindPassage();
    TestLogGet();
    TestWifiCommands();
    TestWifiBadArguments();
    TestOrderAndSeq();
    TestProgressRate();
    TestDropped();
    TestMailboxOverflow();
    TestStatusAndRequests();
    TestSensorStatus();
    TestSystemHealth();
    TestRecordingCommands();
    TestShutdown();
    TestScans();
    return FinishTests("phone_server");
}
