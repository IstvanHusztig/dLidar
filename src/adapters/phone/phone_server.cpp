#include "adapters/phone/phone_server.h"

#include "adapters/phone/protocol_codec.h"

#include <iostream>

namespace dlidar::phone
{
    namespace
    {
        const std::vector<std::string> kEvents{"state", "warning", "progress", "summary", "sensor", "system"};

        // A network name for a log line: control characters become '?', so a
        // name cannot start a fake journal line.
        std::string Printable(const std::string &ssid)
        {
            std::string s = ssid;
            for (char &ch : s)
                if ((unsigned char)ch < 0x20 || ch == 0x7f)
                    ch = '?';
            return s;
        }
    }

    PhoneServer::PhoneServer(const DeviceApi &api, std::shared_ptr<Mailbox> mailbox, ServerClock &clock,
                             WifiSetup *wifi, Post post, LogReader *log, Scans *scans)
        : api_(api), mailbox_(std::move(mailbox)), clock_(clock), wifi_(wifi), post_(std::move(post)), log_(log),
          scans_(scans),
          last_status_(api.Status().status)
    {
        AddCommand("hello", {}, [this](Connection &, const Request &r) {
            return EncodeHello(r.id, command_names_, kEvents);
        });
        AddCommand("status.get", {}, [this](Connection &, const Request &r) {
            StatusView v;
            v.status = last_status_;
            v.free_bytes = api_.Status().free_bytes;
            v.blind_passage = open_passage_;
            return EncodeStatus(r.id, v, std::vector<DeviceWarning>(warnings_.begin(), warnings_.end()), summary_, sensor_,
                                system_);
        });
        AddCommand("info.get", {}, [this](Connection &, const Request &r) { return EncodeInfo(r.id, api_.Info()); });
        AddCommand("recording.start", {}, [this](Connection &c, const Request &r) { return RecordingCommand(c, r, true); });
        AddCommand("recording.stop", {}, [this](Connection &c, const Request &r) { return RecordingCommand(c, r, false); });
        if (api_.CanShutdown())
            AddCommand("system.shutdown", {}, [this](Connection &c, const Request &r) { return Shutdown(c, r); });
        if (wifi_ && post_)
        {
            AddCommand("wifi.connect", {"ssid", "security", "psk"},
                       [this](Connection &c, const Request &r) { return WifiConnect(c, r); });
            AddCommand("wifi.status", {},
                       [this](Connection &, const Request &r) { return EncodeWifiStatus(r.id, wifi_->Status()); });
        }
        if (log_)
            AddCommand("log.get", {"before", "limit", "level"}, [this](Connection &, const Request &r) { return LogGet(r); });
        if (scans_)
        {
            AddCommand("scans.list", {"before", "limit"}, [this](Connection &, const Request &r) { return ScansList(r); });
            AddCommand("scans.rename", {"name", "new_name"},
                       [this](Connection &c, const Request &r) { return ScansRename(c, r); });
            AddCommand("scans.delete", {"name"}, [this](Connection &c, const Request &r) { return ScansDelete(c, r); });
            AddCommand("scans.summary", {"name"}, [this](Connection &c, const Request &r) { return ScansSummary(c, r); });
        }
    }

    // log.get (openspec phone-link-logs, design D2, D8): one bounded page,
    // read inline. Not printed: reading the log adds no lines to it.
    std::string PhoneServer::LogGet(const Request &r)
    {
        LogQuery query;
        std::string message;
        if (!DecodeLogGetArgs(r, query, message))
            return EncodeError(r.id, kBadRequest, message);
        try
        {
            return EncodeLogPage(r.id, log_->Read(query));
        }
        catch (const LogCursorError &e)
        {
            return EncodeError(r.id, kBadRequest, e.what());
        }
        catch (const std::exception &e) // LogUnavailable, or anything else from the reader
        {
            return EncodeError(r.id, kUnavailable, e.what());
        }
    }

    // scans.list (openspec phone-scans): one page, read inline; not printed.
    std::string PhoneServer::ScansList(const Request &r)
    {
        ScanQuery query;
        std::string message;
        if (!DecodeScansListArgs(r, query, message))
            return EncodeError(r.id, kBadRequest, message);
        ScanPage page;
        std::optional<std::string> active;
        if (!scans_->List(query, page, active, message))
            return EncodeError(r.id, kBadRequest, message);
        return EncodeScanPage(r.id, page, active);
    }

    // scans.rename / scans.delete: done inline, the answer follows when the
    // folder is renamed or gone. One console line each; a refusal for the
    // scan being recorded is a warning, so log.get shows it as one.
    std::string PhoneServer::ScansRename(Connection &c, const Request &r)
    {
        std::vector<std::string> v;
        std::string message;
        if (!DecodeStringArgs(r, {"name", "new_name"}, v, message))
            return EncodeError(r.id, kBadRequest, message);
        Scans::Outcome o = scans_->Rename(v[0], v[1], message);
        if (o != Scans::Outcome::Ok)
            return ScanError(c, r, "rename", v[0], o, message);
        std::cout << c.Kind() << ": rename " << Printable(v[0]) << " -> " << Printable(v[1]) << std::endl;
        return EncodeEmptyResult(r.id);
    }

    std::string PhoneServer::ScansDelete(Connection &c, const Request &r)
    {
        std::vector<std::string> v;
        std::string message;
        if (!DecodeStringArgs(r, {"name"}, v, message))
            return EncodeError(r.id, kBadRequest, message);
        Scans::Outcome o = scans_->Delete(v[0], message);
        if (o != Scans::Outcome::Ok)
            return ScanError(c, r, "delete", v[0], o, message);
        std::cout << c.Kind() << ": delete " << Printable(v[0]) << std::endl;
        return EncodeEmptyResult(r.id);
    }

    // scans.summary (openspec scans-summary): read inline; not printed.
    std::string PhoneServer::ScansSummary(Connection &c, const Request &r)
    {
        std::vector<std::string> v;
        std::string message;
        if (!DecodeStringArgs(r, {"name"}, v, message))
            return EncodeError(r.id, kBadRequest, message);
        ScanSummary summary;
        Scans::Outcome o = scans_->Summary(v[0], summary, message);
        if (o != Scans::Outcome::Ok)
            return ScanError(c, r, "summary", v[0], o, message);
        return EncodeScanSummary(r.id, summary);
    }

    std::string PhoneServer::ScanError(Connection &c, const Request &r, const char *what, const std::string &name,
                                       Scans::Outcome outcome, const std::string &error)
    {
        switch (outcome)
        {
        case Scans::Outcome::Busy:
            std::cerr << "WARNING: " << c.Kind() << ": " << what << " of " << Printable(name)
                      << " refused, it is being recorded" << std::endl;
            return EncodeError(r.id, kBusy, Printable(name) + " is being recorded or saved; try again when it is idle");
        case Scans::Outcome::NotFound:
            return EncodeError(r.id, kNotFound, "no scan named " + Printable(name));
        case Scans::Outcome::Exists:
            return EncodeError(r.id, kExists, "a scan with that name exists");
        case Scans::Outcome::BadName:
            return EncodeError(r.id, kBadRequest, error);
        case Scans::Outcome::Ok:
        case Scans::Outcome::Failed:
            break;
        }
        std::cerr << "WARNING: " << c.Kind() << ": " << what << " of " << Printable(name) << " failed: " << error << std::endl;
        return EncodeError(r.id, kUnavailable, error);
    }

    // wifi.connect (openspec phone-link-wifi, design D7): WifiSetup checks
    // and runs the join; the answer is at once, the result comes later as an
    // event to this connection only. The password is never printed.
    std::string PhoneServer::WifiConnect(Connection &c, const Request &r)
    {
        WifiConnectArgs a;
        std::string message;
        if (!DecodeWifiConnectArgs(r, a, message))
            return EncodeError(r.id, kBadRequest, message);
        std::optional<WifiSecurity> security;
        if (a.security)
        {
            security = WifiSecurityFromName(*a.security);
            if (!security)
                return EncodeError(r.id, kBadRequest, "unknown \"security\": use wpa2-psk, wpa3-sae or open");
        }
        WifiNetwork network;
        if (std::optional<WifiArgError> e = WifiSetup::Check(a.ssid, security, a.psk, network))
            return EncodeError(r.id, kBadRequest, e->message);

        uint64_t serial = ++wifi_serial_;
        wifi_waiting_[serial] = &c;
        int64_t op = r.id;
        std::string ssid = network.ssid;
        auto done = [this, post = post_, serial, op, ssid](const WifiResult &result) {
            post([this, serial, op, ssid, result] { OnWifiResult(serial, op, ssid, result); });
        };
        if (wifi_->Begin(network, done) == WifiSetup::Begun::Busy)
        {
            wifi_waiting_.erase(serial);
            std::cout << c.Kind() << ": wifi.connect " << Printable(ssid) << " refused, another Wi-Fi join is running"
                      << std::endl;
            return EncodeError(r.id, kBusy, "another Wi-Fi join is still running; try again when it has ended");
        }
        std::cout << c.Kind() << ": wifi.connect " << Printable(ssid) << " (" << WifiSecurityName(network.security)
                  << ")" << std::endl;
        return EncodeWifiAccepted(r.id, kWifiConnectLimit);
    }

    // On the loop: one log line, and the result event to the connection
    // that asked if it is still there, even when it is behind on events
    // (a result is never left out; the transport's cap still bounds memory).
    void PhoneServer::OnWifiResult(uint64_t serial, int64_t op, const std::string &ssid, const WifiResult &result)
    {
        auto w = wifi_waiting_.find(serial);
        Connection *requester = w == wifi_waiting_.end() ? nullptr : w->second;
        if (w != wifi_waiting_.end())
            wifi_waiting_.erase(w);

        std::cout << "Wi-Fi: ";
        switch (result.outcome)
        {
        case WifiOutcome::Connected:
            std::cout << "connected to " << Printable(ssid) << (result.ip.empty() ? "" : ", " + result.ip);
            break;
        case WifiOutcome::WrongPassword: std::cout << Printable(ssid) << ": wrong password"; break;
        case WifiOutcome::NotFound: std::cout << Printable(ssid) << ": network not found"; break;
        case WifiOutcome::Timeout: std::cout << Printable(ssid) << ": no outcome in time"; break;
        case WifiOutcome::Failed: std::cout << Printable(ssid) << ": failed: " << result.message; break;
        }
        std::cout << std::endl;

        auto it = requester ? clients_.find(requester) : clients_.end();
        if (it != clients_.end())
            SendEvent(*requester, it->second,
                      [&](uint64_t seq, uint64_t d) { return EncodeWifiResultEvent(seq, d, op, ssid, result); });
    }

    // recording.start / recording.stop (design D1-D3): DeviceApi decides, the
    // answer carries the state the command saw, and one console line says
    // who did what, like the record button's "button: start".
    std::string PhoneServer::RecordingCommand(Connection &c, const Request &r, bool start)
    {
        const char *what = start ? "start" : "stop";
        CommandResult res = start ? api_.Start() : api_.Stop();
        if (res.busy)
        {
            std::cout << c.Kind() << ": " << what << " refused, the last recording is still being saved" << std::endl;
            return EncodeError(r.id, kBusy, "the last recording is still being saved; try again when it is idle");
        }
        if (res.accepted && !start && res.state_seen == DeviceState::Error)
            std::cout << c.Kind() << ": stop, error cleared" << std::endl;
        else if (res.accepted)
            std::cout << c.Kind() << ": " << what << std::endl;
        else
            std::cout << c.Kind() << ": " << what << " ignored, " << StateName(res.state_seen) << std::endl;
        return EncodeCommandResult(r.id, res.accepted, res.state_seen);
    }

    // system.shutdown (openspec phone-shutdown): accepted at once; any
    // recording is saved first and the power-off follows in the background.
    std::string PhoneServer::Shutdown(Connection &c, const Request &r)
    {
        bool accepted = api_.Shutdown();
        if (accepted)
            std::cout << c.Kind() << ": shutdown, saving any recording and powering down" << std::endl;
        else
            std::cout << c.Kind() << ": shutdown ignored, one is already under way" << std::endl;
        return EncodeShutdownResult(r.id, accepted);
    }

    void PhoneServer::AddCommand(const std::string &name, std::vector<std::string> args,
                                 std::function<std::string(Connection &, const Request &)> run)
    {
        commands_[name] = Command{std::move(args), std::move(run)};
        command_names_.push_back(name);
    }

    void PhoneServer::OnOpen(Connection &c) { clients_[&c] = Client(); }

    void PhoneServer::OnBytes(Connection &c, std::string_view data)
    {
        auto it = clients_.find(&c);
        if (it == clients_.end())
            return;
        // The transport defers OnClosed, so the client stays valid while its
        // lines are handled, even if a Send closes the connection.
        it->second.framer.Feed(
            data, [&](std::string_view line) { HandleLine(c, line); },
            [&] { c.Send(EncodeError(std::nullopt, kTooLarge, "a request is at most 4096 bytes including its newline")); });
    }

    void PhoneServer::HandleLine(Connection &c, std::string_view line)
    {
        auto args = [this](const std::string &cmd) -> const std::vector<std::string> * {
            auto it = commands_.find(cmd);
            return it == commands_.end() ? nullptr : &it->second.args;
        };
        Request request;
        DecodeError error;
        if (!DecodeRequest(line, args, request, error))
            c.Send(EncodeError(error));
        else
            c.Send(commands_.at(request.cmd).run(c, request));
    }

    void PhoneServer::OnWritable(Connection &c)
    {
        auto it = clients_.find(&c);
        if (it != clients_.end())
            SendHeld(c, it->second);
    }

    void PhoneServer::OnClosed(Connection &c)
    {
        clients_.erase(&c);
        for (auto &w : wifi_waiting_)
            if (w.second == &c)
                w.second = nullptr;
    }

    void PhoneServer::OnMailbox()
    {
        uint64_t dropped = 0;
        std::deque<Mailbox::Event> events = mailbox_->Take(dropped);
        if (dropped)
            for (auto &kv : clients_)
                kv.second.dropped += dropped;
        for (const Mailbox::Event &e : events)
        {
            switch (e.kind)
            {
            case Mailbox::Event::State:
                last_status_ = e.status;
                if (e.status.state == DeviceState::Preparing)
                {
                    warnings_.clear(); // a new recording
                    open_passage_.reset();
                }
                break;
            case Mailbox::Event::Progress:
                last_status_ = e.status;
                break;
            case Mailbox::Event::Warning:
                // Blind passages are state (status.get blind_passage), not in the
                // list, so they never push out the reason for an error; the
                // detector's own failure is for the log only.
                if (e.warning.kind == WarningKind::BlindPassageFailed)
                    continue;
                if (e.warning.kind == WarningKind::BlindPassage && e.warning.passage)
                    open_passage_ = e.warning.passage;
                else if (e.warning.kind == WarningKind::BlindPassageEnd)
                    open_passage_.reset();
                else
                {
                    warnings_.push_back(e.warning);
                    if (warnings_.size() > kMaxWarnings)
                        warnings_.pop_front();
                }
                break;
            case Mailbox::Event::Summary:
                summary_ = e.summary;
                break;
            case Mailbox::Event::Sensor:
                sensor_ = e.sensor;
                break;
            case Mailbox::Event::System:
                system_ = e.system;
                break;
            }
            for (auto &kv : clients_)
                Deliver(*kv.first, kv.second, e);
        }
    }

    void PhoneServer::Deliver(Connection &c, Client &cl, const Mailbox::Event &e)
    {
        bool backlogged = Backlogged(c);
        switch (e.kind)
        {
        case Mailbox::Event::State:
            if (backlogged)
            {
                if (cl.held_state)
                    cl.dropped++;
                cl.held_state = e.status;
                // A state other than Recording ends that recording's progress.
                if (e.status.state != DeviceState::Recording && cl.pending_progress)
                {
                    cl.dropped++;
                    cl.pending_progress.reset();
                }
                return;
            }
            SendHeld(c, cl);
            // The recording's last progress goes before its finalizing state,
            // whatever the rate limit says.
            if (cl.pending_progress && e.status.state != DeviceState::Recording)
            {
                DeviceStatus p = *cl.pending_progress;
                cl.pending_progress.reset();
                cl.last_progress = clock_.Now();
                SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeProgressEvent(seq, d, p.chunks, p.points, p.rec_t); });
            }
            SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeStateEvent(seq, d, e.status); });
            return;
        case Mailbox::Event::Progress:
            if (backlogged && cl.pending_progress)
                cl.dropped++;
            cl.pending_progress = e.status;
            if (!backlogged)
                SendHeld(c, cl); // a held state still goes first
            return;
        case Mailbox::Event::Warning:
        case Mailbox::Event::Summary:
            if (backlogged && e.kind == Mailbox::Event::Warning && KeepWarning(e.warning.kind))
            {
                cl.held_passage.push_back(e.warning);
                return;
            }
            if (backlogged)
            {
                cl.dropped++;
                return;
            }
            SendHeld(c, cl);
            if (e.kind == Mailbox::Event::Warning)
                SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeWarningEvent(seq, d, e.warning); });
            else
                SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeSummaryEvent(seq, d, e.summary); });
            return;
        case Mailbox::Event::Sensor:
            // Like a state: a backlogged client gets the latest one later.
            if (backlogged)
            {
                if (cl.held_sensor)
                    cl.dropped++;
                cl.held_sensor = e.sensor;
                return;
            }
            SendHeld(c, cl);
            SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeSensorEvent(seq, d, e.sensor); });
            return;
        case Mailbox::Event::System:
            // Like the sensor status: a backlogged client gets the latest one later.
            if (backlogged)
            {
                if (cl.held_system)
                    cl.dropped++;
                cl.held_system = e.system;
                return;
            }
            SendHeld(c, cl);
            SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeSystemEvent(seq, d, e.system); });
            return;
        }
    }

    void PhoneServer::SendEvent(Connection &c, Client &cl, const std::function<std::string(uint64_t, uint64_t)> &encode)
    {
        cl.seq++;
        std::string line = encode(cl.seq, cl.dropped);
        cl.dropped = 0;
        c.Send(line);
    }

    // A held state first: a held progress is newer than it (a state other
    // than Recording drops the progress held before it).
    void PhoneServer::SendHeld(Connection &c, Client &cl)
    {
        if (Backlogged(c))
            return;
        if (cl.held_state)
        {
            DeviceStatus s = *cl.held_state;
            cl.held_state.reset();
            SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeStateEvent(seq, d, s); });
        }
        if (cl.held_sensor)
        {
            SensorStatus s = *cl.held_sensor;
            cl.held_sensor.reset();
            SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeSensorEvent(seq, d, s); });
        }
        if (cl.held_system)
        {
            SystemHealth h = *cl.held_system;
            cl.held_system.reset();
            SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeSystemEvent(seq, d, h); });
        }
        // Held blind-passage warnings all go, in order, even past the backlog
        // limit: a few short lines that must arrive.
        while (!cl.held_passage.empty())
        {
            DeviceWarning w = std::move(cl.held_passage.front());
            cl.held_passage.pop_front();
            SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeWarningEvent(seq, d, w); });
        }
        TrySendProgress(c, cl);
    }

    void PhoneServer::TrySendProgress(Connection &c, Client &cl)
    {
        if (!cl.pending_progress || Backlogged(c))
            return;
        ServerClock::TimePoint now = clock_.Now();
        if (cl.last_progress && now - *cl.last_progress < kProgressInterval)
        {
            clock_.WakeAt(*cl.last_progress + kProgressInterval);
            return;
        }
        DeviceStatus p = *cl.pending_progress;
        cl.pending_progress.reset();
        cl.last_progress = now;
        SendEvent(c, cl, [&](uint64_t seq, uint64_t d) { return EncodeProgressEvent(seq, d, p.chunks, p.points, p.rec_t); });
    }

    void PhoneServer::OnWake()
    {
        for (auto &kv : clients_)
            SendHeld(*kv.first, kv.second);
    }

    bool PhoneServer::Drained() const
    {
        if (!mailbox_->Empty())
            return false;
        for (const auto &kv : clients_)
            if (kv.second.held_state || !kv.second.held_passage.empty() || kv.second.pending_progress ||
                kv.first->Pending() > 0)
                return false;
        return true;
    }
}
