// Scans (openspec phone-scans) with a fake store and a fake control: the
// name rules, busy for the scan being recorded or saved (not in Preparing),
// the active folder for the list, and the store's results passed through.
#include "application/remote/scans.h"
#include "../check.h"

#include <map>

using namespace dlidar;

namespace
{
struct FakeControl : DeviceControl
{
    DeviceStatus status;
    DeviceStatus Status() const override { return status; }
    bool StartRecording(DeviceState *) override { return false; }
    void StopRecording() override {}
};

struct FakeStore : ScanStore
{
    std::map<std::string, int> folders{{"dLidar-scan-0001", 1}, {"dLidar-scan-0002", 2}};
    int renames = 0, deletes = 0;
    bool List(const ScanQuery &, ScanPage &page, std::string &) override
    {
        page = ScanPage();
        for (auto &f : folders)
            page.scans.push_back({f.first, f.second, 0, ""});
        return true;
    }
    ScanResult Rename(const std::string &name, const std::string &new_name, std::string &) override
    {
        renames++;
        if (!folders.count(name))
            return ScanResult::NotFound;
        if (folders.count(new_name))
            return ScanResult::Exists;
        folders[new_name] = folders[name];
        folders.erase(name);
        return ScanResult::Ok;
    }
    ScanResult Delete(const std::string &name, std::string &) override
    {
        deletes++;
        return folders.erase(name) ? ScanResult::Ok : ScanResult::NotFound;
    }
    int summaries = 0;
    ScanResult Summary(const std::string &name, ScanSummary &summary, std::string &) override
    {
        summaries++;
        if (!folders.count(name))
            return ScanResult::NotFound;
        summary = ScanSummary();
        summary.events_recorded = true;
        return ScanResult::Ok;
    }
    std::optional<std::string> FolderName(const std::string &location) const override
    {
        const std::string base = "/out/";
        if (location.compare(0, base.size(), base) != 0 || location.size() == base.size())
            return std::nullopt;
        return location.substr(base.size());
    }
};

void TestNames()
{
    printf("name rules\n");
    for (const char *ok : {"dLidar-scan-0007", "Cave entrance", "a", "x.y_z-1", "recovered_20261207_101010"})
        CHECK(Scans::ValidName(ok), "%s", ok);
    for (const char *bad : {"", ".", "..", ".hidden", "a/b", "/abs", "../x"})
        CHECK(!Scans::ValidName(bad), "%s", bad);
    for (const char *ok : {"Cave entrance", "a", "x.y_z-1", "Scan 7 - north", "szelek bejárat 50m", "Höhle: *?\"<>|\\ 2",
                           " leading space", "trailing space ", "洞窟 🦇", "a..b", "-x"})
        CHECK(Scans::ValidNewName(ok), "'%s'", ok);
    for (const char *bad : {"", ".x", ".", "..", "a/b", "/", "a\tb", "a\nb", "a\x7f", "a\xc2\x85" "b" /* U+0085 */,
                            "\xc3" /* cut */, "\xc0\xaf" /* overlong '/' */, "\xed\xa0\x80" /* surrogate */,
                            "\xf4\x90\x80\x80" /* past U+10FFFF */, "\xff"})
        CHECK(!Scans::ValidNewName(bad), "'%s'", bad);
    CHECK(!Scans::ValidNewName(std::string("a\0b", 3)), "NUL");
    CHECK(Scans::ValidNewName(std::string(255, 'a')) && !Scans::ValidNewName(std::string(256, 'a')), "255 bytes");
    std::string e85; // 85 three-byte characters = 255 bytes
    for (int i = 0; i < 85; i++)
        e85 += "\xe6\xb4\x9e";
    CHECK(Scans::ValidNewName(e85) && !Scans::ValidNewName(e85 + "a"), "255 bytes of UTF-8");
}

void TestBusyAndActive()
{
    printf("busy only for the scan being recorded or saved\n");
    FakeControl control;
    FakeStore store;
    Scans scans(control, store);
    std::string error;
    control.status.location = "/out/dLidar-scan-0002";
    for (DeviceState s : {DeviceState::Recording, DeviceState::Finalizing})
    {
        control.status.state = s;
        CHECK(scans.Active() == std::optional<std::string>("dLidar-scan-0002"), "active in %s", StateName(s));
        CHECK(scans.Delete("dLidar-scan-0002", error) == Scans::Outcome::Busy && error.find("dLidar-scan-0002") != std::string::npos,
              "delete busy in %s", StateName(s));
        CHECK(scans.Rename("dLidar-scan-0002", "x", error) == Scans::Outcome::Busy, "rename busy in %s", StateName(s));
        ScanSummary summary;
        CHECK(scans.Summary("dLidar-scan-0002", summary, error) == Scans::Outcome::Busy, "summary busy in %s", StateName(s));
    }
    CHECK(store.deletes == 0 && store.renames == 0 && store.summaries == 0, "the store was not asked");
    {
        ScanSummary summary;
        CHECK(scans.Summary("dLidar-scan-0001", summary, error) == Scans::Outcome::Ok && summary.events_recorded,
              "another scan's summary while recording");
    }
    ScanPage page;
    std::optional<std::string> active;
    CHECK(scans.List(ScanQuery(), page, active, error) && active == std::optional<std::string>("dLidar-scan-0002") &&
              page.scans.size() == 2,
          "list names the active folder");
    for (DeviceState s : {DeviceState::Idle, DeviceState::Preparing, DeviceState::Error})
    {
        control.status.state = s;
        CHECK(!scans.Active(), "nothing active in %s", StateName(s));
    }
    control.status.state = DeviceState::Recording;
    CHECK(scans.Rename("dLidar-scan-0001", "Cave", error) == Scans::Outcome::Ok, "another scan may be renamed while recording");
    control.status.state = DeviceState::Idle;
    CHECK(scans.Delete("dLidar-scan-0002", error) == Scans::Outcome::Ok && !store.folders.count("dLidar-scan-0002"),
          "deleted when idle");
}

void TestResults()
{
    printf("bad names never reach the store; its results pass through\n");
    FakeControl control;
    FakeStore store;
    Scans scans(control, store);
    std::string error;
    CHECK(scans.Delete("..", error) == Scans::Outcome::BadName, "delete ..");
    CHECK(scans.Rename("dLidar-scan-0001", "../x", error) == Scans::Outcome::BadName, "rename to ../x");
    CHECK(scans.Rename("a/b", "x", error) == Scans::Outcome::BadName, "rename a/b");
    ScanSummary summary;
    CHECK(scans.Summary("..", summary, error) == Scans::Outcome::BadName && scans.Summary("a/b", summary, error) == Scans::Outcome::BadName,
          "summary of .. or a/b");
    CHECK(store.deletes == 0 && store.renames == 0 && store.summaries == 0, "the store was not asked");
    CHECK(scans.Summary("nope", summary, error) == Scans::Outcome::NotFound, "summary not found");
    CHECK(scans.Delete("nope", error) == Scans::Outcome::NotFound, "not found");
    CHECK(scans.Rename("dLidar-scan-0001", "dLidar-scan-0002", error) == Scans::Outcome::Exists, "exists");
}
} // namespace

int main()
{
    TestNames();
    TestBusyAndActive();
    TestResults();
    return FinishTests("scans");
}
