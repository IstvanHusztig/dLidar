// FileScanStore (openspec phone-scans) in a temp directory: what is listed
// (folders only, no dot folders, no symlinks), the order and paging, bytes,
// rename without replacing, delete, FolderName, and scan numbering after the
// highest scan was renamed; Summary (openspec scans-summary) over folders of
// every recording format.
#include "adapters/storage/file_event_log.h"
#include "adapters/storage/file_scan_store.h"
#include "adapters/storage/recording_files.h"
#include "adapters/storage/scan_summary_reader.h"
#include "adapters/storage/summary_file.h"
#include "domain/timing/time_alignment.h"
#include "../../check.h"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sys/stat.h>

using namespace dlidar;
namespace fs = std::filesystem;

namespace
{
std::string MakeTempDir()
{
    std::string tmpl = (fs::temp_directory_path() / "dlidar_scans_XXXXXX").string();
    std::vector<char> buf(tmpl.begin(), tmpl.end());
    buf.push_back('\0');
    return mkdtemp(buf.data());
}

void SetMtime(const std::string &path, time_t t)
{
    struct timespec ts[2] = {{t, 0}, {t, 0}};
    utimensat(AT_FDCWD, path.c_str(), ts, AT_SYMLINK_NOFOLLOW);
}

// A scan folder with two files of `a` and `b` bytes, modified at `t`.
void Folder(const std::string &dir, const std::string &name, time_t t, size_t a = 100, size_t b = 23)
{
    std::string f = dir + "/" + name;
    fs::create_directory(f);
    std::ofstream(f + "/lidar.laz") << std::string(a, 'x');
    std::ofstream(f + "/imu.csv") << std::string(b, 'y');
    SetMtime(f, t);
}

std::vector<std::string> Names(const ScanPage &p)
{
    std::vector<std::string> v;
    for (auto &s : p.scans)
        v.push_back(s.name);
    return v;
}

void TestList()
{
    printf("list: folders only, newest first, paging, bytes\n");
    std::string dir = MakeTempDir();
    for (int i = 1; i <= 5; i++)
        Folder(dir, ScanFolderName("dLidar", i), 1765100000 + i * 10);
    Folder(dir, "recovered_20261207_101010", 1765100025);
    Folder(dir, "same-time-b", 1765100030);
    Folder(dir, "same-time-a", 1765100030);
    fs::create_directory(dir + "/.hidden");
    std::ofstream(dir + "/lidar0001.laz") << "flat";
    fs::create_directory_symlink(dir + "/" + ScanFolderName("dLidar", 1), dir + "/link-scan-0099");

    FileScanStore store(dir + "/"); // a trailing '/' as OutputDirectory() gives
    ScanPage p;
    std::string error;
    ScanQuery q;
    q.limit = 3;
    CHECK(store.List(q, p, error), "list: %s", error.c_str());
    std::vector<std::string> want{"dLidar-scan-0005", "dLidar-scan-0004", "dLidar-scan-0003"}; // 0003 shares its time with same-time-*
    CHECK(Names(p) == want, "first page");
    CHECK(p.scans[0].modified == 1765100050 && p.scans[0].bytes == 123, "modified %lld bytes %llu",
          (long long)p.scans[0].modified, (unsigned long long)p.scans[0].bytes);
    CHECK(p.more && *p.more == p.scans.back().cursor, "more");

    q.before = p.more;
    CHECK(store.List(q, p, error), "second page");
    want = {"same-time-a", "same-time-b", "recovered_20261207_101010"};
    CHECK(Names(p) == want, "second page names");
    q.before = p.more;
    CHECK(store.List(q, p, error), "third page");
    want = {"dLidar-scan-0002", "dLidar-scan-0001"};
    CHECK(Names(p) == want && !p.more, "last page");

    // A deleted entry does not break paging: continue after a cursor whose folder is gone.
    q.limit = 2;
    q.before.reset();
    CHECK(store.List(q, p, error), "page");
    std::string cursor = *p.more;
    fs::remove_all(dir + "/" + p.scans.back().name);
    q.before = cursor;
    CHECK(store.List(q, p, error) && Names(p).front() == "dLidar-scan-0003", "after a deleted cursor folder");

    q.before = std::string("garbage");
    CHECK(!store.List(q, p, error) && !error.empty(), "bad cursor");
    fs::remove_all(dir);
}

void TestRenameDelete()
{
    printf("rename never replaces, delete removes everything, FolderName\n");
    std::string dir = MakeTempDir();
    Folder(dir, "dLidar-scan-0007", 1765100000);
    Folder(dir, "dLidar-scan-0008", 1765100010);
    std::ofstream(dir + "/afile") << "x";
    FileScanStore store(dir);
    std::string error;
    CHECK(store.Rename("dLidar-scan-0007", "Cave entrance", error) == ScanResult::Ok, "rename: %s", error.c_str());
    CHECK(fs::exists(dir + "/Cave entrance/lidar.laz") && !fs::exists(dir + "/dLidar-scan-0007"), "renamed with its files");
    CHECK(store.Rename("dLidar-scan-0008", "Cave entrance", error) == ScanResult::Exists, "target exists");
    // Any name Linux allows (Scans checks the rule): UTF-8 and shell characters pass through untouched.
    for (const char *odd : {"szelek bejárat 50m", "Höhle: *?\"<>|\\ $(x) `y` %s", "洞窟 🦇"})
    {
        CHECK(store.Rename("dLidar-scan-0008", odd, error) == ScanResult::Ok && fs::exists(dir + "/" + odd + "/lidar.laz"),
              "rename to '%s': %s", odd, error.c_str());
        ScanPage p;
        ScanQuery q;
        CHECK(store.List(q, p, error) && std::count_if(p.scans.begin(), p.scans.end(), [&](const ScanEntry &e) { return e.name == odd; }) == 1,
              "listed unchanged: %s", odd);
        CHECK(store.Rename(odd, "dLidar-scan-0008", error) == ScanResult::Ok, "back from '%s'", odd);
    }
    CHECK(store.Rename("dLidar-scan-0008", "afile", error) == ScanResult::Exists, "target is a file");
    CHECK(fs::exists(dir + "/dLidar-scan-0008/lidar.laz"), "nothing replaced");
    CHECK(store.Rename("nope", "x", error) == ScanResult::NotFound, "rename missing");
    CHECK(store.Rename("afile", "x", error) == ScanResult::NotFound, "a file is not a scan");
    CHECK(store.Delete("Cave entrance", error) == ScanResult::Ok && !fs::exists(dir + "/Cave entrance"), "deleted");
    CHECK(store.Delete("Cave entrance", error) == ScanResult::NotFound, "delete missing");
    CHECK(store.Delete("afile", error) == ScanResult::NotFound && fs::exists(dir + "/afile"), "a file is not deleted");

    CHECK(store.FolderName(dir + "/dLidar-scan-0008") == std::optional<std::string>("dLidar-scan-0008"), "folder name");
    CHECK(store.FolderName(dir + "/dLidar-scan-0008/") == std::optional<std::string>("dLidar-scan-0008"), "trailing slash");
    CHECK(!store.FolderName(dir) && !store.FolderName(dir + "/") && !store.FolderName(dir + "/a/b") &&
              !store.FolderName("/elsewhere/x") && !store.FolderName(dir + "x/y"),
          "not a folder of the directory");
    fs::remove_all(dir);
}

void TestNumberingAfterRename()
{
    printf("numbering ignores a renamed folder\n");
    std::string dir = MakeTempDir();
    Folder(dir, "dLidar-scan-0008", 1765100000);
    Folder(dir, "dLidar-scan-0009", 1765100010);
    FileScanStore store(dir);
    std::string error;
    CHECK(NextScanNumber(dir) == 10, "before");
    CHECK(store.Rename("dLidar-scan-0009", "Cave", error) == ScanResult::Ok, "rename");
    CHECK(NextScanNumber(dir) == 9, "after renaming the highest: %d", NextScanNumber(dir));
    fs::remove_all(dir);
}
PassageEvent Passage(bool start, double t, double duration = 0, const std::string &note = "")
{
    PassageEvent e;
    e.start = start;
    e.t = start ? t : t + duration;
    e.decided_t = start ? t + 3 : e.t;
    e.since = t;
    e.axis = {0.98, 0.1, 0.05};
    e.reading = "l_min";
    e.value = 3.25;
    e.l_min = 3.25;
    e.ratio = 0.004;
    e.duration = duration;
    e.note = note;
    return e;
}

void Write(const std::string &path, const std::string &text) { std::ofstream(path, std::ios::binary) << text; }

void TestSummary()
{
    printf("Summary: format 6, format 5, older, no timing file, newest recording, not found\n");
    std::string dir = MakeTempDir();
    FileScanStore store(dir);
    std::string error;

    // Format 6, written by the real writers: ImuTimeline::Report() and FileEventLog.
    fs::create_directory(dir + "/six");
    ImuTimeline timeline;
    Write(dir + "/six/" + TimingName(7), "{\n  \"recording_format_version\": 6,\n" + timeline.Report().substr(2));
    {
        FileEventLog log(dir + "/six", 7);
        log.Append({WarningKind::LensDirty, "WARNING: lens dirty"}, std::nullopt);
        log.Append({WarningKind::LensDirty, "WARNING: lens dirty again"}, 12.0);
        PassageEvent s = Passage(true, 30), e = Passage(false, 30, 11, "recording_end");
        log.Append({WarningKind::BlindPassage, PassageEventText(s), s}, 33.0);
        log.Append({WarningKind::StorageFailed, "ERROR: disk"}, 40.5);
        log.Append({WarningKind::BlindPassageEnd, PassageEventText(e), e}, 41.0);
    }
    ScanSummary sum;
    CHECK(store.Summary("six", sum, error) == ScanResult::Ok, "six");
    CHECK(sum.summary && sum.summary->imu_mode == "undecided" && sum.summary->decision == timeline.Decision() &&
              sum.summary->imu_in == 0 && sum.summary->lost_samples == 0,
          "summary from Report()");
    CHECK(sum.events_recorded && sum.events.size() == 4, "4 events (%zu)", sum.events.size());
    if (sum.events.size() == 4)
    {
        CHECK(!sum.events[0].t && sum.events[0].kind == WarningKind::LensDirty && sum.events[0].text == "WARNING: lens dirty",
              "lens before the first point");
        CHECK(sum.events[1].t == 12.0, "lens at 12");
        const ScanEvent &p = sum.events[2];
        CHECK(p.kind == WarningKind::BlindPassage && p.t == 30.0 && p.passage && p.passage->decided_t == 33.0 &&
                  p.duration == 11.0 && p.note == "recording_end" &&
                  p.text == "WARNING: blind passage along (0.98, 0.10, 0.05) since 30.0 s",
              "one passage entry at its start, with its end");
        CHECK(sum.events[3].kind == WarningKind::StorageFailed && sum.events[3].t == 40.5, "storage failure at 40.5");
    }

    // Format 5: blind passages only, a start without an end, a cut last row.
    fs::create_directory(dir + "/five");
    Write(dir + "/five/" + PassageEventsName(3),
          std::string(FileEventLog::kHeaderV5) + FileEventLog::PassageColumns(Passage(true, 5)) + "\n" +
              FileEventLog::PassageColumns(Passage(false, 5, 4)) + "\n" + FileEventLog::PassageColumns(Passage(true, 20)) +
              "\n" + "start\t30.0");
    Write(dir + "/five/" + TimingName(3), "{\n  \"imu_time_source\": \"sensor\",\n  \"decision\": \"a \\\"q\\\" \\\\ b\",\n"
                                          "  \"imu_samples_in\": 10,\n  \"imu_samples_out\": 9,\n  \"lost_samples\": 1,\n"
                                          "  \"nested\": {\n    \"decision\": \"inner\"\n  }\n}\n");
    CHECK(store.Summary("five", sum, error) == ScanResult::Ok, "five");
    CHECK(sum.summary && sum.summary->imu_mode == "sensor" && sum.summary->decision == "a \"q\" \\ b" && sum.summary->imu_in == 10 &&
              sum.summary->imu_out == 9 && sum.summary->lost_samples == 1,
          "summary keys, unescaped, nested keys ignored: %s", sum.summary ? sum.summary->decision.c_str() : "-");
    CHECK(!sum.events_recorded && sum.events.size() == 2 && sum.events[0].duration == 4.0 &&
              sum.events[0].text == "WARNING: blind passage along (0.98, 0.10, 0.05) since 5.0 s" && !sum.events[1].duration,
          "format 5: two passages, the second without an end (%zu)", sum.events.size());

    // Older: a timing file, no events file.
    fs::create_directory(dir + "/old");
    Write(dir + "/old/" + TimingName(1), "{\n  \"imu_time_source\": \"host_aligned\",\n  \"decision\": \"x\",\n"
                                         "  \"imu_samples_in\": 1,\n  \"imu_samples_out\": 1,\n  \"lost_samples\": 0\n}\n");
    CHECK(store.Summary("old", sum, error) == ScanResult::Ok && sum.summary && sum.summary->imu_mode == "host_aligned" &&
              sum.events.empty() && !sum.events_recorded,
          "older scan");

    // No timing file; a broken one; the newest of two recordings.
    fs::create_directory(dir + "/none");
    CHECK(store.Summary("none", sum, error) == ScanResult::Ok && !sum.summary && sum.events.empty(), "no files");
    Write(dir + "/none/" + TimingName(2), "{\n  \"imu_time_source\": \"sensor\"\n}\n");
    CHECK(store.Summary("none", sum, error) == ScanResult::Ok && !sum.summary, "missing keys: no summary");
    Write(dir + "/none/" + TimingName(4), "{\n  \"imu_time_source\": \"host\",\n  \"decision\": \"newest\",\n"
                                          "  \"imu_samples_in\": 1,\n  \"imu_samples_out\": 1,\n  \"lost_samples\": 0\n}\n");
    CHECK(store.Summary("none", sum, error) == ScanResult::Ok && sum.summary && sum.summary->decision == "newest", "newest timing file");
    Write(dir + "/none/" + PassageEventsName(4), "something else\n");
    CHECK(store.Summary("none", sum, error) == ScanResult::Ok && sum.events.empty() && !sum.events_recorded, "unknown header");

    CHECK(store.Summary("nope", sum, error) == ScanResult::NotFound, "not found");

    // The summary file is read when it is the newest recording's.
    CHECK(WriteRecordingSummary(dir + "/six", 7), "write six's summary file");
    ScanSummary from_file;
    CHECK(store.Summary("six", from_file, error) == ScanResult::Ok && from_file.events.size() == 4 &&
              from_file.events[2].duration == 11.0 && from_file.events[2].passage->axis[1] == 0.1 && !from_file.events[0].t,
          "six from its summary file");
    ScanSummary edited = from_file;
    edited.summary->decision = "from the file: \"quoted\" \\ tab\t nl\n \x01 bejárat \xf0\x9f\x98\x80";
    CHECK(WriteSummaryFile(dir + "/six/" + SummaryName(7), edited, error), "rewrite");
    CHECK(store.Summary("six", sum, error) == ScanResult::Ok && sum.summary && sum.summary->decision == edited.summary->decision,
          "preferred over timing, escapes round-trip: %s", sum.summary ? sum.summary->decision.c_str() : "-");
    Write(dir + "/six/" + SummaryName(7), "{\"summary\": null, \"events\": [");
    CHECK(store.Summary("six", sum, error) == ScanResult::Ok && sum.summary && sum.summary->decision == timeline.Decision() &&
              sum.events.size() == 4,
          "a broken summary file: timing + events");
    Write(dir + "/six/" + SummaryName(6), "{}");
    fs::remove(dir + "/six/" + SummaryName(7));
    CHECK(store.Summary("six", sum, error) == ScanResult::Ok && sum.events.size() == 4, "an older recording's summary file is not used");
    ScanSummary parsed;
    Write(dir + "/x.json", "{\"summary\": null, \"events_recorded\": false, \"events\": [{\"t\": null, \"kind\": \"later_kind\", \"text\": \"x\"},"
                           " {\"t\": 1.5e1, \"kind\": \"lens_dirty\", \"text\": \"\\u00e9\\ud83d\\ude00\"}]}");
    CHECK(ReadSummaryFile(dir + "/x.json", parsed) && parsed.events.size() == 1 && parsed.events[0].t == 15.0 &&
              parsed.events[0].text == "\xc3\xa9\xf0\x9f\x98\x80",
          "unknown kinds skipped, \\u escapes and surrogates");
    std::string deep(40, '[');
    Write(dir + "/x.json", deep);
    CHECK(!ReadSummaryFile(dir + "/x.json", parsed), "depth bounded");
    fs::remove_all(dir);
}
} // namespace

int main()
{
    TestList();
    TestRenameDelete();
    TestNumberingAfterRename();
    TestSummary();
    return FinishTests("file_scan_store");
}
