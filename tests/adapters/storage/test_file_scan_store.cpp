// FileScanStore (openspec phone-scans) in a temp directory: what is listed
// (folders only, no dot folders, no symlinks), the order and paging, bytes,
// rename without replacing, delete, FolderName, and scan numbering after the
// highest scan was renamed.
#include "adapters/storage/file_scan_store.h"
#include "adapters/storage/recording_files.h"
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
} // namespace

int main()
{
    TestList();
    TestRenameDelete();
    TestNumberingAfterRename();
    return FinishTests("file_scan_store");
}
