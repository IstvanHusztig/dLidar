// Termination paths of ContinuousDataWriter:
//   - a recording killed mid-write leaves no partial CSV row once recovered,
//   - a crash (fatal signal) cuts the CSV back to its last complete row,
//   - SIGINT stops gracefully and produces points.laz,
//   - a leftover points_temp.bin is converted to LAZ on the next start, both
//     the current layout and the header-less one of older builds,
//   - the points temp file is deleted only once the recording is on the card,
//   - the CSV row format is unchanged,
//   - recording format 2: LAZ extra bytes, packetstateNNNN.tsv and the
//     recording keys in timingNNNN.json.
#include "adapters/storage/recording_writer.h"
#include "adapters/storage/recovery.h"
#include "adapters/storage/file_recording_storage.h"
#include "adapters/storage/laz_reader.h"
#include "adapters/storage/summary_file.h"
#include "app/signals.h"
#include "domain/recording/recording_info.h"
#include <dll/laszip_api.h>
#include "adapters/storage/packet_log.h"
#include "adapters/unitree_l2/l2_packet_state.h"

#include <cmath>
#include <cstring>
#include <cstdlib>
#include <functional>
#include <random>
#include <set>
#include <sstream>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

// Stand-ins for the system's fsync and syncfs: they tell the test when dLidar
// waits for the card, and can report a card error or stop the process there.
namespace
{
std::function<int(const char *call, const std::string &path)> g_on_store;

int Store(const char *call, long number, int fd)
{
    if (g_on_store)
    {
        char path[4096] = {};
        ssize_t n = readlink(("/proc/self/fd/" + std::to_string(fd)).c_str(), path, sizeof path - 1);
        if (int error = g_on_store(call, std::string(path, n > 0 ? (size_t)n : 0)))
        {
            errno = error;
            return -1;
        }
    }
    return (int)syscall(number, fd);
}
} // namespace
extern "C" int fsync(int fd) { return Store("fsync", SYS_fsync, fd); }
extern "C" int syncfs(int fd) noexcept { return Store("syncfs", SYS_syncfs, fd); }

using namespace unitree_lidar_sdk;
using dlidar::l2::AppendPacketStateRow;
using dlidar::l2::MakePointPacketState;
using dlidar::l2::kPacketStateHeader;
using dlidar::l2::kRecordingProfile;
using namespace dlidar;

namespace fs = std::filesystem;

namespace
{
int g_failures = 0;

#define CHECK(cond, ...)                                       \
    do                                                         \
    {                                                          \
        if (!(cond))                                           \
        {                                                      \
            g_failures++;                                      \
            printf("  FAIL %s:%d: %s ", __FILE__, __LINE__, #cond); \
            printf(__VA_ARGS__);                               \
            printf("\n");                                      \
        }                                                      \
    } while (0)

std::string MakeTempDir()
{
    std::string tmpl = (fs::temp_directory_path() / "dlidar_test_XXXXXX").string();
    std::vector<char> buf(tmpl.begin(), tmpl.end());
    buf.push_back('\0');
    char *dir = mkdtemp(buf.data());
    if (!dir)
    {
        perror("mkdtemp");
        exit(2);
    }
    return dir;
}

std::string ReadFile(const std::string &path)
{
    std::ifstream in(path, std::ios::binary);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

ImuSample Imu(int64_t i)
{
    ImuSample d{};
    d.GyroX = 0.001f * (float)i;
    d.GyroY = -0.25f;
    d.GyroZ = 3.14159f;
    d.AccelerationX = 0.01f;
    d.AccelerationY = -0.98765f;
    d.AccelerationZ = 1.0f / 3.0f;
    d.ImuId = 0;
    d.LidarTimestamp = 1194700 * i;
    d.EpochTimestamp = 1759300000000000000LL + d.LidarTimestamp;
    return d;
}

PointRecord Point(int64_t i)
{
    PointRecord p{};
    p.x = 0.001f * (float)(i % 10000);
    p.y = -2.5f + 0.0001f * (float)(i % 777);
    p.z = 1.25f;
    p.intensity = (float)(i % 256);
    p.time = 1e-5 * (double)i;
    p.ring = 1;
    p.range = 0.5f + 0.001f * (float)(i % 5000);
    p.alpha = -1.5f + 1e-4f * (float)(i % 30000);
    p.theta = 1e-3f * (float)(i % 6283);
    p.packet_seq = (uint32_t)(i / 300);
    p.raw_range = (uint16_t)(500 + i % 5000);
    p.sample_index = (uint16_t)(i % 300);
    return p;
}

PointDLidarV1 PointV1(int64_t i)
{
    PointRecord p = Point(i);
    return PointDLidarV1{p.x, p.y, p.z, p.intensity, p.time, p.ring};
}

// Points in a points temp file of `bytes` bytes in the current layout.
uint64_t TempPoints(uint64_t bytes) { return bytes < kPointsTempHeaderSize ? 0 : (bytes - kPointsTempHeaderSize) / sizeof(PointRecord); }

SensorChunk Chunk(int index, int64_t &imu_next, int64_t &point_next, int imu_rows, int points)
{
    SensorChunk c;
    c.chunk_index = index;
    for (int i = 0; i < imu_rows; i++)
        c.imu_data.push_back(Imu(imu_next++));
    for (int i = 0; i < points; i++)
        c.points.push_back(Point(point_next++));
    return c;
}

// Every line ends with '\n', the first is the header, the rest have 9
// numeric fields with strictly increasing timestamps.
bool CsvIsClean(const std::string &path, size_t *rows_out, std::string *why)
{
    std::string text = ReadFile(path);
    if (text.empty() || text.back() != '\n')
    {
        *why = "missing trailing newline / partial last line";
        return false;
    }
    std::istringstream in(text);
    std::string line;
    std::getline(in, line);
    if (line + "\n" != kImuCsvHeader)
    {
        *why = "bad header";
        return false;
    }
    size_t rows = 0;
    long long last = -1;
    while (std::getline(in, line))
    {
        std::istringstream fields(line);
        std::string f;
        std::vector<std::string> v;
        while (fields >> f)
            v.push_back(f);
        if (v.size() != 9)
        {
            *why = "row " + std::to_string(rows) + " has " + std::to_string(v.size()) + " fields: " + line;
            return false;
        }
        long long ts = std::stoll(v[7]);
        if (ts <= last)
        {
            *why = "timestamps not increasing at row " + std::to_string(rows);
            return false;
        }
        last = ts;
        rows++;
    }
    *rows_out = rows;
    return true;
}

// Reads lidar0001.laz in dir and checks it against Point(i): the standard
// fields always, the extra bytes from format 2 on, the format in
// generating_software and (from format 3) the L2's system identifier.
uint64_t CheckLaz(const std::string &dir, uint64_t expected_total, int format = kRecordingFormatVersion)
{
    const bool extra = format >= 2;
    uint64_t index = 0;
    {
        std::string path = JoinPath(dir, LazName(1));
        CHECK(fs::exists(path), "no %s", path.c_str());
        laszip_POINTER reader;
        laszip_create(&reader);
        laszip_BOOL compressed = 0;
        CHECK(!laszip_open_reader(reader, path.c_str(), &compressed), "%s", path.c_str());
        laszip_header *header;
        laszip_get_header_pointer(reader, &header);
        laszip_point *pt;
        laszip_get_point_pointer(reader, &pt);
        CHECK(compressed, "%s not compressed", path.c_str());
        CHECK(header->version_major == 1 && header->version_minor == 2 && header->point_data_format == 1,
              "LAS %d.%d format %d", header->version_major, header->version_minor, header->point_data_format);
        CHECK(header->point_data_record_length == (extra ? 48 : 28), "record length %d", header->point_data_record_length);
        CHECK(pt->num_extra_bytes == (extra ? 20 : 0), "%d extra bytes", pt->num_extra_bytes);
        if (extra)
            CHECK(std::string(header->generating_software) == "dLidar recording format " + std::to_string(format),
                  "generating_software '%.32s', expected format %d", header->generating_software, format);
        CHECK(std::string(header->system_identifier, strnlen(header->system_identifier, 32)) ==
                  (format >= 3 ? kRecordingProfile.las_system_identifier : ""),
              "system_identifier '%.32s' for format %d", header->system_identifier, format);
        for (laszip_U32 i = 0; i < header->number_of_point_records; i++, index++)
        {
            laszip_read_point(reader);
            laszip_F64 c[3];
            laszip_get_coordinates(reader, c);
            PointRecord e = Point((int64_t)index);
            bool ok = std::fabs(c[0] - e.x) < 1e-4 && std::fabs(c[1] - e.y) < 1e-4 && std::fabs(c[2] - e.z) < 1e-4 &&
                      pt->gps_time == e.time && pt->intensity == (laszip_U16)e.intensity && pt->user_data == 1 &&
                      pt->classification == 0 && pt->point_source_ID == 0 && pt->return_number == 0;
            if (ok && extra)
            {
                laszip_U8 expect[20];
                PackLazExtraBytes(e, expect);
                ok = memcmp(pt->extra_bytes, expect, sizeof expect) == 0;
            }
            if (!ok)
            {
                CHECK(ok, "point %llu of %s differs", (unsigned long long)index, path.c_str());
                break;
            }
        }
        laszip_close_reader(reader);
        laszip_destroy(reader);
    }
    CHECK(index == expected_total, "LAZ has %llu points, expected %llu", (unsigned long long)index,
          (unsigned long long)expected_total);
    return index;
}

void TestRowFormatUnchanged()
{
    printf("row format unchanged\n");
    ImuSample d = Imu(12345);
    std::ostringstream old;
    old << std::fixed << std::setprecision(17)
        << d.GyroX << " " << d.GyroY << " " << d.GyroZ << " "
        << d.AccelerationX << " " << d.AccelerationY << " " << d.AccelerationZ << " "
        << d.ImuId << " " << d.LidarTimestamp << " " << d.EpochTimestamp << "\n";
    std::string row;
    AppendImuRow(row, d);
    CHECK(row == old.str(), "\n    new: %s    old: %s", row.c_str(), old.str().c_str());
}

// A child records in a loop and is SIGKILLed at a random moment. The next
// start (RecoverInterruptedRecording) must leave a clean CSV and LAZ.
void TestKilledMidWrite()
{
    printf("killed mid-write -> recovered on next start\n");
    std::mt19937 rng(7);
    int partial_before_recovery = 0;
    for (int run = 0; run < 12; run++)
    {
        std::string dir = MakeTempDir();
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0)
        {
            ContinuousDataWriter w(kRecordingProfile);
            if (!w.Open(dir))
                _exit(3);
            int64_t imu = 0, pts = 0;
            for (int c = 0;; c++)
                w.AppendChunk(Chunk(c, imu, pts, 3000, 5000));
        }
        usleep(20000 + rng() % 150000);
        kill(pid, SIGKILL);
        int status;
        waitpid(pid, &status, 0);

        std::string text = ReadFile(JoinPath(dir, ImuCsvName(1)));
        partial_before_recovery += !text.empty() && text.back() != '\n';
        uint64_t temp_bytes = fs::file_size(JoinPath(dir, PointsTempName(1)));

        CHECK(RecoverInterruptedRecording(dir, false, {kRecordingProfile}), "run %d", run);
        size_t rows = 0;
        std::string why;
        CHECK(CsvIsClean(JoinPath(dir, ImuCsvName(1)), &rows, &why), "run %d: %s", run, why.c_str());
        CHECK(!fs::exists(JoinPath(dir, PointsTempName(1))), "temp file left in run %d", run);
        CheckLaz(dir, TempPoints(temp_bytes));
        fs::remove_all(dir);
    }
    printf("  (%d of 12 kills had left a partial row before recovery)\n", partial_before_recovery);
}

// A crash while a row is half written: the fatal-signal handler cuts the
// CSV back to the last complete row before the process dies.
void TestCrashTruncatesCsv()
{
    printf("crash (SIGABRT) with a half-written row -> handler truncates\n");
    std::string dir = MakeTempDir();
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0)
    {
        InstallSignalHandlers();
        ContinuousDataWriter w(kRecordingProfile);
        if (!w.Open(dir))
            _exit(3);
        int64_t imu = 0, pts = 0;
        for (int c = 0; c < 3; c++)
            w.AppendChunk(Chunk(c, imu, pts, 100, 10));
        const char partial[] = "0.00100000004749745 -0.25000";
        ssize_t ignored = write(CrashTruncateFd().load(), partial, sizeof partial - 1);
        (void)ignored;
        abort();
    }
    int status;
    waitpid(pid, &status, 0);
    CHECK(WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT, "child did not abort");
    size_t rows = 0;
    std::string why;
    CHECK(CsvIsClean(JoinPath(dir, ImuCsvName(1)), &rows, &why), "%s", why.c_str());
    CHECK(rows == 300, "%zu rows", rows);

    // Points of the crashed recording are finalized on the next start, in
    // their own directory so the next recording cannot overwrite them.
    CHECK(RecoverInterruptedRecording(dir, true, {kRecordingProfile}), "recovery");
    fs::path recovered;
    for (const auto &e : fs::directory_iterator(dir))
        if (e.is_directory() && e.path().filename().string().rfind("recovered_", 0) == 0)
            recovered = e.path();
    CHECK(!recovered.empty(), "no recovered_* directory");
    if (!recovered.empty())
    {
        CHECK(CsvIsClean((recovered / ImuCsvName(1)).string(), &rows, &why) && rows == 300, "%s", why.c_str());
        CheckLaz(recovered.string(), 30);
    }
    CHECK(!fs::exists(JoinPath(dir, PointsTempName(1))), "temp file left");
    CHECK(!fs::exists(JoinPath(dir, ImuCsvName(1))), "CSV not moved");
    fs::remove_all(dir);
}

// SIGINT ends the recording through the normal path: LAZ written, no temp.
void TestSigintFinalizes()
{
    printf("SIGINT -> graceful stop, LAZ written\n");
    std::string dir = MakeTempDir();
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0)
    {
        InstallSignalHandlers();
        ContinuousDataWriter w(kRecordingProfile);
        if (!w.Open(dir))
            _exit(3);
        int64_t imu = 0, pts = 0;
        for (int c = 0; !StopRequested(); c++)
            w.AppendChunk(Chunk(c, imu, pts, 200, 2000));
        _exit(w.CloseAndPackageLAZ() ? 0 : 4);
    }
    usleep(150000);
    kill(pid, SIGINT);
    int status;
    waitpid(pid, &status, 0);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0, "child status %d", status);
    size_t rows = 0;
    std::string why;
    CHECK(CsvIsClean(JoinPath(dir, ImuCsvName(1)), &rows, &why), "%s", why.c_str());
    CHECK(!fs::exists(JoinPath(dir, PointsTempName(1))), "temp file left");
    CHECK(fs::exists(JoinPath(dir, LazName(1))), "no lidar0001.laz");
    CheckLaz(dir, rows / 200 * 2000);
    fs::remove_all(dir);
}

// The raw points are deleted only once the recording is on the card: the LAZ is
// stored before it gets its name, then the folder, then the temp file goes. A
// stop at either point, or a card error there, is finished on the next start.
void TestStoredBeforeTempDeleted()
{
    printf("points temp file deleted only once the recording is on the card\n");
    auto record = [](const std::string &dir) {
        ContinuousDataWriter w(kRecordingProfile);
        int64_t imu = 0, pts = 0;
        bool ok = w.Open(dir);
        for (int c = 0; c < 3; c++)
            w.AppendChunk(Chunk(c, imu, pts, 200, 2000));
        return ok && w.CloseAndPackageLAZ();
    };
    auto files = [](const std::string &dir) {
        std::string laz = JoinPath(dir, LazName(1));
        return std::string(fs::exists(JoinPath(dir, PointsTempName(1))) ? "temp " : "") +
               (fs::exists(laz + ".tmp") ? "part " : "") + (fs::exists(laz) ? "laz" : "");
    };
    {
        std::string dir = MakeTempDir(), log;
        g_on_store = [&](const char *call, const std::string &path) {
            if (path != JoinPath(dir, ImuCsvName(1))) // stored when it is closed, before
                log += std::string(call) + " " + fs::path(path).filename().string() + ": " + files(dir) + "\n";
            return 0;
        };
        CHECK(record(dir), "saving");
        g_on_store = nullptr;
        std::string want = "fsync lidar0001.laz.tmp: temp part \nsyncfs " + fs::path(dir).filename().string() + ": temp laz\n";
        CHECK(log == want, "stored:\n%s", log.c_str());
        CHECK(files(dir) == "laz", "after saving: %s", files(dir).c_str());
        fs::remove_all(dir);
    }
    const std::string part = LazName(1) + ".tmp";
    for (bool at_folder : {false, true})
        for (bool killed : {false, true})
        {
            std::string dir = MakeTempDir();
            auto here = [&](const char *call, const std::string &path) {
                return at_folder ? strcmp(call, "syncfs") == 0 : fs::path(path).filename() == part;
            };
            if (killed)
            {
                fflush(stdout);
                pid_t pid = fork();
                if (pid == 0)
                {
                    g_on_store = [&](const char *call, const std::string &path) {
                        if (here(call, path))
                            kill(getpid(), SIGKILL);
                        return 0;
                    };
                    record(dir);
                    _exit(0);
                }
                int status;
                waitpid(pid, &status, 0);
                CHECK(WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL, "child status %d", status);
            }
            else
            {
                g_on_store = [&](const char *call, const std::string &path) { return here(call, path) ? EIO : 0; };
                CHECK(!record(dir), "a card error must fail the saving");
                g_on_store = nullptr;
                CHECK(!fs::exists(JoinPath(dir, part)), "half stored LAZ left");
            }
            CHECK(fs::exists(JoinPath(dir, PointsTempName(1))), "temp file gone (folder %d, killed %d)", at_folder, killed);
            CHECK(RecoverInterruptedRecording(dir, false, {kRecordingProfile}), "recovery");
            CHECK(files(dir) == "laz", "after recovery: %s", files(dir).c_str());
            CheckLaz(dir, 6000);
            fs::remove_all(dir);
        }
}

// A temp file left by an earlier build (recording format 1: no header, 32-byte
// records) or by a crash of this one, with a partial last point and a partial
// CSV row, is converted to lidar0001.laz on the next start.
void TestLeftoverTempConverted(int format)
{
    printf("leftover points_temp0001.bin (format %d) -> lidar0001.laz on next start\n", format);
    const bool format1 = format == 1;
    std::string dir = MakeTempDir();
    {
        std::ofstream bin(JoinPath(dir, PointsTempName(1)), std::ios::binary);
        if (format == 2)
        {
            char header[kPointsTempHeaderSize] = {}; // magic v2, record size, 4 zero bytes
            uint32_t record_size = sizeof(PointRecord);
            memcpy(header, kPointsTempMagicV2, sizeof kPointsTempMagicV2);
            memcpy(header + 8, &record_size, sizeof record_size);
            bin.write(header, sizeof header);
        }
        else if (format >= 3 && format <= 5)
        {
            // A leftover of a format 3, 4 or 5 build: the same layout, its own magic.
            std::ostringstream h;
            WritePointsTempHeader(h, kRecordingProfile.sensor_id);
            std::string header = h.str();
            memcpy(&header[0], format == 3 ? kPointsTempMagicV3 : format == 4 ? kPointsTempMagicV4 : kPointsTempMagicV5,
                   sizeof kPointsTempMagicV3);
            bin << header;
        }
        else if (format == 6)
            WritePointsTempHeader(bin, kRecordingProfile.sensor_id);
        for (int64_t i = 0; i < 25000; i++)
        {
            if (format1)
            {
                PointDLidarV1 p = PointV1(i);
                bin.write(reinterpret_cast<const char *>(&p), sizeof p);
            }
            else
            {
                PointRecord p = Point(i);
                bin.write(reinterpret_cast<const char *>(&p), sizeof p);
            }
        }
        bin.write("partial-point", 13);
        std::ofstream csv(JoinPath(dir, ImuCsvName(1)), std::ios::binary);
        std::string rows = kImuCsvHeader;
        for (int i = 0; i < 10; i++)
            AppendImuRow(rows, Imu(i));
        csv << rows << "0.0010000000474974 -0.2500000000";
        if (format == 6)
        {
            FileEventLog log(dir, 1);
            log.Append({WarningKind::StorageSlow, "WARNING: slow"}, 2.5);
        }
    }
    CHECK(sizeof(PointRecord) == 48 && sizeof(PointDLidarV1) == 32, "PointRecord is %zu bytes", sizeof(PointRecord));

    CHECK(RecoverInterruptedRecording(dir, false, {kRecordingProfile}), "recovery");
    size_t rows = 0;
    std::string why;
    CHECK(CsvIsClean(JoinPath(dir, ImuCsvName(1)), &rows, &why) && rows == 10, "%s rows %zu", why.c_str(), rows);
    CHECK(fs::exists(JoinPath(dir, LazName(1))), "missing lidar0001.laz");
    CHECK(!fs::exists(JoinPath(dir, PointsTempName(1))), "temp file left");
    CheckLaz(dir, 25000, format);
    // The recovered recording gets its summary file, with its warnings up to the interruption.
    ScanSummary summary;
    CHECK(ReadSummaryFile(JoinPath(dir, SummaryName(1)), summary) && !summary.summary, "summary file of the leftover");
    if (format == 6)
        CHECK(summary.events_recorded && summary.events.size() == 1 && summary.events[0].kind == WarningKind::StorageSlow &&
                  summary.events[0].t == 2.5,
              "the leftover's warning");

    // Nothing left to recover: a second start does nothing.
    CHECK(RecoverInterruptedRecording(dir, true, {kRecordingProfile}), "second recovery");
    CHECK(fs::exists(JoinPath(dir, ImuCsvName(1))), "CSV moved without a temp file");
    fs::remove_all(dir);
}

// A leftover is finished as the sensor that recorded it (the id in its temp
// header), not the current one; an unknown sensor id keeps the temp file.
void TestLeftoverOtherSensor()
{
    printf("a leftover of another sensor is finished with its profile; an unknown one is kept\n");
    const RecordingProfile other{2, "other_sensor", "Other Sensor",
                                 {"other range", "other raw", "other index", "other seq", "other alpha", "other theta"},
                                 "other_a\tother_b\n"};
    std::string dir = MakeTempDir();
    {
        std::ofstream bin(JoinPath(dir, PointsTempName(1)), std::ios::binary);
        WritePointsTempHeader(bin, other.sensor_id);
        for (int64_t i = 0; i < 1000; i++)
        {
            PointRecord p = Point(i);
            bin.write(reinterpret_cast<const char *>(&p), sizeof p);
        }
        std::ofstream(JoinPath(dir, PacketStateName(1))) << other.packet_state_header << "1\t2"; // partial row
    }
    FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile, other});
    CHECK(storage.RecoverLeftovers(false), "recovery");
    std::string laz = ReadFile(JoinPath(dir, LazName(1)));
    CHECK(laz.find("other raw") != std::string::npos && laz.find("Other Sensor") != std::string::npos &&
              laz.find("range as sent by the L2") == std::string::npos,
          "the LAZ has the other sensor's descriptions and system identifier");
    CHECK(ReadFile(JoinPath(dir, PacketStateName(1))) == other.packet_state_header, "packetstate trimmed to its header");
    fs::remove_all(dir);

    dir = MakeTempDir();
    {
        std::ofstream bin(JoinPath(dir, PointsTempName(1)), std::ios::binary);
        WritePointsTempHeader(bin, 9);
        PointRecord p = Point(0);
        bin.write(reinterpret_cast<const char *>(&p), sizeof p);
    }
    CHECK(!RecoverInterruptedRecording(dir, false, {kRecordingProfile, other}), "an unknown sensor id fails");
    CHECK(fs::exists(JoinPath(dir, PointsTempName(1))) && !fs::exists(JoinPath(dir, LazName(1))), "its temp file is kept");
    fs::remove_all(dir);
}

// Each recording takes the next free number; its IMU CSV and LAZ share it and
// earlier recordings are never overwritten.
void TestSessionNumbering()
{
    printf("recordings are numbered, imu and lidar files share the number\n");
    std::string dir = MakeTempDir();
    CHECK(NextSessionIndex(dir) == 1, "first session is not 1");
    for (int expect = 1; expect <= 3; expect++)
    {
        ContinuousDataWriter w(kRecordingProfile);
        CHECK(w.Open(dir), "open %d", expect);
        CHECK(w.SessionIndex() == expect, "session %d got %d", expect, w.SessionIndex());
        int64_t imu = 0, pts = 0;
        w.AppendChunk(Chunk(0, imu, pts, 10, 100));
        CHECK(w.CloseAndPackageLAZ(), "close %d", expect);
        CHECK(fs::exists(JoinPath(dir, ImuCsvName(expect))), "missing imu %d", expect);
        CHECK(fs::exists(JoinPath(dir, LazName(expect))), "missing lidar %d", expect);
    }
    CHECK(ImuCsvName(2) == "imu0002.csv" && LazName(2) == "lidar0002.laz", "names");

    // A leftover temp file of session 4 is finalized in place as lidar0004.laz.
    { std::ofstream bin(JoinPath(dir, PointsTempName(4)), std::ios::binary); WritePointsTempHeader(bin, kRecordingProfile.sensor_id); PointRecord p = Point(0); bin.write(reinterpret_cast<const char *>(&p), sizeof p); }
    CHECK(NextSessionIndex(dir) == 5, "next after leftover");
    CHECK(RecoverInterruptedRecording(dir, false, {kRecordingProfile}), "recovery");
    CHECK(fs::exists(JoinPath(dir, LazName(4))), "no lidar0004.laz");
    CHECK(NextSessionIndex(dir) == 5, "next after recovery");
    fs::remove_all(dir);
}

// The packet timing log and the timing report are written next to the IMU
// CSV and LAZ, and a recovered recording takes them along.
void TestTimingFiles()
{
    printf("packetsNNNN.bin and timingNNNN.json written and recovered\n");
    std::string dir = MakeTempDir();
    {
        ContinuousDataWriter w(kRecordingProfile);
        CHECK(w.Open(dir), "open");
        int64_t imu = 0, pts = 0;
        SensorChunk c = Chunk(0, imu, pts, 10, 100);
        for (uint32_t i = 0; i < 25; i++)
            c.packets.push_back({1000 + i, 2000 + i, 3000 + i, i, i % 2 ? kPacketTypeImu : kPacketTypePoints, 1e-5f, 120});
        c.timing_report = "{\n  \"imu_time_source\": \"sensor\"\n}\n";
        w.AppendChunk(c);
        CHECK(w.CloseAndPackageLAZ(), "close");
    }
    std::vector<PacketTiming> packets;
    CHECK(ReadPacketLog(JoinPath(dir, PacketLogName(1)), packets) && packets.size() == 25 && packets[24].sensor_ns == 3024 &&
              packets[1].type == kPacketTypeImu,
          "packet log: %zu records", packets.size());
    CHECK(ReadFile(JoinPath(dir, TimingName(1))).find("\"sensor\"") != std::string::npos, "timing report");
    CHECK(NextSessionIndex(dir) == 2, "next session");

    // Killed recording 2: everything of it moves to recovered_<time>/.
    {
        std::ofstream(JoinPath(dir, PointsTempName(2)), std::ios::binary);
        std::ofstream(JoinPath(dir, ImuCsvName(2))) << kImuCsvHeader;
        std::ofstream(JoinPath(dir, TimingName(2))) << "{}";
        std::ofstream(JoinPath(dir, PacketLogName(2)), std::ios::binary).write(kPacketLogMagic, sizeof kPacketLogMagic);
    }
    CHECK(RecoverInterruptedRecording(dir, true, {kRecordingProfile}), "recovery");
    fs::path recovered;
    for (const auto &e : fs::directory_iterator(dir))
        if (e.is_directory())
            recovered = e.path();
    CHECK(!recovered.empty() && fs::exists(recovered / TimingName(2)) && fs::exists(recovered / PacketLogName(2)) &&
              fs::exists(recovered / LazName(2)) && !fs::exists(JoinPath(dir, TimingName(2))),
          "recovered files");
    fs::remove_all(dir);
}

// packetstateNNNN.tsv: header, one row per point packet with stamp_ns on the
// recording zero, the received values, and recovery trims and moves it.
void TestPacketStateFile()
{
    printf("packetstateNNNN.tsv written, trimmed and recovered\n");
    std::string dir = MakeTempDir();
    LidarPointData d{};
    d.info.seq = 41;
    d.info.stamp = TimeStamp{1791547057, 725000000};
    d.state.apd_temperature = 41.25f;
    d.state.sys_rotation_period = 180123;
    d.param.range_scale = 0.001f;
    d.param.beta_angle = 0.0123456789f;
    d.time_increment = 7.732e-6f;
    d.point_num = 300;
    d.com_horizontal_angle_step = 2.7e-4f;
    const int64_t zero = 1791547057721602864;
    {
        ContinuousDataWriter w(kRecordingProfile);
        CHECK(w.Open(dir), "open");
        int64_t imu = 0, pts = 0;
        SensorChunk c = Chunk(0, imu, pts, 10, 100);
        for (int i = 0; i < 3; i++)
        {
            AppendPacketStateRow(c.packet_state_rows, MakePointPacketState(d), zero);
            d.info.seq++;
        }
        w.AppendChunk(c);
        CHECK(w.CloseAndPackageLAZ(), "close");
    }
    std::string text = ReadFile(JoinPath(dir, PacketStateName(1)));
    std::istringstream in(text);
    std::string line;
    std::getline(in, line);
    CHECK(line + "\n" == kPacketStateHeader, "header");
    std::vector<std::string> rows;
    while (std::getline(in, line))
        rows.push_back(line);
    CHECK(rows.size() == 3, "%zu rows", rows.size());
    if (rows.size() == 3)
    {
        std::vector<std::string> f;
        std::istringstream fields(rows[2]);
        for (std::string v; std::getline(fields, v, '\t');)
            f.push_back(v);
        CHECK(f.size() == 29, "%zu columns", f.size());
        if (f.size() == 29)
        {
            int64_t l2 = 1791547057725000000LL;
            CHECK(std::stoll(f[0]) == l2 - zero && std::stoll(f[1]) == l2, "stamps %s %s", f[0].c_str(), f[1].c_str());
            CHECK(f[2] == "43" && f[3] == "300", "seq %s point_num %s", f[2].c_str(), f[3].c_str());
            CHECK(std::stof(f[4]) == d.time_increment && std::stof(f[8]) == 41.25f && f[15] == "180123" &&
                      std::stof(f[17]) == 0.001f && std::stof(f[23]) == d.param.beta_angle && std::stof(f[28]) == 2.7e-4f,
                  "values %s %s %s %s %s %s", f[4].c_str(), f[8].c_str(), f[15].c_str(), f[17].c_str(), f[23].c_str(),
                  f[28].c_str());
        }
    }
    CHECK(NextSessionIndex(dir) == 2, "next session");

    // Killed recording 2 with a partial packet state row.
    {
        std::ofstream(JoinPath(dir, PointsTempName(2)), std::ios::binary);
        std::ofstream(JoinPath(dir, PacketStateName(2))) << kPacketStateHeader << "123\t456\t7";
    }
    CHECK(RecoverInterruptedRecording(dir, true, {kRecordingProfile}), "recovery");
    fs::path recovered;
    for (const auto &e : fs::directory_iterator(dir))
        if (e.is_directory())
            recovered = e.path();
    CHECK(!recovered.empty() && ReadFile((recovered / PacketStateName(2)).string()) == kPacketStateHeader,
          "packet state not trimmed/moved");
    // No file of a recording may look like a point cloud or IMU file to dMapper.
    for (const auto &e : fs::directory_iterator(dir))
    {
        std::string ext = e.path().extension().string();
        std::string stem = e.path().stem().string();
        bool ours = stem.rfind("imu", 0) == 0 || stem.rfind("lidar", 0) == 0;
        CHECK(ours || (ext != ".csv" && ext != ".las" && ext != ".laz"), "unexpected %s", e.path().c_str());
    }
    fs::remove_all(dir);
}

// The recording keys go at the top of timingNNNN.json, the existing keys stay.
void TestRecordingInfo()
{
    printf("timingNNNN.json gets the recording keys\n");
    RecordingInfo info;
    info.lidar_firmware_version = "2.3.\"4\"";
    info.sdk_version = "2.0.4";
    info.work_mode = 0;
    std::string report = "{\n  \"format_version\": 1,\n  \"imu_time_source\": \"sensor\"\n}\n";
    std::string j = AddRecordingInfo(report, info);
    CHECK(j.find("\"recording_format_version\": 6,\n  \"sensor_model\": \"unknown\",\n") != std::string::npos, "%s",
          j.c_str());
    CHECK(j.find("imu_position_m") == std::string::npos, "no IMU position unless the sensor gives one: %s", j.c_str());
    CHECK(j.find("\"lidar_firmware_version\": \"2.3.\\\"4\\\"\",") != std::string::npos, "%s", j.c_str());
    CHECK(j.find("\"lidar_hardware_version\": \"unknown\",") != std::string::npos, "%s", j.c_str());
    CHECK(j.find("\"work_mode\": 0,") != std::string::npos, "%s", j.c_str());
    CHECK(j.find("\"format_version\": 1,\n  \"imu_time_source\": \"sensor\"\n}\n") != std::string::npos, "%s", j.c_str());
}
// Free space: a recording is not opened below the margin (no file), and
// HasRoom says no once the space left is less than finishing it needs.
void TestFreeSpace()
{
    printf("low disk space: no start below the margin, a stop when finishing would not fit\n");
    const uint64_t MB = 1024 * 1024;
    std::string dir = MakeTempDir();
    {
        FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile});
        storage.free_bytes = [&](const std::string &) { return 400 * MB; };
        CHECK(!storage.Open(), "opened with 400 MB free");
        CHECK(fs::is_empty(dir), "files created although the recording was refused");
    }
    {
        uint64_t free = 600 * MB;
        FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile});
        storage.free_bytes = [&](const std::string &) { return free; };
        CHECK(storage.Open(), "open with 600 MB free");
        int64_t imu = 0, pts = 0;
        storage.Append(Chunk(0, imu, pts, 10, 100));
        std::string why;
        CHECK(storage.HasRoom(why) && why.empty(), "room with 600 MB free");
        free = 499 * MB;
        CHECK(!storage.HasRoom(why) && why.find("499 MB free") != std::string::npos &&
                  why.find("500 MB needed") != std::string::npos,
              "no room: %s", why.c_str());
        CHECK(storage.Close(), "close");
    }
    fs::remove_all(dir);
}

// A sensor without diagnostics (no packetstate header): the recording has no
// packetstate file and recovers like any other.
void TestNoDiagnostics()
{
    printf("a sensor without diagnostics writes no packetstate file\n");
    std::string dir = MakeTempDir();
    RecordingProfile no_diagnostics = kRecordingProfile;
    no_diagnostics.packet_state_header = "";
    {
        FileRecordingStorage storage(dir, no_diagnostics, {no_diagnostics});
        CHECK(storage.Open(), "open");
        int64_t imu = 0, pts = 0;
        SensorChunk c = Chunk(0, imu, pts, 10, 100);
        c.packet_state_rows = "ignored\n";
        storage.Append(c);
        CHECK(storage.Close(), "close");
    }
    CHECK(fs::exists(JoinPath(dir, LazName(1))) && fs::exists(JoinPath(dir, ImuCsvName(1))), "recording files");
    CHECK(!fs::exists(JoinPath(dir, PacketStateName(1))), "packetstate file written without diagnostics");

    { std::ofstream bin(JoinPath(dir, PointsTempName(2)), std::ios::binary); WritePointsTempHeader(bin, kRecordingProfile.sensor_id); PointRecord p = Point(0); bin.write(reinterpret_cast<const char *>(&p), sizeof p); }
    FileRecordingStorage storage(dir, no_diagnostics, {no_diagnostics});
    CHECK(storage.RecoverLeftovers(false), "recovery");
    CHECK(fs::exists(JoinPath(dir, LazName(2))) && !fs::exists(JoinPath(dir, PacketStateName(2))), "recovered without packetstate");
    fs::remove_all(dir);
}
void TestEmptyPointCloud()
{
    std::string dir = MakeTempDir();
    FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile});
    CHECK(storage.Open(), "empty capture opens");
    SensorChunk chunk;
    chunk.imu_data.push_back(Imu(1));
    storage.Append(chunk);
    CHECK(storage.Close(), "all-filtered recording finalizes");
    laszip_POINTER reader = nullptr;
    laszip_create(&reader);
    laszip_BOOL compressed;
    int opened = laszip_open_reader(reader, JoinPath(dir, LazName(1)).c_str(), &compressed);
    CHECK(!opened, "empty LAZ readable");
    if (!opened)
    {
        laszip_header *header = nullptr;
        laszip_get_header_pointer(reader, &header);
        CHECK(header->number_of_point_records == 0 && header->min_x == 0 && header->max_x == 0 &&
                  header->min_y == 0 && header->max_y == 0 && header->min_z == 0 && header->max_z == 0,
              "empty bounds must be zero, not extrema from an uninitialized scan");
        laszip_close_reader(reader);
    }
    laszip_destroy(reader);
    fs::remove_all(dir);
}

// Scan folders: names, sanitizing and the numbering across station names and
// the flat files of older builds.
void TestScanFolderNames()
{
    printf("scan folder names and numbers\n");
    CHECK(ScanFolderName("dLidar", 7) == "dLidar-scan-0007", "%s", ScanFolderName("dLidar", 7).c_str());
    CHECK(ScanFolderName("Cave/Unit 2", 12) == "Cave_Unit_2-scan-0012", "%s", ScanFolderName("Cave/Unit 2", 12).c_str());
    CHECK(ScanFolderName(".hidden", 1) == "_hidden-scan-0001", "%s", ScanFolderName(".hidden", 1).c_str());
    CHECK(ScanFolderName("a.b_c-d", 12345) == "a.b_c-d-scan-12345", "%s", ScanFolderName("a.b_c-d", 12345).c_str());
    CHECK(ParseScanNumber("dLidar-scan-0009") == 9 && ParseScanNumber("x-scan-y-scan-0003") == 3, "parse");
    CHECK(ParseScanNumber("recovered_20261207_101010") == 0 && ParseScanNumber("dLidar-scan-") == 0 &&
              ParseScanNumber("dLidar-scan-00a1") == 0,
          "not scan folders");

    std::string dir = MakeTempDir();
    CHECK(NextScanNumber(dir) == 1, "empty directory");
    std::ofstream(JoinPath(dir, LazName(4)));
    std::ofstream(JoinPath(dir, ImuCsvName(4)));
    CHECK(NextScanNumber(dir) == 5, "after flat lidar0004.laz: %d", NextScanNumber(dir));
    fs::create_directory(JoinPath(dir, "dLidar-scan-0009"));
    CHECK(NextScanNumber(dir) == 10, "after dLidar-scan-0009: %d", NextScanNumber(dir));
    fs::create_directory(JoinPath(dir, "recovered_20261207_101010"));
    fs::create_directory(JoinPath(dir, "recovered_20261207_101010-scan-0099x"));
    CHECK(NextScanNumber(dir) == 10, "recovered folders count: %d", NextScanNumber(dir));
    std::ofstream(JoinPath(dir, "notes-scan-0050")); // a file, not a folder
    CHECK(NextScanNumber(dir) == 10, "a file named like a scan folder counts");
    fs::remove_all(dir);
}

// Open(dir, session) numbers the files with the given session.
void TestOpenWithSession()
{
    printf("a writer opened with session 7 writes imu0007.csv\n");
    std::string dir = MakeTempDir();
    ContinuousDataWriter w(kRecordingProfile);
    CHECK(w.Open(dir, 7) && w.SessionIndex() == 7, "open with 7");
    int64_t imu = 0, pts = 0;
    w.AppendChunk(Chunk(0, imu, pts, 10, 100));
    CHECK(w.CloseAndPackageLAZ(), "close");
    CHECK(fs::exists(JoinPath(dir, ImuCsvName(7))) && fs::exists(JoinPath(dir, LazName(7))), "imu0007.csv, lidar0007.laz");
    fs::remove_all(dir);
}

void RecordOnce(FileRecordingStorage &storage)
{
    CHECK(storage.Open(), "open");
    int64_t imu = 0, pts = 0;
    storage.Append(Chunk(0, imu, pts, 10, 100));
    CHECK(storage.Close(), "close");
}

// With a station name each recording gets its own folder; without one the
// files stay flat (replay tools).
// The blind-passage windows (format 5) and the events file (format 6):
// created with their headers when the recording opens, every row on disk as
// soon as it is appended (a kill keeps it), whole rows in fixed formats; the
// blind-passage rows keep their format 5 columns; no .csv/.las/.laz.
void TestPassageFiles()
{
    printf("eventsNNNN.tsv and passageNNNN.tsv: headers, rows on disk at once\n");
    std::string dir = MakeTempDir();
    FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile}, "dLidar");
    CHECK(storage.Open(), "open");
    std::string folder = storage.Location();
    std::unique_ptr<PassageLog> log = storage.OpenPassageLog();
    std::unique_ptr<EventLog> event_log = storage.OpenEventLog();
    CHECK(log != nullptr && event_log != nullptr, "logs");
    auto read = [](const std::string &path) {
        std::ifstream in(path, std::ios::binary);
        return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    };
    const std::string events = JoinPath(folder, PassageEventsName(1)), windows = JoinPath(folder, PassageWindowsName(1));
    CHECK(read(events) == FileEventLog::kHeader && read(windows) == FilePassageLog::kWindowsHeader, "headers only");

    PassageWindowRow row;
    row.reading.window = 7;
    row.reading.points = 1200;
    row.reading.in_range = 1100;
    row.reading.voxels = 300;
    row.reading.pieces = 120;
    row.reading.read = true;
    row.reading.l_min = 0.5;
    row.reading.l_mid = 40;
    row.reading.l_max = 79.5;
    row.reading.ratio = 0.5 / 79.5;
    row.reading.axis = {1, 0, 0};
    row.blind = true;
    row.ms = 12.3456;
    log->AppendWindow(row);
    PassageWindowRow dropped;
    dropped.reading.window = 8;
    dropped.reading.points = 900;
    dropped.dropped = true;
    dropped.blind = true;
    log->AppendWindow(dropped);
    PassageWindowRow unread;
    unread.reading.window = 9;
    unread.reading.points = 10;
    unread.reading.in_range = 10;
    unread.reading.voxels = 4;
    unread.ms = 0.25;
    log->AppendWindow(unread);
    PassageEvent start;
    start.t = 3;
    start.decided_t = 6;
    start.since = 3;
    start.axis = {0.98, 0.1, 0.05};
    start.reading = "l_min";
    start.value = 3.2;
    start.l_min = 3.2;
    start.ratio = 0.004;
    event_log->Append({WarningKind::LensDirty, "WARNING: lens\tdirty\r\nline 2"}, std::nullopt);
    event_log->Append({WarningKind::BlindPassage, PassageEventText(start), start}, 7.5);
    PassageEvent end = start;
    end.start = false;
    end.t = 10;
    end.decided_t = 10;
    end.duration = 7;
    end.note = "recording_end";
    event_log->Append({WarningKind::BlindPassageEnd, PassageEventText(end), end}, 10.0);
    event_log->Append({WarningKind::StorageFailed, "ERROR: writing the recording failed: disk"}, 12.25);

    // Before the log or the storage closes: already on disk.
    const std::string w = read(windows), e = read(events);
    CHECK(w == std::string(FilePassageLog::kWindowsHeader) +
                   "7\t7.000000\t1200\t1100\t300\t120\tread\t0.5\t40\t79.5\t0.00628930818\t1.000000000\t0.000000000\t0.000000000\t1\t12.346\n"
                   "8\t8.000000\t900\t\t\t\tdropped\t\t\t\t\t\t\t\t1\t\n"
                   "9\t9.000000\t10\t10\t4\t0\tunread\t\t\t\t\t\t\t\t0\t0.250\n",
          "windows:\n%s", w.c_str());
    CHECK(e == std::string(FileEventLog::kHeader) +
                   "lens_dirty\t\t\t\t\t\t\t\t\t\t\t\t\twarning\tWARNING: lens dirty  line 2\n"
                   "start\t3.000000\t6.000000\t3.000000\t0.980000000\t0.100000000\t0.050000000\tl_min\t3.2\t3.2\t0.004\t\t\twarning\t"
                   "WARNING: blind passage along (0.98, 0.10, 0.05) since 3.0 s\n"
                   "end\t10.000000\t10.000000\t3.000000\t0.980000000\t0.100000000\t0.050000000\tl_min\t3.2\t3.2\t0.004\t7.000000\trecording_end\t"
                   "warning\tblind passage ended after 7.0 s (recording_end)\n"
                   "storage_failed\t12.250000\t\t\t\t\t\t\t\t\t\t\t\terror\tERROR: writing the recording failed: disk\n",
          "events:\n%s", e.c_str());
    // The format 5 header is the format 6 one without the appended columns.
    CHECK(std::string(FileEventLog::kHeader).rfind(std::string(FileEventLog::kHeaderV5).substr(0, strlen(FileEventLog::kHeaderV5) - 1), 0) == 0,
          "format 6 header extends format 5");
    // A long text is cut on a UTF-8 boundary.
    std::string long_text(1023, 'a');
    long_text += "\xc3\xa9"; // é across byte 1024
    CHECK(FileEventLog::CleanText(long_text) == std::string(1023, 'a'), "cut before the split character");
    // Every row has the header's column count.
    auto columns = [](const std::string &text) {
        std::set<size_t> counts;
        std::istringstream in(text);
        std::string line;
        while (std::getline(in, line))
            counts.insert((size_t)std::count(line.begin(), line.end(), '\t') + 1);
        return counts;
    };
    CHECK(columns(w).size() == 1 && columns(e).size() == 1, "same column count in every row");
    log.reset();
    CHECK(storage.Close(), "close");
    // Warnings during the finalization still go in: the file outlives Close.
    event_log->Append({WarningKind::RecordingFailed, "ERROR: x"}, 13.0);
    CHECK(read(events) == e + "recording_failed\t13.000000\t\t\t\t\t\t\t\t\t\t\t\terror\tERROR: x\n", "row after close");
    event_log.reset();
    // The summary file, after the last warning: the same as timing + events read directly.
    storage.WriteSummary();
    ScanSummary from_file, direct = BuildScanSummary(JoinPath(folder, TimingName(1)), JoinPath(folder, PassageEventsName(1)));
    CHECK(ReadSummaryFile(JoinPath(folder, SummaryName(1)), from_file), "summary file reads");
    bool same = from_file.events_recorded == direct.events_recorded && from_file.events.size() == direct.events.size() &&
                direct.events.size() == 4 && !from_file.summary == !direct.summary;
    for (size_t i = 0; same && i < direct.events.size(); i++)
    {
        const ScanEvent &a = from_file.events[i], &b = direct.events[i];
        same = a.t == b.t && a.kind == b.kind && a.text == b.text && !a.passage == !b.passage && a.duration == b.duration &&
               a.note == b.note && (!a.passage || (a.passage->t == b.passage->t && a.passage->axis == b.passage->axis &&
                                                   a.passage->ratio == b.passage->ratio && a.passage->reading == b.passage->reading));
    }
    CHECK(same, "summary file == timing + events (%zu events)", direct.events.size());
    CHECK(read(windows) == w, "unchanged by the close");
    size_t data_files = 0;
    for (const auto &f : fs::directory_iterator(folder))
        data_files += f.path().extension() == ".csv" || f.path().extension() == ".laz" || f.path().extension() == ".las";
    CHECK(data_files == 2, "%zu csv/las/laz files", data_files);
    fs::remove_all(dir);
}

// Coordinates on 0.10 m cube edges and half-way between two 0.1 mm grid
// values, where a float or a different rounding lands in the other cube.
const std::vector<float> kGridEdges{1.2f,     -1.2f,      0.3f,     -0.3f,     0.00005f, -0.00005f, 0.00015f,
                                    -0.00015f, 12.34565f, -12.34565f, 19.99995f, 2.1f,     -7.7f,      0.0f};

PointRecord GridEdgePoint(size_t k)
{
    PointRecord p = Point(25000 + (int64_t)k);
    p.x = kGridEdges[k];
    p.y = kGridEdges[(k + 1) % kGridEdges.size()];
    p.z = kGridEdges[(k + 2) % kGridEdges.size()];
    return p;
}

// ReadLazPoints gives back what laz_encoder wrote: the coordinates to the
// LAZ scale (0.1 mm), the times exactly, in order; LazCoordinate predicts
// the read-back coordinate exactly (openspec blind-passage-warning).
void TestLazReader()
{
    printf("ReadLazPoints: a LAZ written by the encoder reads back\n");
    std::string dir = MakeTempDir();
    {
        std::ofstream bin(JoinPath(dir, PointsTempName(1)), std::ios::binary);
        WritePointsTempHeader(bin, kRecordingProfile.sensor_id);
        for (int64_t i = 0; i < 25000; i++)
        {
            PointRecord p = Point(i);
            bin.write(reinterpret_cast<const char *>(&p), sizeof p);
        }
        for (size_t k = 0; k < kGridEdges.size(); k++)
        {
            PointRecord p = GridEdgePoint(k);
            bin.write(reinterpret_cast<const char *>(&p), sizeof p);
        }
    }
    CHECK(RecoverInterruptedRecording(dir, false, {kRecordingProfile}), "LAZ written");
    int64_t i = 0;
    double worst = 0;
    bool times = true, exact = true;
    std::string error;
    bool ok = ReadLazPoints(JoinPath(dir, LazName(1)), [&](const LazPoint &q) {
        PointRecord p = i < 25000 ? Point(i) : GridEdgePoint((size_t)(i - 25000));
        i++;
        worst = std::max({worst, std::fabs(q.x - p.x), std::fabs(q.y - p.y), std::fabs(q.z - p.z)});
        times = times && q.t == p.time;
        // The blind-passage detector's live coordinates equal the LAZ's, bit for bit.
        exact = exact && q.x == LazCoordinate(p.x) && q.y == LazCoordinate(p.y) && q.z == LazCoordinate(p.z);
    }, error);
    const int64_t n = 25000 + (int64_t)kGridEdges.size();
    CHECK(ok && i == n, "read %lld points: %s", (long long)i, error.c_str());
    CHECK(worst <= 0.00005 + 1e-9 && times, "coordinates within half the scale (%g), times exact %d", worst, times);
    CHECK(exact, "LazCoordinate equals the coordinate read back from the LAZ");
    CHECK(!ReadLazPoints(JoinPath(dir, "missing.laz"), [](const LazPoint &) {}, error) && !error.empty(), "missing file: %s",
          error.c_str());
    fs::remove_all(dir);
}

void TestScanFolderStorage()
{
    printf("a storage with a station writes each recording into its own scan folder\n");
    std::string dir = MakeTempDir();
    FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile}, "dLidar");
    CHECK(storage.Location() == dir, "location before the first recording: %s", storage.Location().c_str());
    for (int nr = 1; nr <= 2; nr++)
    {
        RecordOnce(storage);
        std::string folder = JoinPath(dir, ScanFolderName("dLidar", nr));
        CHECK(storage.Location() == folder, "location %s", storage.Location().c_str());
        CHECK(fs::exists(JoinPath(folder, LazName(nr))) && fs::exists(JoinPath(folder, ImuCsvName(nr))) &&
                  fs::exists(JoinPath(folder, PacketLogName(nr))) && fs::exists(JoinPath(folder, PacketStateName(nr))),
              "files in %s", folder.c_str());
        CHECK(!fs::exists(JoinPath(folder, PointsTempName(nr))), "temp file left in %s", folder.c_str());
        size_t files = 0;
        for (const auto &e : fs::directory_iterator(folder))
            files += e.path().extension() == ".csv" || e.path().extension() == ".laz" || e.path().extension() == ".las";
        CHECK(files == 2, "%zu csv/las/laz files in %s", files, folder.c_str());
    }
    CHECK(fs::exists(JoinPath(dir, "dLidar-scan-0001")) && fs::exists(JoinPath(dir, "dLidar-scan-0002")), "two folders");
    size_t entries = (size_t)std::distance(fs::directory_iterator(dir), fs::directory_iterator());
    CHECK(entries == 2, "%zu entries in the output directory", entries);

    // A folder that already exists with the next number is skipped.
    fs::create_directory(JoinPath(dir, "Unit2-scan-0003"));
    FileRecordingStorage renamed(dir, kRecordingProfile, {kRecordingProfile}, "Unit2");
    RecordOnce(renamed);
    CHECK(renamed.Location() == JoinPath(dir, "Unit2-scan-0004"), "renamed station: %s", renamed.Location().c_str());
    fs::remove_all(dir);

    // No station: flat, as before.
    dir = MakeTempDir();
    FileRecordingStorage flat(dir, kRecordingProfile, {kRecordingProfile});
    RecordOnce(flat);
    CHECK(flat.Location() == dir && fs::exists(JoinPath(dir, LazName(1))) && fs::exists(JoinPath(dir, ImuCsvName(1))),
          "flat recording");
    fs::remove_all(dir);
}

// A leftover inside a scan folder is finished in place; one of an older build
// directly in the output directory still goes to recovered_<time>/.
void TestScanFolderRecovery()
{
    printf("leftovers inside scan folders are finished in place\n");
    for (bool move_aside : {true, false})
    {
        std::string dir = MakeTempDir();
        std::string folder = JoinPath(dir, "dLidar-scan-0003");
        fs::create_directory(folder);
        {
            std::ofstream bin(JoinPath(folder, PointsTempName(3)), std::ios::binary);
            WritePointsTempHeader(bin, kRecordingProfile.sensor_id);
            for (int64_t i = 0; i < 100; i++)
            {
                PointRecord p = Point(i);
                bin.write(reinterpret_cast<const char *>(&p), sizeof p);
            }
            std::string rows = kImuCsvHeader;
            for (int i = 0; i < 5; i++)
                AppendImuRow(rows, Imu(i));
            std::ofstream(JoinPath(folder, ImuCsvName(3)), std::ios::binary) << rows << "0.00100";
        }
        FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile}, "dLidar");
        CHECK(storage.RecoverLeftovers(move_aside), "recovery (move_aside %d)", move_aside);
        size_t rows = 0;
        std::string why;
        CHECK(fs::exists(JoinPath(folder, LazName(3))) && !fs::exists(JoinPath(folder, PointsTempName(3))), "finished in place");
        CHECK(CsvIsClean(JoinPath(folder, ImuCsvName(3)), &rows, &why) && rows == 5, "%s rows %zu", why.c_str(), rows);
        bool recovered_folder = false;
        for (const auto &e : fs::directory_iterator(dir))
            recovered_folder |= e.path().filename().string().rfind("recovered_", 0) == 0;
        CHECK(!recovered_folder, "a recovered_ folder was made");

        RecordOnce(storage);
        CHECK(storage.Location() == JoinPath(dir, "dLidar-scan-0004"), "next: %s", storage.Location().c_str());
        fs::remove_all(dir);
    }

    // An older build's leftover directly in the output directory.
    std::string dir = MakeTempDir();
    {
        std::ofstream bin(JoinPath(dir, PointsTempName(3)), std::ios::binary);
        WritePointsTempHeader(bin, kRecordingProfile.sensor_id);
        PointRecord p = Point(0);
        bin.write(reinterpret_cast<const char *>(&p), sizeof p);
    }
    FileRecordingStorage storage(dir, kRecordingProfile, {kRecordingProfile}, "dLidar");
    CHECK(storage.RecoverLeftovers(true), "flat recovery");
    std::string recovered;
    for (const auto &e : fs::directory_iterator(dir))
        if (e.path().filename().string().rfind("recovered_", 0) == 0)
            recovered = e.path().string();
    CHECK(!recovered.empty() && fs::exists(JoinPath(recovered, LazName(3))), "flat leftover into recovered_<time>/");
    CHECK(!fs::exists(JoinPath(dir, PointsTempName(3))), "flat temp file left");
    fs::remove_all(dir);
}
} // namespace

int main()
{
    TestEmptyPointCloud();
    TestRowFormatUnchanged();
    TestKilledMidWrite();
    TestCrashTruncatesCsv();
    TestSigintFinalizes();
    TestStoredBeforeTempDeleted();
    TestLeftoverTempConverted(1);
    TestLeftoverTempConverted(2);
    TestLeftoverTempConverted(3);
    TestLeftoverTempConverted(4);
    TestLeftoverTempConverted(5);
    TestLeftoverTempConverted(6);
    TestPassageFiles();
    TestLazReader();
    TestLeftoverOtherSensor();
    TestSessionNumbering();
    TestTimingFiles();
    TestPacketStateFile();
    TestRecordingInfo();
    TestNoDiagnostics();
    TestFreeSpace();
    TestScanFolderNames();
    TestOpenWithSession();
    TestScanFolderStorage();
    TestScanFolderRecovery();
    printf(g_failures ? "Data writer: %d checks FAILED\n" : "Data writer: all checks passed\n", g_failures);
    return g_failures ? 1 : 0;
}
