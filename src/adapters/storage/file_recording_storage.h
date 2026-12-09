#pragma once

#include "adapters/storage/file_event_log.h"
#include "adapters/storage/passage_log_file.h"
#include "adapters/storage/summary_file.h"
#include "adapters/storage/recording_writer.h"
#include "adapters/storage/recovery.h"
#include "application/ports/recording_storage.h"
#include "application/ports/storage_space.h"

#include <functional>
#include <memory>
#include <string>
#include <sys/statvfs.h>
#include <utility>

namespace dlidar
{
    // RecordingStorage as numbered files in one directory (CSV, LAZ, JSON,
    // packet log, packet state). `profile` describes the sensor that records
    // (its packetstate header: none means no packetstate files); `profiles`
    // lists every known sensor, so leftovers of any of them are finished as
    // the sensor that recorded them (it must contain `profile`).
    //
    // With a `station` name (the device) every recording goes into its own
    // new folder <station>-scan-<nr> inside `dir`, its files numbered <nr>
    // (docs/recording-format.md). Without one (replay tools, tests) the files
    // go directly into `dir`.
    class FileRecordingStorage : public RecordingStorage, public StorageSpace
    {
    public:
        FileRecordingStorage(std::string dir, const RecordingProfile &profile, std::vector<RecordingProfile> profiles,
                             std::string station = {})
            : dir_(std::move(dir)), profile_(profile), profiles_(std::move(profiles)), station_(std::move(station)),
              location_(dir_) {}

        // Finishing a recording needs about half its points temp file again
        // (the LAZ was 0.38x in a 300 s Mid-360S replay), plus this margin; a
        // recording is not started with less than the margin free.
        static const uint64_t kMarginBytes = 500ull * 1024 * 1024;

        // Free bytes on the disk of `dir` (replaceable for tests).
        std::function<uint64_t(const std::string &dir)> free_bytes = [](const std::string &dir) -> uint64_t {
            struct statvfs st;
            if (statvfs(dir.c_str(), &st) != 0)
                return UINT64_MAX; // unknown: do not stop a recording for it
            return (uint64_t)st.f_bavail * st.f_frsize;
        };

        std::optional<uint64_t> FreeBytes() const override
        {
            uint64_t free = free_bytes(dir_);
            if (free == UINT64_MAX)
                return std::nullopt;
            return free;
        }

        bool Open() override
        {
            summary_dir_.clear();
            if (!OpenFiles())
                return false;
            summary_dir_ = writer_->Directory();
            summary_index_ = writer_->SessionIndex();
            return true;
        }
        void Append(const SensorChunk &chunk) override { writer_->AppendChunk(chunk); }
        std::unique_ptr<PassageLog> OpenPassageLog() override
        {
            if (!writer_)
                return nullptr;
            return std::make_unique<FilePassageLog>(writer_->Directory(), writer_->SessionIndex());
        }
        std::unique_ptr<EventLog> OpenEventLog() override
        {
            if (!writer_)
                return nullptr;
            return std::make_unique<FileEventLog>(writer_->Directory(), writer_->SessionIndex());
        }
        bool HasRoom(std::string &why) override
        {
            uint64_t need = writer_->PointsTempBytes() / 2 + kMarginBytes, free = free_bytes(dir_);
            if (free >= need)
                return true;
            why = "the disk is nearly full (" + std::to_string(free / (1024 * 1024)) + " MB free, " +
                  std::to_string(need / (1024 * 1024)) + " MB needed to save the recording)";
            return false;
        }
        void WriteSummary() override
        {
            if (!summary_dir_.empty())
                WriteRecordingSummary(summary_dir_, summary_index_);
        }
        bool Close() override
        {
            bool ok = writer_->CloseAndPackageLAZ();
            writer_.reset();
            return ok;
        }
        // Older builds' leftovers directly in `dir` first (moved aside or in
        // place), then those inside scan folders (always in place).
        bool RecoverLeftovers(bool move_aside) override
        {
            bool flat = RecoverInterruptedRecording(dir_, move_aside, profiles_);
            return RecoverScanFolders(dir_, profiles_) && flat;
        }
        // The output directory until the first recording, then the folder of
        // the current or last one.
        std::string Location() const override { return location_; }

    private:
        // Open's work: the free-space check, the scan folder, the writer.
        bool OpenFiles()
        {
            uint64_t free = free_bytes(dir_);
            if (free < kMarginBytes)
            {
                std::cerr << "Error: only " << free / (1024 * 1024) << " MB free in " << dir_ << "; a recording needs at least "
                          << kMarginBytes / (1024 * 1024) << " MB." << std::endl;
                return false;
            }
            writer_ = std::make_unique<ContinuousDataWriter>(profile_, profiles_);
            if (station_.empty())
                return writer_->Open(dir_);

            // A new scan folder; a folder that appeared in between (EEXIST)
            // moves on to the next number.
            int nr = NextScanNumber(dir_);
            for (int attempt = 0;; attempt++, nr++)
            {
                std::string folder = JoinPath(dir_, ScanFolderName(station_, nr));
                if (mkdir(folder.c_str(), 0755) == 0)
                {
                    location_ = folder;
                    return writer_->Open(folder, nr);
                }
                if (errno != EEXIST || attempt >= 9)
                {
                    std::cerr << "Error: cannot create " << folder << ": " << strerror(errno) << std::endl;
                    return false;
                }
            }
        }
        std::string dir_;
        RecordingProfile profile_;
        std::vector<RecordingProfile> profiles_;
        std::string station_;
        std::string location_;
        std::unique_ptr<ContinuousDataWriter> writer_;
        std::string summary_dir_; // the open or last opened recording, for WriteSummary
        int summary_index_ = 0;
    };
}
