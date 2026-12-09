#pragma once

// RecordingStorage fake: keeps every chunk in memory.
#include "application/ports/recording_storage.h"

#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace dlidar::test
{
    class MemoryStorage : public RecordingStorage
    {
    public:
        bool fail_open = false;
        int throw_at_append = -1; // Append number that throws (0 = the first)
        int room_for = -1;        // HasRoom false once this many chunks were appended (-1: always room)
        int append_delay_ms = 0;  // a slow disk
        std::string open_location; // Location() after a successful Open (empty: unchanged), like a scan folder
        bool throw_passage_log = false; // OpenPassageLog throws (the detector's setup fails)
        bool throw_event_log = false;   // OpenEventLog throws
        bool throw_event_append = false; // EventLog::Append throws

        bool Open() override
        {
            std::lock_guard<std::mutex> lock(mutex_);
            opens++;
            if (fail_open)
                return false;
            if (!open_location.empty())
                location_ = open_location;
            return true;
        }
        void Append(const SensorChunk &chunk) override
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (appends++ == throw_at_append)
                throw std::runtime_error("disk broke");
            chunks.push_back(chunk);
            if (append_delay_ms)
                std::this_thread::sleep_for(std::chrono::milliseconds(append_delay_ms));
        }
        bool HasRoom(std::string &why) override
        {
            std::lock_guard<std::mutex> lock(mutex_);
            room_checks++;
            if (room_for < 0 || appends < room_for)
                return true;
            why = "the memory is full";
            return false;
        }
        bool Close() override
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closes++;
            return true;
        }
        bool RecoverLeftovers(bool) override { return true; }
        std::string Location() const override { return location_; }
        std::unique_ptr<PassageLog> OpenPassageLog() override
        {
            if (throw_passage_log)
                throw std::runtime_error("no passage files");
            return std::make_unique<Log>(*this);
        }
        std::unique_ptr<EventLog> OpenEventLog() override
        {
            if (throw_event_log)
                throw std::runtime_error("no events file");
            std::lock_guard<std::mutex> lock(mutex_);
            event_logs++;
            events_open_ = true;
            return std::make_unique<Events>(*this);
        }

        // The events file's rows, in order (any thread).
        struct EventRow
        {
            DeviceWarning warning;
            std::optional<double> t;
        };
        std::vector<EventRow> EventRows() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return event_rows_;
        }
        int event_logs = 0; // event logs opened
        void WriteSummary() override
        {
            std::lock_guard<std::mutex> lock(mutex_);
            summaries++;
            rows_at_summary = event_rows_.size();
            log_open_at_summary = events_open_;
        }
        int summaries = 0;           // WriteSummary calls
        size_t rows_at_summary = 0;  // event rows when it was called
        bool log_open_at_summary = false;

        // The blind-passage log's rows, in order (any thread).
        std::vector<PassageWindowRow> Windows() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return windows_;
        }
        // The blind-passage starts and ends among the event rows.
        std::vector<PassageEvent> PassageEvents() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            std::vector<PassageEvent> out;
            for (const EventRow &r : event_rows_)
                if (r.warning.passage)
                    out.push_back(*r.warning.passage);
            return out;
        }

        // Read after the recording finished.
        int opens = 0, closes = 0, appends = 0, room_checks = 0;
        std::vector<SensorChunk> chunks;

    private:
        struct Log : PassageLog
        {
            explicit Log(MemoryStorage &s) : s(s) {}
            MemoryStorage &s;
            void AppendWindow(const PassageWindowRow &row) override
            {
                std::lock_guard<std::mutex> lock(s.mutex_);
                s.windows_.push_back(row);
            }
        };
        struct Events : EventLog
        {
            explicit Events(MemoryStorage &s) : s(s) {}
            ~Events() override
            {
                std::lock_guard<std::mutex> lock(s.mutex_);
                s.events_open_ = false;
            }
            MemoryStorage &s;
            void Append(const DeviceWarning &w, std::optional<double> t) override
            {
                if (s.throw_event_append)
                    throw std::runtime_error("events file broke");
                std::lock_guard<std::mutex> lock(s.mutex_);
                s.event_rows_.push_back({w, t});
            }
        };

        mutable std::mutex mutex_;
        std::string location_ = "memory";
        std::vector<PassageWindowRow> windows_;
        std::vector<EventRow> event_rows_;
        bool events_open_ = false;
    };
}
