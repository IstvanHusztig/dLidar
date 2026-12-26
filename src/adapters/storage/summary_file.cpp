#include "adapters/storage/summary_file.h"

#include "adapters/storage/recording_files.h"
#include "adapters/storage/scan_summary_reader.h"
#include "domain/recording/recording_info.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <unistd.h>
#include <utility>
#include <vector>

namespace dlidar
{
    namespace
    {
        // ---- writing ----

        std::string Quote(const std::string &s)
        {
            std::string out = "\"";
            for (unsigned char c : s)
            {
                switch (c)
                {
                case '"': out += "\\\""; break;
                case '\\': out += "\\\\"; break;
                case '\n': out += "\\n"; break;
                case '\r': out += "\\r"; break;
                case '\t': out += "\\t"; break;
                default:
                    if (c < 0x20 || c == 0x7f)
                    {
                        char b[8];
                        snprintf(b, sizeof b, "\\u%04x", c);
                        out += b;
                    }
                    else
                        out += (char)c;
                }
            }
            return out + "\"";
        }

        // The shortest text that reads back to exactly `v`; null if not finite.
        std::string Number(double v)
        {
            if (!std::isfinite(v))
                return "null";
            char b[40];
            snprintf(b, sizeof b, "%.15g", v);
            if (strtod(b, nullptr) != v)
                snprintf(b, sizeof b, "%.17g", v);
            return b;
        }

        std::string EventJson(const ScanEvent &e)
        {
            std::string j = "{\"t\": " + (e.t ? Number(*e.t) : std::string("null"));
            j += ", \"level\": " + Quote(LevelName(Level(e.kind)));
            j += ", \"kind\": " + Quote(WarningKindName(e.kind));
            j += ", \"text\": " + Quote(e.text);
            if (e.passage)
            {
                const PassageEvent &p = *e.passage;
                j += ", \"passage\": {\"t\": " + Number(p.t) + ", \"decided_t\": " + Number(p.decided_t) +
                     ", \"since\": " + Number(p.since) + ", \"axis\": [" + Number(p.axis[0]) + ", " + Number(p.axis[1]) + ", " +
                     Number(p.axis[2]) + "], \"reading\": " + Quote(p.reading) + ", \"value\": " + Number(p.value) +
                     ", \"l_min\": " + Number(p.l_min) + ", \"ratio\": " + Number(p.ratio) +
                     ", \"duration\": " + (e.duration ? Number(*e.duration) : std::string("null"));
                if (!e.note.empty())
                    j += ", \"note\": " + Quote(e.note);
                j += "}";
            }
            return j + "}";
        }

        std::string SummaryJson(const ScanSummary &s)
        {
            std::string j = "{\n  \"recording_format_version\": " + std::to_string(kRecordingFormatVersion) + ",\n  \"summary\": ";
            if (s.summary)
                j += "{\"imu_mode\": " + Quote(s.summary->imu_mode) + ", \"decision\": " + Quote(s.summary->decision) +
                     ", \"imu_in\": " + std::to_string(s.summary->imu_in) + ", \"imu_out\": " + std::to_string(s.summary->imu_out) +
                     ", \"lost_samples\": " + std::to_string(s.summary->lost_samples) + "}";
            else
                j += "null";
            j += std::string(",\n  \"events_recorded\": ") + (s.events_recorded ? "true" : "false") + ",\n  \"events\": [";
            for (size_t i = 0; i < s.events.size(); i++)
                j += std::string(i ? ",\n" : "\n") + "    " + EventJson(s.events[i]);
            j += s.events.empty() ? "]\n}\n" : "\n  ]\n}\n";
            return j;
        }

        // ---- reading: a small JSON reader, bounded in depth ----

        struct Value
        {
            enum Type { Null, Bool, Num, Str, Arr, Obj } type = Null;
            bool b = false;
            double num = 0;
            std::string str;
            std::vector<Value> arr;
            std::vector<std::pair<std::string, Value>> obj;

            const Value *Get(const char *key) const
            {
                for (const auto &kv : obj)
                    if (kv.first == key)
                        return &kv.second;
                return nullptr;
            }
        };

        class Reader
        {
        public:
            explicit Reader(const std::string &text) : s_(text) {}

            bool Parse(Value &v)
            {
                if (!ParseValue(v, 0))
                    return false;
                Skip();
                return i_ == s_.size();
            }

        private:
            const std::string &s_;
            size_t i_ = 0;
            static const int kMaxDepth = 16;

            void Skip()
            {
                while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\n' || s_[i_] == '\r' || s_[i_] == '\t'))
                    i_++;
            }

            bool Literal(const char *word)
            {
                size_t n = strlen(word);
                if (s_.compare(i_, n, word) != 0)
                    return false;
                i_ += n;
                return true;
            }

            static void AppendUtf8(std::string &out, uint32_t cp)
            {
                if (cp < 0x80)
                    out += (char)cp;
                else if (cp < 0x800)
                    out += (char)(0xc0 | (cp >> 6)), out += (char)(0x80 | (cp & 0x3f));
                else if (cp < 0x10000)
                    out += (char)(0xe0 | (cp >> 12)), out += (char)(0x80 | ((cp >> 6) & 0x3f)), out += (char)(0x80 | (cp & 0x3f));
                else
                    out += (char)(0xf0 | (cp >> 18)), out += (char)(0x80 | ((cp >> 12) & 0x3f)),
                        out += (char)(0x80 | ((cp >> 6) & 0x3f)), out += (char)(0x80 | (cp & 0x3f));
            }

            bool Hex4(uint32_t &cp)
            {
                if (i_ + 4 > s_.size())
                    return false;
                cp = 0;
                for (int k = 0; k < 4; k++)
                {
                    char c = s_[i_++];
                    cp <<= 4;
                    if (c >= '0' && c <= '9')
                        cp |= (uint32_t)(c - '0');
                    else if (c >= 'a' && c <= 'f')
                        cp |= (uint32_t)(c - 'a' + 10);
                    else if (c >= 'A' && c <= 'F')
                        cp |= (uint32_t)(c - 'A' + 10);
                    else
                        return false;
                }
                return true;
            }

            bool ParseString(std::string &out)
            {
                if (i_ >= s_.size() || s_[i_] != '"')
                    return false;
                i_++;
                while (i_ < s_.size())
                {
                    char c = s_[i_++];
                    if (c == '"')
                        return true;
                    if (c != '\\')
                    {
                        out += c;
                        continue;
                    }
                    if (i_ >= s_.size())
                        return false;
                    char e = s_[i_++];
                    switch (e)
                    {
                    case '"': out += '"'; break;
                    case '\\': out += '\\'; break;
                    case '/': out += '/'; break;
                    case 'b': out += '\b'; break;
                    case 'f': out += '\f'; break;
                    case 'n': out += '\n'; break;
                    case 'r': out += '\r'; break;
                    case 't': out += '\t'; break;
                    case 'u':
                    {
                        uint32_t cp = 0;
                        if (!Hex4(cp))
                            return false;
                        if (cp >= 0xd800 && cp <= 0xdbff)
                        {
                            uint32_t lo = 0;
                            if (!Literal("\\u") || !Hex4(lo) || lo < 0xdc00 || lo > 0xdfff)
                                return false;
                            cp = 0x10000 + ((cp - 0xd800) << 10) + (lo - 0xdc00);
                        }
                        else if (cp >= 0xdc00 && cp <= 0xdfff)
                            return false;
                        AppendUtf8(out, cp);
                        break;
                    }
                    default:
                        return false;
                    }
                }
                return false;
            }

            bool ParseValue(Value &v, int depth)
            {
                if (depth > kMaxDepth)
                    return false;
                Skip();
                if (i_ >= s_.size())
                    return false;
                char c = s_[i_];
                if (c == '"')
                {
                    v.type = Value::Str;
                    return ParseString(v.str);
                }
                if (c == '{')
                {
                    v.type = Value::Obj;
                    i_++;
                    Skip();
                    if (i_ < s_.size() && s_[i_] == '}')
                        return ++i_, true;
                    while (true)
                    {
                        Skip();
                        std::pair<std::string, Value> kv;
                        if (!ParseString(kv.first))
                            return false;
                        Skip();
                        if (i_ >= s_.size() || s_[i_++] != ':')
                            return false;
                        if (!ParseValue(kv.second, depth + 1))
                            return false;
                        v.obj.push_back(std::move(kv));
                        Skip();
                        if (i_ >= s_.size())
                            return false;
                        if (s_[i_] == ',')
                        {
                            i_++;
                            continue;
                        }
                        return s_[i_++] == '}';
                    }
                }
                if (c == '[')
                {
                    v.type = Value::Arr;
                    i_++;
                    Skip();
                    if (i_ < s_.size() && s_[i_] == ']')
                        return ++i_, true;
                    while (true)
                    {
                        Value item;
                        if (!ParseValue(item, depth + 1))
                            return false;
                        v.arr.push_back(std::move(item));
                        Skip();
                        if (i_ >= s_.size())
                            return false;
                        if (s_[i_] == ',')
                        {
                            i_++;
                            continue;
                        }
                        return s_[i_++] == ']';
                    }
                }
                if (Literal("null"))
                    return v.type = Value::Null, true;
                if (Literal("true"))
                    return v.type = Value::Bool, v.b = true, true;
                if (Literal("false"))
                    return v.type = Value::Bool, v.b = false, true;
                // A number.
                const char *start = s_.c_str() + i_;
                if (!(c == '-' || (c >= '0' && c <= '9')))
                    return false;
                char *end = nullptr;
                v.type = Value::Num;
                v.num = strtod(start, &end);
                if (end == start)
                    return false;
                i_ += (size_t)(end - start);
                return true;
            }
        };

        bool GetNum(const Value &o, const char *key, double &out)
        {
            const Value *v = o.Get(key);
            if (!v || v->type != Value::Num)
                return false;
            out = v->num;
            return true;
        }

        bool GetCount(const Value &o, const char *key, uint64_t &out)
        {
            double d = 0;
            if (!GetNum(o, key, d) || d < 0)
                return false;
            out = (uint64_t)d;
            return true;
        }

        bool GetStr(const Value &o, const char *key, std::string &out)
        {
            const Value *v = o.Get(key);
            if (!v || v->type != Value::Str)
                return false;
            out = v->str;
            return true;
        }

        std::optional<double> OptNum(const Value &o, const char *key)
        {
            double d = 0;
            if (GetNum(o, key, d))
                return d;
            return std::nullopt;
        }
    }

    ScanSummary BuildScanSummary(const std::string &timing_path, const std::string &events_path)
    {
        ScanSummary s;
        s.summary = ReadTimingSummary(timing_path);
        if (!ReadScanEvents(events_path, s.events, s.events_recorded))
            s.events.clear();
        return s;
    }

    bool WriteSummaryFile(const std::string &path, const ScanSummary &summary, std::string &error)
    {
        const std::string text = SummaryJson(summary), part = path + ".tmp";
        int fd = open(part.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (fd < 0)
            return error = "cannot create " + part + ": " + strerror(errno), false;
        size_t done = 0;
        while (done < text.size())
        {
            ssize_t w = write(fd, text.data() + done, text.size() - done);
            if (w < 0 && errno == EINTR)
                continue;
            if (w <= 0)
            {
                error = "cannot write " + part + ": " + strerror(errno);
                close(fd);
                unlink(part.c_str());
                return false;
            }
            done += (size_t)w;
        }
        bool ok = fsync(fd) == 0;
        ok = close(fd) == 0 && ok;
        if (!ok || rename(part.c_str(), path.c_str()) != 0)
        {
            error = "cannot finish " + path + ": " + strerror(errno);
            unlink(part.c_str());
            return false;
        }
        return true;
    }

    bool ReadSummaryFile(const std::string &path, ScanSummary &out)
    {
        std::ifstream in(path, std::ios::binary);
        if (!in.is_open())
            return false;
        std::ostringstream buf;
        buf << in.rdbuf();
        const std::string text = buf.str();
        Value root;
        if (!Reader(text).Parse(root) || root.type != Value::Obj)
            return false;
        ScanSummary s;
        const Value *recorded = root.Get("events_recorded"), *events = root.Get("events"), *summary = root.Get("summary");
        if (!recorded || recorded->type != Value::Bool || !events || events->type != Value::Arr || !summary)
            return false;
        s.events_recorded = recorded->b;
        if (summary->type == Value::Obj)
        {
            ScanRecordingSummary r;
            if (!GetStr(*summary, "imu_mode", r.imu_mode) || !GetStr(*summary, "decision", r.decision) ||
                !GetCount(*summary, "imu_in", r.imu_in) || !GetCount(*summary, "imu_out", r.imu_out) ||
                !GetCount(*summary, "lost_samples", r.lost_samples))
                return false;
            s.summary = r;
        }
        else if (summary->type != Value::Null)
            return false;
        for (const Value &e : events->arr)
        {
            std::string kind;
            if (e.type != Value::Obj || !GetStr(e, "kind", kind))
                return false;
            std::optional<WarningKind> k = WarningKindFromName(kind);
            if (!k)
                continue; // a kind a later build added
            ScanEvent ev;
            ev.kind = *k;
            ev.t = OptNum(e, "t");
            if (!GetStr(e, "text", ev.text))
                return false;
            if (const Value *p = e.Get("passage"))
            {
                if (p->type != Value::Obj)
                    return false;
                PassageEvent pe;
                const Value *axis = p->Get("axis");
                if (!GetNum(*p, "t", pe.t) || !GetNum(*p, "decided_t", pe.decided_t) || !GetNum(*p, "since", pe.since) ||
                    !GetStr(*p, "reading", pe.reading) || !GetNum(*p, "value", pe.value) || !GetNum(*p, "l_min", pe.l_min) ||
                    !GetNum(*p, "ratio", pe.ratio) || !axis || axis->type != Value::Arr || axis->arr.size() != 3)
                    return false;
                for (int i = 0; i < 3; i++)
                {
                    if (axis->arr[i].type != Value::Num)
                        return false;
                    pe.axis[i] = axis->arr[i].num;
                }
                ev.duration = OptNum(*p, "duration");
                GetStr(*p, "note", ev.note);
                ev.passage = pe;
            }
            s.events.push_back(std::move(ev));
        }
        out = std::move(s);
        return true;
    }

    bool WriteRecordingSummary(const std::string &dir, int index)
    {
        std::string error;
        const ScanSummary summary =
            BuildScanSummary(JoinPath(dir, TimingName(index)), JoinPath(dir, PassageEventsName(index)));
        if (WriteSummaryFile(JoinPath(dir, SummaryName(index)), summary, error))
            return true;
        std::cerr << "WARNING: " << error << "; the scan has no summary file." << std::endl;
        return false;
    }
}
