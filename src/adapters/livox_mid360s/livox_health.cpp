#include "adapters/livox_mid360s/livox_health.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dlidar::livox
{
    namespace
    {
        // ---- The SDK's status JSON: a small walker over one object. Only the
        // top-level keys are looked at; nested objects, strings and other
        // values are skipped. Not a general JSON parser (nlohmann/json stays
        // protocol_codec.cpp's only user).
        class Walker
        {
        public:
            explicit Walker(const char *p) : p_(p) {}

            bool Object(LivoxStatus &out, bool &any)
            {
                Space();
                if (*p_ != '{')
                    return false;
                p_++;
                Space();
                if (*p_ == '}')
                {
                    p_++;
                    return End();
                }
                while (true)
                {
                    std::string key;
                    Space();
                    if (!String(&key))
                        return false;
                    Space();
                    if (*p_ != ':')
                        return false;
                    p_++;
                    Space();
                    bool ok;
                    if (key == "cur_work_state")
                        ok = Unsigned(out.work_state, 0xffffffffULL);
                    else if (key == "core_temp")
                        ok = Signed(out.core_temp_centi);
                    else if (key == "lidar_diag_status")
                        ok = Unsigned(out.diag_status, 0xffffffffULL);
                    else if (key == "hms_code")
                        ok = Codes(out.hms);
                    else
                        ok = Skip(1);
                    if (!ok)
                        return false;
                    any = any || key == "cur_work_state" || key == "core_temp" || key == "lidar_diag_status" ||
                          key == "hms_code";
                    Space();
                    if (*p_ == ',')
                    {
                        p_++;
                        continue;
                    }
                    if (*p_ != '}')
                        return false;
                    p_++;
                    return End();
                }
            }

        private:
            const char *p_;

            void Space()
            {
                while (*p_ == ' ' || *p_ == '\t' || *p_ == '\n' || *p_ == '\r')
                    p_++;
            }
            bool End()
            {
                Space();
                return *p_ == 0;
            }

            bool String(std::string *out)
            {
                if (*p_ != '"')
                    return false;
                p_++;
                while (*p_ && *p_ != '"')
                {
                    if (*p_ == '\\')
                    {
                        p_++;
                        if (!*p_)
                            return false;
                    }
                    if (out)
                        out->push_back(*p_);
                    p_++;
                }
                if (*p_ != '"')
                    return false;
                p_++;
                return true;
            }

            // An integer, ended by a delimiter (no fraction or exponent).
            bool Integer(long long &v)
            {
                const char *start = p_;
                if (*p_ == '-')
                    p_++;
                if (*p_ < '0' || *p_ > '9')
                    return false;
                errno = 0;
                char *end = nullptr;
                v = strtoll(start, &end, 10);
                if (errno || end == start)
                    return false;
                p_ = end;
                return *p_ == ',' || *p_ == '}' || *p_ == ']' || *p_ == ' ' || *p_ == '\n' || *p_ == '\r' || *p_ == '\t';
            }
            template <typename T> bool Unsigned(std::optional<T> &out, unsigned long long max)
            {
                long long v;
                if (!Integer(v) || v < 0 || (unsigned long long)v > max)
                    return false;
                out = (T)v;
                return true;
            }
            bool Signed(std::optional<int32_t> &out)
            {
                long long v;
                if (!Integer(v) || v < INT32_MIN || v > INT32_MAX)
                    return false;
                out = (int32_t)v;
                return true;
            }
            bool Codes(std::optional<std::array<uint32_t, 8>> &out)
            {
                if (*p_ != '[')
                    return false;
                p_++;
                std::array<uint32_t, 8> codes{};
                for (size_t i = 0; i < codes.size(); i++)
                {
                    Space();
                    std::optional<uint32_t> c;
                    if (!Unsigned(c, 0xffffffffULL))
                        return false;
                    codes[i] = *c;
                    Space();
                    if (*p_ != (i + 1 < codes.size() ? ',' : ']'))
                        return false;
                    p_++;
                }
                out = codes;
                return true;
            }

            // Any value, nested at most 16 deep.
            bool Skip(int depth)
            {
                if (depth > 16)
                    return false;
                Space();
                if (*p_ == '"')
                    return String(nullptr);
                if (*p_ == '{' || *p_ == '[')
                {
                    char close = *p_ == '{' ? '}' : ']';
                    bool object = *p_ == '{';
                    p_++;
                    Space();
                    if (*p_ == close)
                    {
                        p_++;
                        return true;
                    }
                    while (true)
                    {
                        Space();
                        if (object)
                        {
                            if (!String(nullptr))
                                return false;
                            Space();
                            if (*p_ != ':')
                                return false;
                            p_++;
                        }
                        if (!Skip(depth + 1))
                            return false;
                        Space();
                        if (*p_ == ',')
                        {
                            p_++;
                            continue;
                        }
                        if (*p_ != close)
                            return false;
                        p_++;
                        return true;
                    }
                }
                // number, true, false, null
                const char *start = p_;
                while (*p_ && (isalnum((unsigned char)*p_) || *p_ == '-' || *p_ == '+' || *p_ == '.'))
                    p_++;
                return p_ != start;
            }
        };

        // ---- Livox's Mid-360 HMS table.
        // Source: https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/hms_code_mid360.html
        // (fetched 2026-12-09; meanings and remedies shortened). A code is
        // ID << 16 | level (byte 0: 1 info, 2 warning, 3 error, 4 fatal).
        struct HmsEntry
        {
            uint16_t first, last;
            uint8_t level; // the table's level for this row; 0: any
            const char *meaning;
            const char *remedy;
        };

        const HmsEntry kHmsTable[] = {
            {0x0102, 0x0102, 2, "environment temperature slightly high", "check the environment temperature and heat dissipation"},
            {0x0103, 0x0103, 2, "environment temperature relatively high", "check the environment temperature and heat dissipation"},
            {0x0104, 0x0104, 2, "window dirty, point cloud less reliable", "clean the window"},
            {0x0105, 0x0105, 2, "error during a firmware upgrade", "restart the upgrade"},
            {0x0111, 0x0112, 4, "internal temperature abnormal", "check the environment temperature and heat dissipation"},
            {0x0113, 0x0113, 4, "IMU stopped working", "restart the device"},
            {0x0114, 0x0114, 3, "environment temperature high", "check the environment temperature and heat dissipation"},
            {0x0115, 0x0115, 4, "environment temperature beyond the limit, the device stopped",
             "check the environment temperature and heat dissipation"},
            // dLidar adds "(battery, cable)": seen on 2026-12-09 with a nearly empty battery.
            {0x0116, 0x0116, 4, "abnormal external voltage", "check the external voltage (battery, cable)"},
            {0x0117, 0x0117, 4, "abnormal lidar parameters", "restart the device"},
            {0x0118, 0x0118, 4, "internal components damaged", "contact Livox maintenance"},
            {0x0201, 0x0201, 2, "scan module heating up", "wait for the scan module to warm up"},
            {0x0210, 0x0219, 3, "scan module abnormal, trying to recover",
             "wait; if it lasts too long, restart the device"},
            {0x0210, 0x0219, 4, "scan module abnormal", "restart the device"},
            {0x021C, 0x021C, 2, "scan module code disk dirty, rotation speed abnormal",
             "restart; if it does not recover, send it for inspection"},
            {0x0304, 0x0304, 2, "TIA DC abnormal, ranging abnormal", "restart the device"},
            {0x0401, 0x0401, 2, "communication link was down, now recovered", "check the communication link"},
            {0x0402, 0x0402, 2, "PTP time sync stopped or time gap too big", "check the PTP time source"},
            {0x0403, 0x0403, 2, "PTP version 1588-v2.1 not supported", "use 1588-v2.0"},
            {0x0404, 0x0404, 2, "PPS time sync abnormal", "check the PPS and GPS signals"},
            {0x0405, 0x0405, 2, "time sync exception", "check the time sync source"},
            {0x0406, 0x0406, 2, "time sync accuracy low", "check the time source"},
            {0x0407, 0x0407, 2, "PPS sync failed: GPS signal lost", "check the GPS signal"},
            {0x0408, 0x0408, 2, "PPS sync failed: PPS signal lost", "check the PPS signal"},
            {0x0409, 0x0409, 2, "GPS signal abnormal", "check the GPS time source"},
            {0x040A, 0x040A, 2, "PTP and gPTP signals both present", "use PTP or gPTP alone"},
        };

        const char *LevelName(int level)
        {
            switch (level)
            {
            case 1: return "info";
            case 2: return "warning";
            case 3: return "error";
            case 4: return "fatal";
            }
            return nullptr;
        }

        const uint32_t kStateError = 0x04;

        std::vector<uint32_t> NonZero(const LivoxStatus &s)
        {
            std::vector<uint32_t> codes;
            if (s.hms)
                for (uint32_t c : *s.hms)
                    if (c)
                        codes.push_back(c);
            std::sort(codes.begin(), codes.end());
            codes.erase(std::unique(codes.begin(), codes.end()), codes.end());
            return codes;
        }

        bool Fault(const LivoxStatus &s) { return HighestLevel(s) >= 3; }

        // A warning code worth telling the user (sensor_warning). 0x0401 "link
        // was down, now recovered" is journal-only: the Mid-360S keeps it from
        // every power-up.
        bool Notifiable(uint32_t code) { return (code & 0xff) == 2 && (code >> 16) != 0x0401; }
    }

    bool ParseStatusJson(const char *json, LivoxStatus &out)
    {
        if (!json)
            return false;
        LivoxStatus s;
        bool any = false;
        if (!Walker(json).Object(s, any) || !any)
            return false;
        out = s;
        return true;
    }

    bool ParseInternalInfo(const uint8_t *data, size_t size, uint16_t param_num, LivoxStatus &out)
    {
        if (!data)
            return false;
        LivoxStatus s;
        bool any = false;
        size_t off = 0;
        auto u16 = [&](size_t o) { return (uint32_t)data[o] | (uint32_t)data[o + 1] << 8; };
        auto u32 = [&](size_t o) { return u16(o) | u16(o + 2) << 16; };
        for (uint16_t i = 0; i < param_num; i++)
        {
            if (off + 4 > size)
                return false;
            uint32_t key = u16(off), len = u16(off + 2);
            off += 4;
            if (off + len > size)
                return false;
            if (key == 0x8006 && len >= 1)
            {
                s.work_state = data[off];
                any = true;
            }
            else if (key == 0x8007 && len >= 4)
            {
                s.core_temp_centi = (int32_t)u32(off);
                any = true;
            }
            else if (key == 0x800E && len >= 2)
            {
                s.diag_status = u16(off);
                any = true;
            }
            else if (key == 0x8011 && len >= 32)
            {
                std::array<uint32_t, 8> codes{};
                for (size_t k = 0; k < codes.size(); k++)
                    codes[k] = u32(off + 4 * k);
                s.hms = codes;
                any = true;
            }
            off += len;
        }
        if (!any)
            return false;
        out = s;
        return true;
    }

    std::string WorkStateName(uint32_t state)
    {
        // Mid-360 protocol, "LiDAR Working Status" (the SDK's enum names are HAP's).
        switch (state)
        {
        case 0x01: return "sampling";
        case 0x02: return "idle";
        case 0x04: return "error";
        case 0x05: return "self-check";
        case 0x06: return "motor start-up";
        case 0x08: return "upgrade";
        case 0x09: return "ready";
        }
        return "state " + std::to_string(state);
    }

    std::string DescribeCode(uint32_t code)
    {
        uint16_t id = (uint16_t)(code >> 16);
        int level = (int)(code & 0xff);
        char head[48];
        const char *name = LevelName(level);
        if (name)
            snprintf(head, sizeof head, "%s 0x%04x", name, id);
        else
            snprintf(head, sizeof head, "level %d 0x%04x", level, id);
        const HmsEntry *match = nullptr;
        for (const HmsEntry &e : kHmsTable)
            if (id >= e.first && id <= e.last && (!match || e.level == level))
                match = &e; // the row of this level, else any row of this ID
        if (!match)
            return std::string(head) + " (not in Livox's table)";
        return std::string(head) + " " + match->meaning + ": " + match->remedy;
    }

    int HighestLevel(const LivoxStatus &status)
    {
        int level = status.work_state && *status.work_state == kStateError ? 3 : 0;
        for (uint32_t c : NonZero(status))
            level = std::max(level, std::min((int)(c & 0xff), 4));
        return level;
    }

    std::string DescribeStatus(const LivoxStatus &status)
    {
        std::string text = "Mid-360S state " + (status.work_state ? WorkStateName(*status.work_state) : std::string("unknown"));
        if (status.core_temp_centi)
        {
            char t[32];
            snprintf(t, sizeof t, ", core %.2f C", *status.core_temp_centi / 100.0);
            text += t;
        }
        if (status.diag_status && *status.diag_status)
        {
            char t[40];
            snprintf(t, sizeof t, ", diagnostic status 0x%04x", *status.diag_status);
            text += t;
        }
        std::vector<uint32_t> codes = NonZero(status);
        // The most serious first.
        std::stable_sort(codes.begin(), codes.end(), [](uint32_t a, uint32_t b) { return (a & 0xff) > (b & 0xff); });
        if (codes.empty())
            return text + ", no fault codes";
        for (uint32_t c : codes)
            text += "; " + DescribeCode(c);
        return text;
    }

    std::optional<std::string> LivoxHealthTracker::Update(const LivoxStatus &status, std::chrono::steady_clock::time_point now)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        at_ = now;
        LivoxStatus next = status_;
        if (status.work_state)
            next.work_state = status.work_state;
        if (status.core_temp_centi)
            next.core_temp_centi = status.core_temp_centi;
        if (status.diag_status)
            next.diag_status = status.diag_status;
        if (status.hms)
            next.hms = status.hms;
        std::vector<uint32_t> codes = NonZero(next);
        bool first = !has_;
        bool changed = first || next.work_state != status_.work_state || codes != codes_;

        // A new fault: the error state reached, or an error/fatal code not there before.
        bool was_error = status_.work_state && *status_.work_state == kStateError;
        bool is_error = next.work_state && *next.work_state == kStateError;
        bool new_fault = is_error && (first || !was_error);
        for (uint32_t c : codes)
            if ((c & 0xff) >= 3 && !std::binary_search(codes_.begin(), codes_.end(), c))
                new_fault = true;
        if (new_fault)
            health_.generation++;
        bool warning = false, new_warning = false;
        for (uint32_t c : codes)
            if (Notifiable(c))
            {
                warning = true;
                if (first || !std::binary_search(codes_.begin(), codes_.end(), c))
                    new_warning = true;
            }
        if (new_warning)
            health_.warning_generation++;
        health_.warning = warning;

        std::vector<uint32_t> previous = codes_;
        has_ = true;
        status_ = next;
        codes_ = codes;
        health_.fault = Fault(next);
        health_.text = DescribeStatus(next);
        health_.state = next.work_state ? WorkStateName(*next.work_state) : std::string();
        health_.core_temp_c =
            next.core_temp_centi ? std::optional<double>(*next.core_temp_centi / 100.0) : std::nullopt;
        if (!changed)
            return std::nullopt;
        // The prefix: error/fatal codes and the error state always; a warning
        // or info code only on the line where it appears (the Mid-360S keeps
        // 0x0401 "link was down" until its next power-up, and every normal
        // state change would otherwise be a warning).
        int level = HighestLevel(next) >= 3 ? 3 : 0;
        for (uint32_t c : codes)
            if (first || !std::binary_search(previous.begin(), previous.end(), c))
                level = std::max(level, std::min((int)(c & 0xff), 4));
        return std::string(level >= 3 ? "ERROR: " : level == 2 ? "WARNING: " : "") + health_.text;
    }

    std::optional<SensorHealth> LivoxHealthTracker::Health(std::chrono::steady_clock::time_point now) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_ || now - at_ > kStale)
            return std::nullopt;
        return health_;
    }

    std::optional<uint32_t> LivoxHealthTracker::WorkState(std::chrono::steady_clock::time_point now) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_ || now - at_ > kStale)
            return std::nullopt;
        return status_.work_state;
    }

    bool LivoxHealthTracker::HasStatus() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return has_;
    }
}
