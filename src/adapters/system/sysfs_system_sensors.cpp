#include "adapters/system/sysfs_system_sensors.h"

#include <algorithm>
#include <cmath>
#include <dirent.h>
#include <fstream>
#include <optional>
#include <vector>

namespace dlidar::sysfs
{
    namespace
    {
        // The first line of a sysfs file, without the newline; empty if unreadable.
        std::optional<std::string> ReadLine(const std::string &path)
        {
            std::ifstream in(path);
            std::string line;
            if (!in || !std::getline(in, line))
                return std::nullopt;
            return line;
        }

        std::optional<long> ReadNumber(const std::string &path)
        {
            std::optional<std::string> line = ReadLine(path);
            if (!line || line->empty())
                return std::nullopt;
            try
            {
                size_t used = 0;
                long v = std::stol(*line, &used);
                return used == line->size() ? std::optional<long>(v) : std::nullopt;
            }
            catch (...)
            {
                return std::nullopt;
            }
        }

        // The entries of `dir` starting with `prefix`, sorted (hwmon0 before hwmon1).
        std::vector<std::string> Entries(const std::string &dir, const std::string &prefix)
        {
            std::vector<std::string> out;
            if (DIR *d = opendir(dir.c_str()))
            {
                while (dirent *e = readdir(d))
                {
                    std::string name = e->d_name;
                    if (name.compare(0, prefix.size(), prefix) == 0)
                        out.push_back(dir + "/" + name);
                }
                closedir(d);
            }
            std::sort(out.begin(), out.end());
            return out;
        }

        // The directory under `dir` whose `file` reads `value`.
        std::optional<std::string> Find(const std::string &dir, const std::string &prefix, const std::string &file,
                                        const std::string &value)
        {
            for (const std::string &p : Entries(dir, prefix))
                if (ReadLine(p + "/" + file) == value)
                    return p;
            return std::nullopt;
        }

        std::optional<double> Celsius(std::optional<long> millidegrees)
        {
            if (!millidegrees)
                return std::nullopt;
            return std::round(*millidegrees / 100.0) / 10.0; // 0.1 °C
        }
    }

    int FanPercent(int pwm)
    {
        pwm = std::clamp(pwm, 0, 255);
        return (pwm * 100 + 127) / 255;
    }

    SystemHealth SysfsSystemSensors::Read()
    {
        SystemHealth h;
        const std::string hwmon = root_ + "/class/hwmon";
        if (auto zone = Find(root_ + "/class/thermal", "thermal_zone", "type", "cpu-thermal"))
            h.cpu_temp_c = Celsius(ReadNumber(*zone + "/temp"));
        if (!h.cpu_temp_c)
            if (auto cpu = Find(hwmon, "hwmon", "name", "cpu_thermal"))
                h.cpu_temp_c = Celsius(ReadNumber(*cpu + "/temp1_input"));
        if (auto fan = Find(hwmon, "hwmon", "name", "pwmfan"))
        {
            if (auto pwm = ReadNumber(*fan + "/pwm1"))
                h.fan_percent = FanPercent((int)*pwm);
            if (auto rpm = ReadNumber(*fan + "/fan1_input"))
                h.fan_rpm = (int)*rpm;
        }
        return h;
    }
}
