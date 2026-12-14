#pragma once

#include "application/ports/system_sensors.h"

#include <string>

namespace dlidar::sysfs
{
    // The Raspberry Pi 5's temperature and fan from sysfs (openspec
    // system-health); the only code that reads them.
    //  - CPU temperature: the thermal zone of type "cpu-thermal"
    //    (/sys/class/thermal/thermal_zoneN/temp, m°C), else the hwmon
    //    named "cpu_thermal" (temp1_input).
    //  - Fan: the hwmon named "pwmfan" (the Active Cooler or the case fan
    //    on the Pi 5's fan header): pwm1 (0-255) as a percentage, fan1_input
    //    in rpm.
    // hwmonN and thermal_zoneN numbers change between boots, so each Read()
    // looks the devices up by name. A missing value stays empty.
    class SysfsSystemSensors : public SystemSensors
    {
    public:
        // `root`: the sysfs mount point ("/sys"; a directory tree in tests).
        explicit SysfsSystemSensors(std::string root = "/sys") : root_(std::move(root)) {}

        SystemHealth Read() override;

    private:
        std::string root_;
    };

    // pwm1 (0-255) as a whole percentage, rounded.
    int FanPercent(int pwm);
}
