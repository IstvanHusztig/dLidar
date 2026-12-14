#pragma once

#include <optional>

namespace dlidar
{
    // The scanner computer's own health (openspec system-health): the CPU
    // temperature and the cooling fan. A value the computer does not offer
    // (no fan, no thermal zone) is empty.
    struct SystemHealth
    {
        std::optional<double> cpu_temp_c; // °C
        std::optional<int> fan_percent;   // 0-100: the fan's PWM duty
        std::optional<int> fan_rpm;       // the fan's tachometer
    };

    // Reads the computer's health (the Pi 5's sysfs, or a fake in tests).
    // Called from SystemMonitor's thread; must not block for long.
    class SystemSensors
    {
    public:
        virtual ~SystemSensors() = default;
        virtual SystemHealth Read() = 0;
    };
}
