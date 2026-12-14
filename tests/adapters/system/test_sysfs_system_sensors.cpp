// SysfsSystemSensors (openspec system-health) on a fake sysfs tree: the
// devices found by name whatever their numbers, pwm1 as a percentage, the
// hwmon fallback for the temperature, missing values empty; then a read of
// this machine's /sys (printed, checked only for sane ranges).
#include "adapters/system/sysfs_system_sensors.h"
#include "../../check.h"

#include <cstdlib>
#include <fstream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

using namespace dlidar;
using namespace dlidar::sysfs;

namespace
{
std::string g_root;

void Write(const std::string &rel, const std::string &text)
{
    std::string path = g_root + "/" + rel;
    for (size_t p = path.find('/', g_root.size() + 1); p != std::string::npos; p = path.find('/', p + 1))
        mkdir(path.substr(0, p).c_str(), 0755);
    std::ofstream(path) << text;
}

std::string NewRoot()
{
    const char *tmp = getenv("TMPDIR");
    std::string t = std::string(tmp && *tmp ? tmp : "/tmp") + "/dlidar_sysfs_XXXXXX";
    char *d = mkdtemp(&t[0]);
    return d ? std::string(d) : std::string();
}

void TestPercent()
{
    printf("pwm1 as a percentage\n");
    CHECK(FanPercent(0) == 0 && FanPercent(255) == 100, "ends");
    CHECK(FanPercent(75) == 29 && FanPercent(125) == 49 && FanPercent(175) == 69 && FanPercent(250) == 98,
          "the Pi 5's fan steps");
    CHECK(FanPercent(-3) == 0 && FanPercent(300) == 100, "clamped");
}

void TestFakeTree()
{
    printf("a fake sysfs tree\n");
    g_root = NewRoot();
    CHECK(!g_root.empty(), "temp dir");
    SysfsSystemSensors sensors(g_root);

    SystemHealth h = sensors.Read();
    CHECK(!h.cpu_temp_c && !h.fan_percent && !h.fan_rpm, "nothing there: all empty");

    // Numbers as on the dev board, but in another order.
    Write("class/thermal/thermal_zone0/type", "gpu-thermal\n");
    Write("class/thermal/thermal_zone0/temp", "99000\n");
    Write("class/thermal/thermal_zone3/type", "cpu-thermal\n");
    Write("class/thermal/thermal_zone3/temp", "47950\n");
    Write("class/hwmon/hwmon2/name", "rp1_adc\n");
    Write("class/hwmon/hwmon5/name", "pwmfan\n");
    Write("class/hwmon/hwmon5/pwm1", "75\n");
    Write("class/hwmon/hwmon5/fan1_input", "3180\n");
    h = sensors.Read();
    CHECK(h.cpu_temp_c && *h.cpu_temp_c == 48.0, "cpu-thermal by type, 0.1 °C (%.2f)", h.cpu_temp_c.value_or(-1));
    CHECK(h.fan_percent == 29 && h.fan_rpm == 3180, "pwmfan by name");

    // No thermal zone of type cpu-thermal: the hwmon named cpu_thermal.
    Write("class/thermal/thermal_zone3/type", "other\n");
    Write("class/hwmon/hwmon0/name", "cpu_thermal\n");
    Write("class/hwmon/hwmon0/temp1_input", "51234\n");
    h = sensors.Read();
    CHECK(h.cpu_temp_c && *h.cpu_temp_c == 51.2, "hwmon fallback (%.2f)", h.cpu_temp_c.value_or(-1));

    // A fan without a tachometer, garbage in pwm1.
    Write("class/hwmon/hwmon5/pwm1", "abc\n");
    unlink((g_root + "/class/hwmon/hwmon5/fan1_input").c_str());
    h = sensors.Read();
    CHECK(!h.fan_percent && !h.fan_rpm && h.cpu_temp_c, "unreadable values stay empty");

    std::string cmd = "rm -rf '" + g_root + "'";
    CHECK(std::system(cmd.c_str()) == 0, "cleanup");
}

void TestThisMachine()
{
    printf("this machine's /sys\n");
    SysfsSystemSensors sensors;
    SystemHealth h = sensors.Read();
    printf("  cpu %s °C, fan %s %%, %s rpm\n", h.cpu_temp_c ? std::to_string(*h.cpu_temp_c).c_str() : "-",
           h.fan_percent ? std::to_string(*h.fan_percent).c_str() : "-",
           h.fan_rpm ? std::to_string(*h.fan_rpm).c_str() : "-");
    if (h.cpu_temp_c)
        CHECK(*h.cpu_temp_c > -40 && *h.cpu_temp_c < 125, "a sane temperature");
    if (h.fan_percent)
        CHECK(*h.fan_percent >= 0 && *h.fan_percent <= 100, "a percentage");
}
} // namespace

int main()
{
    TestPercent();
    TestFakeTree();
    TestThisMachine();
    return FinishTests("sysfs_system_sensors");
}
