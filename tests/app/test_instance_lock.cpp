// InstanceLock (openspec single-pairing-button): one holder at a time, freed
// when the holder goes, no directory = not guarded. flock locks belong to the
// open file, so two locks in one process conflict like two processes.
#include "app/instance_lock.h"
#include "../check.h"

#include <cstdlib>
#include <string>

int main()
{
    printf("instance lock: held, busy, freed, unavailable\n");
    const char *tmp = getenv("TMPDIR");
    std::string t = std::string(tmp && *tmp ? tmp : "/tmp") + "/dlidar_lock_XXXXXX";
    char *d = mkdtemp(&t[0]);
    CHECK(d != nullptr, "temp dir");
    std::string dir = d ? d : "";
    {
        InstanceLock first(dir);
        CHECK(first.Get() == InstanceLock::Result::Held, "the first holds it: %s", first.Error().c_str());
        InstanceLock second(dir);
        CHECK(second.Get() == InstanceLock::Result::Busy, "a second is busy");
        CHECK(second.Error().find(".dlidar.lock") != std::string::npos, "the error names the file");
    }
    InstanceLock again(dir);
    CHECK(again.Get() == InstanceLock::Result::Held, "free again once the holder went");
    InstanceLock none(dir + "/missing");
    CHECK(none.Get() == InstanceLock::Result::Unavailable, "no directory: not guarded");
    std::string cmd = "rm -rf '" + dir + "'";
    CHECK(std::system(cmd.c_str()) == 0, "cleanup");
    return FinishTests("instance_lock");
}
