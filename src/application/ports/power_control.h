#pragma once

namespace dlidar
{
    // Powers the device off for a remote client (openspec phone-shutdown),
    // the way the button's long press does: any recording is stopped and
    // saved first. Thread-safe; never blocks the caller.
    class PowerControl
    {
    public:
        virtual ~PowerControl() = default;

        // Starts "save, then power off" in the background. False (nothing
        // new starts) while one is already under way.
        virtual bool RequestShutdown() = 0;
    };
}
