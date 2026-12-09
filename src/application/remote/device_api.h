#pragma once

#include "application/ports/device_control.h"
#include "application/ports/power_control.h"
#include "application/ports/storage_space.h"

#include <cstdint>
#include <optional>
#include <string>

namespace dlidar
{
    // The remote API's protocol version (docs/phone-protocol.md).
    const int kProtocolVersion = 1;

    // What the device is: filled in by the composition root.
    struct DeviceInfo
    {
        std::string version;      // the build (git describe)
        std::string sensor;       // the configured sensor's id: unitree_l2, livox_mid360s
        std::string sensor_model; // its name, as in timingNNNN.json
        int recording_format = 0;
        std::string hostname;     // the short host name; empty: left out of info.get
    };

    struct StatusView
    {
        DeviceStatus status;
        std::optional<uint64_t> free_bytes; // empty: unknown
        std::optional<PassageEvent> blind_passage; // the open blind passage (its start), if any
    };

    // The answer to a command that changes the device (openspec
    // phone-link-commands, design D1, D2).
    struct CommandResult
    {
        bool accepted = false;  // it changed something
        DeviceState state_seen = DeviceState::Idle; // the state the command saw
        bool busy = false;      // not now: the last recording is being saved
    };

    // The typed commands a remote client (the phone) may give, independent of
    // any transport or message format. Thread-safe like DeviceControl.
    class DeviceApi
    {
    public:
        // `space` may be null (free space unknown), `power` too (the device
        // cannot be powered off remotely).
        DeviceApi(DeviceControl &control, const StorageSpace *space, DeviceInfo info, PowerControl *power = nullptr)
            : control_(control), space_(space), info_(std::move(info)), power_(power) {}

        StatusView Status() const
        {
            StatusView v;
            v.status = control_.Status();
            if (space_)
                v.free_bytes = space_->FreeBytes();
            return v;
        }

        const DeviceInfo &Info() const { return info_; }

        // Starts a recording as a short press of the button does in Idle or
        // Error. Busy while the last recording is being saved; nothing to do
        // while one is preparing or running. The state is checked and the
        // start made in one call, so it never races the button.
        CommandResult Start() const
        {
            CommandResult r;
            r.accepted = control_.StartRecording(&r.state_seen);
            r.busy = !r.accepted && r.state_seen == DeviceState::Finalizing;
            return r;
        }

        // Stops the recording that is preparing or running (its files are
        // saved, a start-up is abandoned); in Error it goes back to Idle
        // (openspec scanner-recovery); nothing to do in any other state.
        CommandResult Stop() const
        {
            CommandResult r;
            r.state_seen = control_.Status().state;
            if (r.state_seen == DeviceState::Error)
            {
                r.accepted = control_.ClearError();
                return r;
            }
            r.accepted = r.state_seen == DeviceState::Preparing || r.state_seen == DeviceState::Recording;
            if (r.accepted)
                control_.StopRecording();
            return r;
        }

        // The device can be powered off remotely.
        bool CanShutdown() const { return power_ != nullptr; }

        // Saves any recording, then powers the device off (in the
        // background). False while a shutdown is already under way, or
        // without power control.
        bool Shutdown() const { return power_ && power_->RequestShutdown(); }

    private:
        DeviceControl &control_;
        const StorageSpace *space_;
        DeviceInfo info_;
        PowerControl *power_;
    };
}
