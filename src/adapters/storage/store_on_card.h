#pragma once

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <unistd.h>

namespace dlidar
{
    // Waits until `path` (a file) is on the card, not only in the system's
    // memory, where a power cut loses it. False with the reason if the card
    // reported an error.
    inline bool StoreFileOnCard(const std::string &path, std::string &error)
    {
        int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
        bool ok = fd >= 0 && fsync(fd) == 0;
        if (!ok)
            error = strerror(errno);
        if (fd >= 0)
            close(fd);
        return ok;
    }

    // The same for everything on the file system of `folder`: its files, and
    // renames in it.
    inline bool StoreFolderOnCard(const std::string &folder, std::string &error)
    {
        int fd = open(folder.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        bool ok = fd >= 0 && syncfs(fd) == 0;
        if (!ok)
            error = strerror(errno);
        if (fd >= 0)
            close(fd);
        return ok;
    }
}
