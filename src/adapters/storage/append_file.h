#pragma once

#include <cerrno>
#include <cstring>
#include <iostream>
#include <string>
#include <fcntl.h>
#include <unistd.h>

namespace dlidar
{
    // A diagnostics file written row by row: created with its header, opened
    // O_APPEND so rows from several threads never interleave, and each row is
    // one write() so a kill leaves whole rows. -1 (with a warning naming
    // `what`) if it cannot be created.
    inline void WriteWholeRow(int fd, const std::string &row)
    {
        if (fd < 0)
            return;
        const char *p = row.data();
        size_t left = row.size();
        while (left > 0)
        {
            ssize_t w = write(fd, p, left);
            if (w < 0 && errno == EINTR)
                continue;
            if (w <= 0)
                return; // a full disk: the recording's own writer reports it
            p += w;
            left -= (size_t)w;
        }
    }

    inline int CreateAppendFile(const std::string &path, const char *header, const char *what)
    {
        int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_APPEND | O_CLOEXEC, 0644);
        if (fd < 0)
        {
            std::cerr << "WARNING: could not create " << path << ": " << strerror(errno) << "; " << what << " not logged."
                      << std::endl;
            return -1;
        }
        WriteWholeRow(fd, header);
        return fd;
    }
}
