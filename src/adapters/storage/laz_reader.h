#pragma once

#include <cstdint>
#include <functional>
#include <string>

namespace dlidar
{
    // One point of a LAZ as stored: coordinates in m (scale and offset
    // applied), the GPS time field (dLidar: the recording time in s).
    struct LazPoint
    {
        double x, y, z, t;
    };

    // Reads every point of a LAS/LAZ file in file order through LASzip.
    // False with the reason in `error` if it cannot be read.
    bool ReadLazPoints(const std::string &path, const std::function<void(const LazPoint &)> &each, std::string &error);
}
