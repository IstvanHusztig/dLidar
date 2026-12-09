#pragma once

#include "domain/passage/eigen3.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <unordered_map>
#include <vector>

namespace dlidar
{
    // Blind-passage detection (openspec blind-passage-warning), after dMapper's
    // reference tools/blind_passage.py: per 1 s window of recording time, how well
    // the flat surfaces in range constrain each direction. A passage with nothing
    // across it leaves one direction (its axis) nearly unconstrained.
    struct PassageSettings
    {
        bool enabled = true;
        std::string reading = "l_min"; // which value decides: "l_min" or "ratio" (l_min / l_max)
        double voxel = 0.10;           // m, thinning cube
        double radius = 0.30;          // m, neighbourhood of a centroid
        int min_neighbours = 8;        // centroids within radius, itself included
        double flatness_max = 0.05;    // smallest covariance eigenvalue / sum, at most
        int min_pieces = 50;           // fewer pieces: no reading
        double min_range = 0.5;        // m
        double max_range = 20.0;       // m
        bool has_thresholds = false;   // without on/off: readings only, no events
        double on = 0;                 // start below this
        double off = 0;                // end at or above this (> on)
        int persist = 3;               // s of read windows
        double limit = 30;             // s a passage stays open at most from its decision (0: none)
    };

    // The settings as a JSON object, for timingNNNN.json.
    inline std::string PassageSettingsJson(const PassageSettings &s)
    {
        char buf[512];
        std::string thresholds = "null";
        if (s.has_thresholds)
        {
            char t[96];
            snprintf(t, sizeof t, "{\"on\": %.9g, \"off\": %.9g}", s.on, s.off);
            thresholds = t;
        }
        snprintf(buf, sizeof buf,
                 "{\"enabled\": %s, \"reading\": \"%s\", \"voxel_m\": %.9g, \"radius_m\": %.9g, \"min_neighbours\": %d, "
                 "\"flatness_max\": %.9g, \"min_pieces\": %d, \"min_range_m\": %.9g, \"max_range_m\": %.9g, "
                 "\"thresholds\": %s, \"persist_s\": %d, \"limit_s\": %.9g, \"window_s\": 1}",
                 s.enabled ? "true" : "false", s.reading == "ratio" ? "ratio" : "l_min", s.voxel, s.radius, s.min_neighbours,
                 s.flatness_max, s.min_pieces, s.min_range, s.max_range, thresholds.c_str(), s.persist, s.limit);
        return buf;
    }

    struct PassagePoint
    {
        double x, y, z; // m, as the LAZ stores them (LazCoordinate)
        double t; // s, recording time
    };

    // The reading of one window.
    struct PassageReading
    {
        int64_t window = 0; // floor(t / 1 s)
        size_t points = 0;  // points of the window
        size_t in_range = 0;
        size_t voxels = 0;
        size_t pieces = 0;
        bool read = false; // false: fewer than min_pieces pieces
        double l_min = 0, l_mid = 0, l_max = 0;
        double ratio = 0; // l_min / l_max
        std::array<double, 3> axis{}; // eigenvector of l_min, largest |component| positive
    };

    inline double ReadingValue(const PassageSettings &s, const PassageReading &r)
    {
        return s.reading == "ratio" ? r.ratio : r.l_min;
    }

    namespace passage_detail
    {
        inline uint64_t CellKey(int64_t x, int64_t y, int64_t z)
        {
            const int64_t kBias = 1 << 20; // +-1M cells per axis
            return (uint64_t)((x + kBias) & 0x1fffff) << 42 | (uint64_t)((y + kBias) & 0x1fffff) << 21 |
                   (uint64_t)((z + kBias) & 0x1fffff);
        }
    }

    // Computes one window's reading from its points (mounted frame, recording time).
    inline PassageReading ComputePassageReading(const PassageSettings &s, int64_t window, const std::vector<PassagePoint> &points)
    {
        using passage_detail::CellKey;
        PassageReading r;
        r.window = window;
        r.points = points.size();

        // 1. Range limits, 2. one centroid per voxel cube.
        struct Sum
        {
            double x = 0, y = 0, z = 0;
            size_t n = 0;
        };
        std::unordered_map<uint64_t, Sum> voxels;
        voxels.reserve(points.size() / 4 + 16);
        std::vector<uint64_t> order; // voxels in first-seen order (deterministic)
        for (const PassagePoint &p : points)
        {
            const double x = p.x, y = p.y, z = p.z;
            const double range = std::sqrt(x * x + y * y + z * z);
            if (!(range >= s.min_range && range <= s.max_range))
                continue;
            r.in_range++;
            const uint64_t key = CellKey((int64_t)std::floor(x / s.voxel), (int64_t)std::floor(y / s.voxel),
                                         (int64_t)std::floor(z / s.voxel));
            Sum &v = voxels[key];
            if (v.n == 0)
                order.push_back(key);
            v.x += x;
            v.y += y;
            v.z += z;
            v.n++;
        }
        std::vector<std::array<double, 3>> c;
        c.reserve(order.size());
        for (uint64_t key : order)
        {
            const Sum &v = voxels[key];
            c.push_back({v.x / v.n, v.y / v.n, v.z / v.n});
        }
        r.voxels = c.size();

        // 3. Neighbours within radius from a grid of cell size radius.
        std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
        grid.reserve(c.size() / 2 + 16);
        auto cell = [&](double v) { return (int64_t)std::floor(v / s.radius); };
        for (uint32_t i = 0; i < c.size(); i++)
            grid[CellKey(cell(c[i][0]), cell(c[i][1]), cell(c[i][2]))].push_back(i);
        const double r2 = s.radius * s.radius;

        std::array<std::array<double, 3>, 3> S{};
        std::vector<uint32_t> nb;
        for (uint32_t i = 0; i < c.size(); i++)
        {
            nb.clear();
            const int64_t cx = cell(c[i][0]), cy = cell(c[i][1]), cz = cell(c[i][2]);
            for (int64_t dx = -1; dx <= 1; dx++)
                for (int64_t dy = -1; dy <= 1; dy++)
                    for (int64_t dz = -1; dz <= 1; dz++)
                    {
                        auto it = grid.find(CellKey(cx + dx, cy + dy, cz + dz));
                        if (it == grid.end())
                            continue;
                        for (uint32_t j : it->second)
                        {
                            const double ex = c[j][0] - c[i][0], ey = c[j][1] - c[i][1], ez = c[j][2] - c[i][2];
                            if (ex * ex + ey * ey + ez * ez <= r2)
                                nb.push_back(j);
                        }
                    }
            if ((int)nb.size() < s.min_neighbours)
                continue;
            // 4. PCA about the neighbours' mean.
            double mx = 0, my = 0, mz = 0;
            for (uint32_t j : nb)
            {
                mx += c[j][0];
                my += c[j][1];
                mz += c[j][2];
            }
            mx /= nb.size();
            my /= nb.size();
            mz /= nb.size();
            std::array<std::array<double, 3>, 3> cov{};
            for (uint32_t j : nb)
            {
                const double d[3] = {c[j][0] - mx, c[j][1] - my, c[j][2] - mz};
                for (int a = 0; a < 3; a++)
                    for (int b = 0; b < 3; b++)
                        cov[a][b] += d[a] * d[b];
            }
            for (auto &row : cov)
                for (double &v : row)
                    v /= nb.size();
            const Eigen3 e = SymmetricEigen3(cov);
            const double sum = e.values[0] + e.values[1] + e.values[2];
            if (!(sum > 0) || e.values[0] / sum > s.flatness_max)
                continue;
            r.pieces++;
            const std::array<double, 3> &n = e.vectors[0];
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++)
                    S[a][b] += n[a] * n[b];
        }

        // 5. The normals' scatter.
        if ((int)r.pieces < s.min_pieces)
            return r;
        const Eigen3 e = SymmetricEigen3(S);
        r.read = true;
        r.l_min = e.values[0];
        r.l_mid = e.values[1];
        r.l_max = e.values[2];
        r.ratio = r.l_max > 0 ? r.l_min / r.l_max : 0;
        r.axis = e.vectors[0];
        int big = 0;
        for (int a = 1; a < 3; a++)
            if (std::fabs(r.axis[a]) > std::fabs(r.axis[big]))
                big = a;
        if (r.axis[big] < 0)
            for (double &v : r.axis)
                v = -v;
        return r;
    }
}
