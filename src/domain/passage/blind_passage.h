#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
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

    // Computes one window's reading from its points (mounted frame, recording time).
    // Its own source file, always optimised (CMake dlidar_passage): it has to
    // finish well within the 1 s its window lasts.
    PassageReading ComputePassageReading(const PassageSettings &s, int64_t window, const std::vector<PassagePoint> &points);
}
