#pragma once

#include <array>

namespace dlidar
{
    // Eigen decomposition of a symmetric 3x3 matrix by cyclic Jacobi rotations,
    // in double: accurate to rounding, no dependency. Eigenvalues ascending,
    // `vectors[i]` is the unit eigenvector of `values[i]`.
    struct Eigen3
    {
        std::array<double, 3> values{};
        std::array<std::array<double, 3>, 3> vectors{};
    };

    // In its own source file, always optimised (CMake dlidar_passage): an
    // inline copy from an -O0 file could replace the fast one at link time.
    Eigen3 SymmetricEigen3(const std::array<std::array<double, 3>, 3> &m);
}
