#pragma once

#include <array>
#include <cmath>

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

    inline Eigen3 SymmetricEigen3(const std::array<std::array<double, 3>, 3> &m)
    {
        double a[3][3], v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                a[i][j] = 0.5 * (m[i][j] + m[j][i]);
        for (int sweep = 0; sweep < 50; sweep++)
        {
            const double off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
            const double diag = a[0][0] * a[0][0] + a[1][1] * a[1][1] + a[2][2] * a[2][2];
            if (off == 0 || off <= 1e-36 * diag)
                break;
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (a[p][q] == 0)
                        continue;
                    // Rotation that zeroes a[p][q] (Numerical Recipes' stable form).
                    const double theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                    const double t = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1));
                    const double c = 1 / std::sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        const double akp = a[k][p], akq = a[k][q];
                        a[k][p] = c * akp - s * akq;
                        a[k][q] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        const double apk = a[p][k], aqk = a[q][k];
                        a[p][k] = c * apk - s * aqk;
                        a[q][k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        const double vkp = v[k][p], vkq = v[k][q];
                        v[k][p] = c * vkp - s * vkq;
                        v[k][q] = s * vkp + c * vkq;
                    }
                }
        }
        int order[3] = {0, 1, 2};
        for (int i = 0; i < 3; i++)
            for (int j = i + 1; j < 3; j++)
                if (a[order[j]][order[j]] < a[order[i]][order[i]])
                    std::swap(order[i], order[j]);
        Eigen3 e;
        for (int i = 0; i < 3; i++)
        {
            e.values[i] = a[order[i]][order[i]];
            for (int k = 0; k < 3; k++)
                e.vectors[i][k] = v[k][order[i]];
        }
        return e;
    }
}
