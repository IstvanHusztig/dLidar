#include "domain/passage/blind_passage.h"

#include "domain/passage/eigen3.h"

#include <cmath>

namespace dlidar
{
    namespace
    {
        using Vec3 = std::array<double, 3>;
        using Mat3 = std::array<Vec3, 3>;

        const uint32_t kNone = 0xffffffff;

        uint64_t CellKey(int64_t x, int64_t y, int64_t z)
        {
            const int64_t kBias = 1 << 20; // +-1M cells per axis
            return (uint64_t)((x + kBias) & 0x1fffff) << 42 | (uint64_t)((y + kBias) & 0x1fffff) << 21 |
                   (uint64_t)((z + kBias) & 0x1fffff);
        }

        // Numbers cells 0, 1, 2, ... in the order they are first seen: a flat
        // hash table with linear probing, grown at half load.
        class CellIndex
        {
        public:
            explicit CellIndex(size_t expected)
            {
                size_t size = 1024;
                while (size < expected * 2)
                    size *= 2;
                slots_.resize(size);
            }

            uint32_t Insert(uint64_t key)
            {
                if ((count_ + 1) * 2 > slots_.size())
                    Grow();
                Slot &s = slots_[Probe(key)];
                if (s.id == kNone)
                    s = {key, count_++};
                return s.id;
            }

            // kNone if the cell was never inserted.
            uint32_t Find(uint64_t key) const { return slots_[Probe(key)].id; }

            uint32_t Count() const { return count_; }

        private:
            struct Slot
            {
                uint64_t key = 0;
                uint32_t id = kNone;
            };
            std::vector<Slot> slots_;
            uint32_t count_ = 0;

            size_t Probe(uint64_t key) const
            {
                const size_t mask = slots_.size() - 1;
                size_t i = (size_t)((key * 0x9e3779b97f4a7c15ull) >> 32) & mask;
                while (slots_[i].id != kNone && slots_[i].key != key)
                    i = (i + 1) & mask;
                return i;
            }

            void Grow()
            {
                std::vector<Slot> old(slots_.size() * 2);
                old.swap(slots_);
                for (const Slot &s : old)
                    if (s.id != kNone)
                        slots_[Probe(s.key)] = s;
            }
        };

        // One centroid per voxel cube of the points in range, in the order the
        // cubes are first seen (deterministic).
        std::vector<Vec3> Centroids(const PassageSettings &s, const std::vector<PassagePoint> &points, size_t &in_range)
        {
            CellIndex index(points.size() / 4);
            std::vector<Vec3> sums;
            std::vector<uint32_t> n;
            for (const PassagePoint &p : points)
            {
                const double range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                if (!(range >= s.min_range && range <= s.max_range))
                    continue;
                in_range++;
                const uint32_t v = index.Insert(CellKey((int64_t)std::floor(p.x / s.voxel), (int64_t)std::floor(p.y / s.voxel),
                                                        (int64_t)std::floor(p.z / s.voxel)));
                if (v == sums.size())
                {
                    sums.push_back({0, 0, 0});
                    n.push_back(0);
                }
                sums[v][0] += p.x;
                sums[v][1] += p.y;
                sums[v][2] += p.z;
                n[v]++;
            }
            for (size_t v = 0; v < sums.size(); v++)
                for (double &x : sums[v])
                    x /= n[v];
            return sums;
        }

        // The centroids within `radius` of each other, from a grid of cell size
        // `radius`. Neighbours always come in the same order (cell by cell, then
        // by centroid number), so the sums over them are reproducible.
        class Neighbourhood
        {
        public:
            Neighbourhood(const std::vector<Vec3> &c, double radius) : c_(c), radius_(radius), index_(c.size() / 2)
            {
                cell_of_.reserve(c.size());
                for (const Vec3 &p : c)
                    cell_of_.push_back(index_.Insert(CellKey(Cell(p[0]), Cell(p[1]), Cell(p[2]))));
                // The centroids grouped by cell, ascending within one.
                start_.assign(index_.Count() + 1, 0);
                for (uint32_t cell : cell_of_)
                    start_[cell + 1]++;
                for (size_t i = 1; i < start_.size(); i++)
                    start_[i] += start_[i - 1];
                std::vector<uint32_t> next(start_.begin(), start_.end() - 1);
                grouped_.resize(c.size());
                for (uint32_t i = 0; i < c.size(); i++)
                    grouped_[next[cell_of_[i]]++] = c[i];
                around_.resize(index_.Count());
                known_.assign(index_.Count(), false);
            }

            // The centroids around centroid i, itself included.
            void Of(uint32_t i, std::vector<Vec3> &out)
            {
                out.clear();
                const Vec3 p = c_[i];
                const double r2 = radius_ * radius_;
                for (uint32_t cell : Around(i))
                {
                    if (cell == kNone)
                        break;
                    for (uint32_t k = start_[cell]; k < start_[cell + 1]; k++)
                    {
                        const Vec3 &q = grouped_[k];
                        const double ex = q[0] - p[0], ey = q[1] - p[1], ez = q[2] - p[2];
                        if (ex * ex + ey * ey + ez * ez <= r2)
                            out.push_back(q);
                    }
                }
            }

        private:
            using Cells = std::array<uint32_t, 27>; // the occupied ones, then kNone

            const std::vector<Vec3> &c_;
            double radius_;
            CellIndex index_;
            std::vector<uint32_t> cell_of_; // by centroid
            std::vector<uint32_t> start_;   // by cell, into grouped_
            std::vector<Vec3> grouped_;
            std::vector<Cells> around_; // by cell, filled on first use
            std::vector<bool> known_;

            int64_t Cell(double v) const { return (int64_t)std::floor(v / radius_); }

            const Cells &Around(uint32_t i)
            {
                const uint32_t cell = cell_of_[i];
                Cells &a = around_[cell];
                if (known_[cell])
                    return a;
                known_[cell] = true;
                a.fill(kNone);
                size_t n = 0;
                const int64_t x = Cell(c_[i][0]), y = Cell(c_[i][1]), z = Cell(c_[i][2]);
                for (int64_t dx = -1; dx <= 1; dx++)
                    for (int64_t dy = -1; dy <= 1; dy++)
                        for (int64_t dz = -1; dz <= 1; dz++)
                        {
                            const uint32_t found = index_.Find(CellKey(x + dx, y + dy, z + dz));
                            if (found != kNone)
                                a[n++] = found;
                        }
                return a;
            }
        };

        // Adds v v^T to m.
        void AddOuter(Mat3 &m, const Vec3 &v)
        {
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++)
                    m[a][b] += v[a] * v[b];
        }

        // Whether the neighbours form a flat piece, and its normal: PCA about their mean.
        bool FlatPiece(const std::vector<Vec3> &nb, double flatness_max, Vec3 &normal)
        {
            const double n = (double)nb.size();
            Vec3 mean{};
            for (const Vec3 &p : nb)
                for (int a = 0; a < 3; a++)
                    mean[a] += p[a];
            for (double &v : mean)
                v /= n;
            Mat3 cov{};
            for (const Vec3 &p : nb)
                AddOuter(cov, {p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]});
            for (Vec3 &row : cov)
                for (double &v : row)
                    v /= n;
            const Eigen3 e = SymmetricEigen3(cov);
            const double sum = e.values[0] + e.values[1] + e.values[2];
            if (!(sum > 0) || e.values[0] / sum > flatness_max)
                return false;
            normal = e.vectors[0];
            return true;
        }
    }

    PassageReading ComputePassageReading(const PassageSettings &s, int64_t window, const std::vector<PassagePoint> &points)
    {
        PassageReading r;
        r.window = window;
        r.points = points.size();

        const std::vector<Vec3> c = Centroids(s, points, r.in_range);
        r.voxels = c.size();

        // The scatter of the flat pieces' normals.
        Neighbourhood near(c, s.radius);
        Mat3 scatter{};
        std::vector<Vec3> nb;
        Vec3 normal;
        for (uint32_t i = 0; i < c.size(); i++)
        {
            near.Of(i, nb);
            if ((int)nb.size() < s.min_neighbours || !FlatPiece(nb, s.flatness_max, normal))
                continue;
            r.pieces++;
            AddOuter(scatter, normal);
        }
        if ((int)r.pieces < s.min_pieces)
            return r;

        const Eigen3 e = SymmetricEigen3(scatter);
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
