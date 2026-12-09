// Blind-passage detection (openspec blind-passage-warning): the 3x3 eigen
// solver, one window's reading on synthetic clouds, and the start/end tracker.
#include "domain/passage/blind_passage.h"
#include "domain/passage/eigen3.h"
#include "domain/passage/passage_tracker.h"
#include "../check.h"

#include <cmath>
#include <random>

using namespace dlidar;

namespace
{
using M3 = std::array<std::array<double, 3>, 3>;

void TestEigen()
{
    printf("eigen: A v = l v, orthonormal, ascending\n");
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(-5, 5);
    for (int k = 0; k < 2000; k++)
    {
        M3 a{};
        for (int i = 0; i < 3; i++)
            for (int j = i; j < 3; j++)
                a[i][j] = a[j][i] = u(rng);
        if (k % 4 == 1) // degenerate: two equal eigenvalues
            a = {{{2, 0, 0}, {0, 2, 0}, {0, 0, u(rng)}}};
        if (k % 4 == 2) // diagonal
            a = {{{u(rng), 0, 0}, {0, u(rng), 0}, {0, 0, u(rng)}}};
        const Eigen3 e = SymmetricEigen3(a);
        CHECK(e.values[0] <= e.values[1] && e.values[1] <= e.values[2], "ascending (case %d)", k);
        double worst = 0;
        for (int i = 0; i < 3; i++)
        {
            for (int r = 0; r < 3; r++)
            {
                double av = 0;
                for (int c = 0; c < 3; c++)
                    av += a[r][c] * e.vectors[i][c];
                worst = std::max(worst, std::fabs(av - e.values[i] * e.vectors[i][r]));
            }
            for (int j = 0; j < 3; j++)
            {
                double dot = 0;
                for (int c = 0; c < 3; c++)
                    dot += e.vectors[i][c] * e.vectors[j][c];
                worst = std::max(worst, std::fabs(dot - (i == j ? 1.0 : 0.0)));
            }
        }
        CHECK(worst < 1e-12, "case %d residual %g", k, worst);
    }
    const Eigen3 z = SymmetricEigen3(M3{});
    CHECK(z.values[0] == 0 && z.values[2] == 0, "zero matrix");
}

// Points on a cylinder of radius r along X from x0 to x1, spacing d, plus an
// optional disk across it at x = wall_x.
std::vector<PassagePoint> Tube(double r, double x0, double x1, double d, double wall_x = NAN, double t = 0.5)
{
    std::vector<PassagePoint> p;
    const int around = (int)(2 * M_PI * r / d);
    for (double x = x0; x <= x1; x += d)
        for (int k = 0; k < around; k++)
        {
            const double a = 2 * M_PI * k / around;
            p.push_back({(float)x, (float)(r * std::cos(a)), (float)(r * std::sin(a)), t});
        }
    if (!std::isnan(wall_x))
        for (double y = -r; y <= r; y += d)
            for (double z = -r; z <= r; z += d)
                if (y * y + z * z <= r * r)
                    p.push_back({(float)wall_x, (float)y, (float)z, t});
    return p;
}

void TestReading()
{
    printf("reading: a tube's axis and l_min, a wall across it, sparse windows\n");
    PassageSettings s;
    const PassageReading tube = ComputePassageReading(s, 3, Tube(1.5, -10, 10, 0.03));
    CHECK(tube.read, "tube read: %zu pieces", tube.pieces);
    CHECK(tube.window == 3 && tube.points > 0 && tube.in_range > 0 && tube.voxels > 0, "counts");
    CHECK(tube.axis[0] > std::cos(2 * M_PI / 180), "axis along X: %f %f %f", tube.axis[0], tube.axis[1], tube.axis[2]);
    CHECK(tube.ratio < 0.01, "tube ratio %g", tube.ratio);
    printf("  tube: pieces %zu l_min %.3f l_max %.1f ratio %.5f\n", tube.pieces, tube.l_min, tube.l_max, tube.ratio);

    const PassageReading wall = ComputePassageReading(s, 3, Tube(1.5, -10, 10, 0.03, 4.5));
    CHECK(wall.read, "wall read");
    CHECK(wall.l_min > 50 * std::max(tube.l_min, 1.0), "a wall across raises l_min: %f vs %f", wall.l_min, tube.l_min);
    printf("  wall: pieces %zu l_min %.3f l_max %.1f ratio %.5f\n", wall.pieces, wall.l_min, wall.l_max, wall.ratio);

    // The tube along Y: the axis follows, with the sign rule (largest component positive).
    std::vector<PassagePoint> along_y = Tube(1.5, -10, 10, 0.03);
    for (PassagePoint &p : along_y)
        std::swap(p.x, p.y);
    const PassageReading ty = ComputePassageReading(s, 0, along_y);
    CHECK(ty.axis[1] > std::cos(2 * M_PI / 180), "axis along +Y: %f %f %f", ty.axis[0], ty.axis[1], ty.axis[2]);

    // Range limits: a tube beyond max_range leaves nothing.
    PassageSettings near = s;
    near.max_range = 1.0;
    const PassageReading none = ComputePassageReading(near, 0, Tube(1.5, -10, 10, 0.03));
    CHECK(!none.read && none.in_range == 0 && none.pieces == 0, "out of range: unread");

    // Too few pieces.
    const PassageReading sparse = ComputePassageReading(s, 0, Tube(1.5, 0, 0, 0.03)); // one ring: too few neighbours
    CHECK(!sparse.read && sparse.pieces < 50, "sparse: unread with %zu pieces", sparse.pieces);
    CHECK(!ComputePassageReading(s, 0, {}).read, "empty window");

    // ReadingValue picks the configured reading.
    PassageSettings r = s;
    r.reading = "ratio";
    CHECK(ReadingValue(r, wall) == wall.ratio && ReadingValue(s, wall) == wall.l_min, "reading value");
}

PassageReading Read(int64_t w, double v)
{
    PassageReading r;
    r.window = w;
    r.read = true;
    r.l_min = v;
    r.l_max = 100;
    r.ratio = v / 100;
    r.axis = {1, 0, 0};
    return r;
}

PassageReading Unread(int64_t w)
{
    PassageReading r;
    r.window = w;
    return r;
}

PassageSettings Thresholds()
{
    PassageSettings s;
    s.has_thresholds = true;
    s.on = 10;
    s.off = 20;
    s.persist = 3;
    return s;
}

void TestTracker()
{
    printf("tracker: persistence, short dips, unread windows, end, recording end\n");
    {
        PassageTracker t(Thresholds());
        for (int w = 0; w < 10; w++)
            CHECK(!t.Add(Read(w, 30)), "open %d", w);
        CHECK(!t.Add(Read(10, 5)) && !t.Add(Read(11, 5)), "not yet");
        auto e = t.Add(Read(12, 5));
        CHECK(e && e->start && e->t == 10 && e->decided_t == 13 && e->since == 10, "start t=10 decided 13");
        CHECK(e && e->reading == "l_min" && e->value == 5 && e->axis[0] == 1, "start values");
        CHECK(t.Blind(), "blind");
        // Between on and off: stays blind.
        for (int w = 13; w < 18; w++)
            CHECK(!t.Add(Read(w, 15)), "between on and off %d", w);
        CHECK(!t.Add(Read(18, 25)) && !t.Add(Unread(19)) && !t.Add(Read(20, 25)), "end persisting");
        e = t.Add(Read(21, 25));
        CHECK(e && !e->start && e->t == 18 && e->decided_t == 22 && e->duration == 8 && e->since == 10 && e->note.empty(),
              "end t=18 decided 22 duration 8");
        CHECK(!t.Blind() && !t.Finish(), "open again, nothing to close");
    }
    {
        PassageTracker t(Thresholds());
        CHECK(!t.Add(Read(10, 5)) && !t.Add(Read(11, 5)) && !t.Add(Read(12, 15)) && !t.Add(Read(13, 5)) &&
                  !t.Add(Read(14, 5)),
              "short dip: no start");
        auto e = t.Add(Read(15, 5));
        CHECK(e && e->t == 13 && e->decided_t == 16, "start after the dip at 13");
    }
    {
        PassageTracker t(Thresholds());
        t.Add(Read(10, 5));
        t.Add(Read(11, 5));
        CHECK(!t.Add(Unread(12)), "unread does not interrupt");
        auto e = t.Add(Read(13, 5));
        CHECK(e && e->t == 10 && e->decided_t == 14, "start t=10 decided 14");
        t.Add(Read(14, 5));
        t.Add(Unread(15));
        e = t.Finish();
        CHECK(e && !e->start && e->t == 16 && e->decided_t == 16 && e->duration == 6 && e->since == 10 &&
                  e->note == "recording_end",
              "closed at the recording end");
        CHECK(!t.Blind() && !t.Finish(), "closed once");
    }
    {
        PassageTracker t(Thresholds());
        for (int w = 0; w < 3; w++)
            t.Add(Read(w, 5));
        auto e = t.Finish("detector_stopped");
        CHECK(e && e->note == "detector_stopped", "detector stopped note");
    }
    {
        PassageSettings s = Thresholds();
        s.has_thresholds = false;
        PassageTracker t(s);
        for (int w = 0; w < 20; w++)
            CHECK(!t.Add(Read(w, 0)), "no thresholds: no events");
        CHECK(!t.Finish(), "no thresholds: nothing to close");
    }
    {
        PassageSettings s = Thresholds();
        s.reading = "ratio";
        s.on = 0.1;
        s.off = 0.2;
        PassageTracker t(s);
        t.Add(Read(0, 5));
        t.Add(Read(1, 5));
        auto e = t.Add(Read(2, 5));
        CHECK(e && e->reading == "ratio" && e->value == 0.05, "ratio decides");
    }
    {
        PassageSettings s = Thresholds();
        s.on = 1e9;
        s.off = 2e9;
        PassageTracker t(s);
        t.Add(Read(0, 500));
        t.Add(Read(1, 500));
        CHECK(t.Add(Read(2, 500)).has_value(), "test recipe: every read window is blind");
    }
}
} // namespace

int main()
{
    TestEigen();
    TestReading();
    TestTracker();
    return FinishTests("passage");
}
