#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <algorithm>
#include <cstddef>
#include <list>
#include <random>
#include <type_traits>
#include <vector>

#include "pgl.hpp"

namespace {

using pgl::ERational;
using EPoint = pgl::Point<ERational>;

static_assert(std::is_same_v<decltype(pgl::tukeyDepth(std::declval<const std::vector<pgl::Point<int>>&>(),
                                                      pgl::Point<int>())),
                             std::size_t>);
static_assert(std::is_same_v<decltype(pgl::tukeyRegion(std::declval<const std::vector<pgl::Point<int, int>>&>(),
                                                       std::size_t{2})),
                             pgl::HalfplaneIntersection<pgl::Point<int>>>);
static_assert(std::is_same_v<decltype(pgl::tukeyRegion(std::declval<const std::vector<pgl::Point<int, int>>&>())),
                             pgl::HalfplaneIntersection<pgl::Point<int>>>);
static_assert(std::is_same_v<decltype(pgl::tukeyMedian(std::declval<const std::vector<pgl::Point<int>>&>())),
                             EPoint>);
static_assert(std::is_same_v<decltype(pgl::tukeyMedian<double>(std::declval<const std::vector<pgl::Point<int>>&>())),
                             pgl::Point<double>>);

// Depth by brute force: every closed half-plane through q is, up to points it
// gains, one just turned off a line through q and an input point; such a
// half-plane holds the copies of q, one open side of the line and one of the
// two rays of the line beyond q.
template <class PointType, class Query>
std::size_t bruteDepth(const std::vector<PointType>& points, const Query& q) {
    std::size_t copies = 0;
    std::vector<PointType> others;
    for (const auto& p : points) {
        if (EPoint(p) == EPoint(q)) {
            ++copies;
        } else {
            others.push_back(p);
        }
    }
    std::size_t best = points.size();
    for (const auto& p : others) {
        for (int side : {-1, 1}) {
            for (int ray : {-1, 1}) {
                std::size_t count = copies;
                for (const auto& r : others) {
                    const int o = pgl::detail::signOf(pgl::orientationSign(q, p, r));
                    if (o == side) {
                        ++count;
                    } else if (o == 0 && pgl::detail::signOf(pgl::dotSign(q, p, q, r)) == ray) {
                        ++count;
                    }
                }
                best = std::min(best, count);
            }
        }
    }
    return best;
}

template <class Number>
std::vector<pgl::Point<Number>> randomGrid(std::mt19937& rng, std::size_t n, int extent) {
    std::uniform_int_distribution<int> coordinate(0, extent);
    std::vector<pgl::Point<Number>> points;
    for (std::size_t i = 0; i < n; ++i) {
        points.emplace_back(Number(coordinate(rng)), Number(coordinate(rng)));
    }
    return points;
}

// Probe points on a grid three times finer than the input's, so that points
// strictly between input lines are tried as well.
std::vector<EPoint> probes(int extent) {
    std::vector<EPoint> result;
    for (int x = -1; x <= 3 * extent + 1; ++x) {
        for (int y = -1; y <= 3 * extent + 1; ++y) {
            result.emplace_back(ERational(x, 3), ERational(y, 3));
        }
    }
    return result;
}

template <class PointType>
std::size_t bruteMaxDepth(const std::vector<PointType>& points) {
    std::size_t k = 1;
    while (!pgl::tukeyRegion(points, k + 1).empty()) {
        ++k;
    }
    return k;
}

}  // namespace

TEST_CASE("tukeyDepth on small examples") {
    using P = pgl::Point<int>;
    const std::vector<P> square{{0, 0}, {2, 0}, {2, 2}, {0, 2}};
    CHECK(pgl::tukeyDepth(square, P(1, 1)) == 2);
    CHECK(pgl::tukeyDepth(square, P(0, 0)) == 1);
    CHECK(pgl::tukeyDepth(square, P(1, 0)) == 1);
    CHECK(pgl::tukeyDepth(square, P(3, 1)) == 0);
    CHECK(pgl::tukeyDepth(square, EPoint(ERational(1, 2), ERational(1, 3))) == 1);

    const std::vector<P> none;
    CHECK(pgl::tukeyDepth(none, P(0, 0)) == 0);

    const std::vector<P> copies{{1, 1}, {1, 1}, {1, 1}};
    CHECK(pgl::tukeyDepth(copies, P(1, 1)) == 3);
    CHECK(pgl::tukeyDepth(copies, P(0, 1)) == 0);

    const std::list<P> line{{0, 0}, {1, 1}, {2, 2}, {3, 3}, {4, 4}};
    CHECK(pgl::tukeyDepth(line, P(2, 2)) == 3);
    CHECK(pgl::tukeyDepth(line, P(1, 1)) == 2);
    CHECK(pgl::tukeyDepth(line, P(2, 1)) == 0);
}

TEST_CASE_TEMPLATE("tukeyDepth matches brute force on degenerate point sets", Number, int, long long, ERational) {
    std::mt19937 rng(7);
    for (int round = 0; round < 40; ++round) {
        const int extent = 2 + round % 4;
        const auto points = randomGrid<Number>(rng, 1 + static_cast<std::size_t>(round % 13), extent);
        for (const auto& q : probes(extent)) {
            CHECK(pgl::tukeyDepth(points, q) == bruteDepth(points, q));
        }
    }
}

TEST_CASE("tukeyRegion at the extremes") {
    using P = pgl::Point<int>;
    const std::vector<P> points{{0, 0}, {4, 0}, {0, 4}, {1, 1}};
    CHECK(pgl::tukeyRegion(points, 0).isPlane());
    CHECK(pgl::tukeyRegion(points, 5).empty());
    const auto hull = pgl::tukeyRegion(points, 1);
    CHECK(hull.contains(P(0, 4)));
    CHECK(hull.contains(P(2, 2)));
    CHECK_FALSE(hull.contains(P(3, 3)));

    const std::vector<P> none;
    CHECK(pgl::tukeyRegion(none, 1).empty());
}

TEST_CASE("tukeyRegion degenerates to a point or a segment") {
    using P = pgl::Point<int>;
    const std::vector<P> square{{0, 0}, {2, 0}, {2, 2}, {0, 2}};
    const auto center = pgl::tukeyRegion(square, 2);
    REQUIRE(center.isPoint());
    CHECK(*center.getIfPoint() == EPoint(1, 1));
    CHECK(pgl::tukeyRegion(square, 3).empty());

    const std::vector<P> line{{0, 0}, {2, 1}, {4, 2}, {6, 3}};
    const auto middle = pgl::tukeyRegion(line, 2);
    REQUIRE(middle.isSegment());
    CHECK(middle.contains(P(2, 1)));
    CHECK(middle.contains(P(4, 2)));
    CHECK_FALSE(middle.contains(P(0, 0)));
    CHECK(pgl::tukeyRegion(line, 3).empty());
}

TEST_CASE_TEMPLATE("tukeyRegion holds exactly the deep enough points", Number, int, ERational) {
    std::mt19937 rng(11);
    for (int round = 0; round < 30; ++round) {
        const int extent = 2 + round % 4;
        const auto points = randomGrid<Number>(rng, 1 + static_cast<std::size_t>(round % 12), extent);
        const auto grid = probes(extent);
        std::vector<std::size_t> depth;
        for (const auto& q : grid) {
            depth.push_back(bruteDepth(points, q));
        }
        for (std::size_t k = 1; k <= points.size() / 2 + 2; ++k) {
            const auto region = pgl::tukeyRegion(points, k);
            for (std::size_t i = 0; i < grid.size(); ++i) {
                CHECK(region.contains(grid[i]) == (depth[i] >= k));
            }
            if (!region.empty()) {
                for (const auto& v : region.template vertices<ERational>()) {
                    CHECK(bruteDepth(points, v) >= k);
                }
            }
        }
    }
}

TEST_CASE("tukeyRegion's walk agrees with the cones") {
    std::mt19937 rng(19);
    const auto compare = [](const auto& points) {
        const auto locations = pgl::detail::tukeyLocations<pgl::Point<int>>(points);
        if (pgl::detail::tukeyCollinear(locations.points)) {
            return;
        }
        for (std::size_t k = 1; k <= points.size(); ++k) {
            const pgl::HalfplaneIntersection<pgl::Point<int>> walked(pgl::detail::tukeyWalk(locations, k));
            const auto cones = pgl::detail::tukeyCones(locations, {k});
            const auto expected = pgl::detail::tukeyRegionFromCones(locations, cones, 0);
            CHECK(walked.empty() == expected.empty());
            if (!expected.empty()) {
                CHECK(walked.samePointSet(expected));
            }
        }
    };
    // General position.
    for (std::size_t n : {3, 4, 5, 8, 13, 40, 90}) {
        for (int round = 0; round < 4; ++round) {
            compare(randomGrid<int>(rng, n, 1 << 20));
        }
    }
    // Many collinear points, with and without repeats.
    for (int round = 0; round < 300; ++round) {
        const int extent = 1 + round % 5;
        compare(randomGrid<int>(rng, 3 + static_cast<std::size_t>(round % 30), extent));
    }
    for (int extent : {2, 3, 4, 6}) {
        std::vector<pgl::Point<int>> grid;
        for (int x = 0; x <= extent; ++x) {
            for (int y = 0; y <= extent; ++y) {
                grid.emplace_back(x, y);
            }
        }
        compare(grid);
    }
}

TEST_CASE("tukeyRegion without a depth on small examples") {
    using P = pgl::Point<int>;
    CHECK(pgl::tukeyRegion(std::vector<P>{}).isPlane());
    const auto single = pgl::tukeyRegion(std::vector<P>{{3, 5}, {3, 5}});
    REQUIRE(single.isPoint());
    CHECK(*single.getIfPoint() == EPoint(3, 5));
    const auto center = pgl::tukeyRegion(std::vector<P>{{0, 0}, {2, 0}, {2, 2}, {0, 2}});
    REQUIRE(center.isPoint());
    CHECK(*center.getIfPoint() == EPoint(1, 1));
    const auto middle = pgl::tukeyRegion(std::vector<P>{{0, 0}, {2, 1}, {4, 2}, {6, 3}});
    REQUIRE(middle.isSegment());
    CHECK(middle.samePointSet(pgl::HalfplaneIntersection<P>(pgl::Segment<P>(P(2, 1), P(4, 2)))));
    const auto triangle = pgl::tukeyRegion(std::vector<P>{{0, 0}, {4, 0}, {0, 4}});
    CHECK(triangle.samePointSet(pgl::tukeyRegion(std::vector<P>{{0, 0}, {4, 0}, {0, 4}}, 1)));
}

TEST_CASE_TEMPLATE("tukeyRegion without a depth is the deepest region", Number, int, ERational) {
    std::mt19937 rng(23);
    for (int round = 0; round < 80; ++round) {
        const int extent = 1 + round % 7;
        const auto points = randomGrid<Number>(rng, 1 + static_cast<std::size_t>(round % 30), extent);
        const std::size_t k = bruteMaxDepth(points);
        const auto deepest = pgl::tukeyRegion(points);
        CHECK_FALSE(deepest.empty());
        CHECK(deepest.samePointSet(pgl::tukeyRegion(points, k)));
    }
}

TEST_CASE("tukeyMedian on small examples") {
    using P = pgl::Point<int>;
    CHECK(pgl::tukeyMedian(std::vector<P>{{0, 0}, {2, 0}, {2, 2}, {0, 2}}) == EPoint(1, 1));
    CHECK(pgl::tukeyMedian(std::vector<P>{{0, 0}, {4, 0}, {0, 4}}) ==
          EPoint(ERational(4, 3), ERational(4, 3)));
    CHECK(pgl::tukeyMedian(std::vector<P>{{3, 5}}) == EPoint(3, 5));
    CHECK(pgl::tukeyMedian(std::vector<P>{{3, 5}, {3, 5}, {0, 0}}) == EPoint(3, 5));
    CHECK(pgl::tukeyMedian(std::vector<P>{{0, 0}, {2, 1}, {4, 2}, {6, 3}}) == EPoint(3, ERational(3, 2)));
    CHECK(pgl::tukeyMedian(std::vector<P>{{0, 0}, {2, 1}, {4, 2}}) == EPoint(2, 1));
    CHECK(pgl::tukeyMedian<double>(std::vector<P>{{0, 0}, {2, 0}, {2, 2}, {0, 2}}) == pgl::Point<double>(1, 1));
}

TEST_CASE_TEMPLATE("tukeyMedian is the centroid of the deepest region", Number, int, ERational) {
    std::mt19937 rng(13);
    for (int round = 0; round < 60; ++round) {
        const int extent = 2 + round % 6;
        const auto points = randomGrid<Number>(rng, 1 + static_cast<std::size_t>(round % 25), extent);
        const std::size_t k = bruteMaxDepth(points);
        const auto median = pgl::tukeyMedian(points);
        CHECK(median == pgl::tukeyRegion(points, k).template centroid<ERational>());
        CHECK(bruteDepth(points, median) == k);
    }
}

TEST_CASE("tukeyMedian on larger random sets") {
    std::mt19937 rng(17);
    for (std::size_t n : {50, 120, 300}) {
        const auto points = randomGrid<int>(rng, n, 1000);
        const auto median = pgl::tukeyMedian(points);
        const std::size_t k = pgl::tukeyDepth(points, median);
        CHECK(k * 3 >= n);
        CHECK(pgl::tukeyRegion(points, k + 1).empty());
        CHECK(median == pgl::tukeyRegion(points, k).centroid());
    }
}
