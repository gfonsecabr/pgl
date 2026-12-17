#pragma once

#include "algorithm/clustering.hpp"

/**
 * @file tukeydepth.hpp
 * @brief Tukey (half-plane) depth of a point set: the depth of a point, the
 *        depth regions, and the Tukey median.
 *
 * The depth of a point `q` with respect to a set `S` of `n` points is the
 * smallest number of points of `S` in a closed half-plane containing `q`.
 * Copies of one point count separately. The points of depth at least `k` form
 * a closed convex region, empty once `k` exceeds the largest depth; the Tukey
 * median is the centroid of the deepest nonempty region.
 *
 * The depth of one point comes from an exact sweep around it. Sort the
 * directions from a center `c` to the other points, and their opposites, by
 * angle. For a direction `w`, call `g(w)` the number of points strictly to the
 * left of the line through `c` along `w`. `g` changes only at those sorted
 * directions, and the open-half-plane counts the depth needs are the values of
 * `g` just past each of them, so one pass answers for every line through `c`.
 *
 * The regions come from a walk around the k-level (@ref detail::tukeyWalk): a
 * directed line turns once around, always through the k-th point counted from
 * its left, with the points to either side kept in two @ref DynamicConvexHull
 * and the next point it meets found as a tangent from its pivot. The half-plane
 * to the right of the line at each event bounds the region, and they are all
 * the bounds it needs. Collinear points reverse their order on the line at one
 * event, and only the shorter run beside the pivot is moved.
 *
 * The sweep also gives a slower, independent construction of the regions,
 * kept for the tests (@ref detail::tukeyCones). A point `x` has depth below `k`
 * exactly when some closed half-plane `H` whose boundary passes through a point
 * `p` of `S` misses `x` while fewer than `k` points lie outside it. The region
 * is therefore the intersection, over the distinct points `p`, of the cone of
 * directions from `p` that no such half-plane forbids: the polar of the set of
 * directions `w` from `p` with `g(w) < k`.
 *
 * Either way, every boundary line passes through two input points, so the
 * region is stored exactly in the input's own number type.
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <type_traits>
#include <utility>
#include <vector>


namespace pgl {

namespace detail {

template <class Container>
using tukey_input_point_t =
    std::remove_cvref_t<decltype(*std::begin(std::declval<const Container&>()))>;

/** @brief Point type of the region: the input's coordinates, without labels. */
template <class Container>
using tukey_point_t = Point<typename tukey_input_point_t<Container>::NumberType>;

/** @brief The distinct input points, lexicographically sorted, and how often each occurs. */
template <class PointType>
struct TukeyLocations {
    std::vector<PointType> points;
    std::vector<std::size_t> weights;
    std::size_t total = 0;
    std::size_t heaviest = 0;
};

template <class PointType, class Container>
[[nodiscard]] TukeyLocations<PointType> tukeyLocations(const Container& input) {
    std::vector<PointType> all;
    for (const auto& p : input) {
        all.emplace_back(p.x(), p.y());
    }
    std::sort(all.begin(), all.end(), [](const PointType& a, const PointType& b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
    TukeyLocations<PointType> result;
    result.total = all.size();
    for (std::size_t i = 0; i < all.size();) {
        std::size_t j = i + 1;
        while (j < all.size() && all[j] == all[i]) {
            ++j;
        }
        result.points.push_back(all[i]);
        result.weights.push_back(j - i);
        result.heaviest = std::max(result.heaviest, j - i);
        i = j;
    }
    return result;
}

/** @brief Whether every location lies on one line. */
template <class PointType>
[[nodiscard]] bool tukeyCollinear(const std::vector<PointType>& points) {
    for (std::size_t i = 2; i < points.size(); ++i) {
        if (orientationSign(points[0], points[1], points[i]) != 0) {
            return false;
        }
    }
    return true;
}

/**
 * @brief A direction `p - c` or `c - p` from a center `c`, `p` a location given
 *        by its index.
 */
struct TukeyDirection {
    std::uint32_t index = 0;
    bool negated = false;
};

/** @brief The shape of the cone a center contributes, see the file comment. */
enum class TukeyConeKind : std::uint8_t { plane, halfplane, wedge, ray, line, point };

/**
 * @brief A center's cone: the intersection of the closed half-planes to the
 *        right of the first `count` directions, each through the center.
 */
struct TukeyCone {
    TukeyConeKind kind = TukeyConeKind::plane;
    std::uint8_t count = 0;
    TukeyDirection directions[3];
};

/**
 * @brief The directions from a center to the locations and their opposites,
 *        sorted by angle and grouped by equal direction, with the left counts
 *        `g` the sweep needs.
 *
 * The groups are numbered counterclockwise from the positive x axis, and the
 * opposite of group `j` is group `j + size() / 2`, since negating every
 * direction maps the sorted cycle onto itself.
 */
template <class PointType, class Center>
class TukeyStar {
  public:
    TukeyStar(const Center& center, const TukeyLocations<PointType>& locations)
        : center_(center), filteredCenter_(filtered<SignCoordinate>(center)), points_(locations.points) {
        // Each point's direction, turned into [0, pi) if need be: sorting these
        // by cross product alone gives the first half of the cycle, and their
        // opposites, in the same order, the second.
        std::vector<TukeyDirection> directions;
        directions.reserve(points_.size());
        for (std::size_t i = 0; i < points_.size(); ++i) {
            if (points_[i].x() == center.x() && points_[i].y() == center.y()) {
                continue;
            }
            TukeyDirection d{static_cast<std::uint32_t>(i), false};
            d.negated = half(d) == 1;
            directions.push_back(d);
        }
        std::sort(directions.begin(), directions.end(),
                  [this](const TukeyDirection& a, const TukeyDirection& b) { return cross(a, b) > 0; });

        // Group equal directions; `ahead_[j]` counts the points lying exactly
        // along group j, and `ahead_[j + h]` those along its opposite.
        std::vector<std::size_t> behind;
        for (std::size_t i = 0; i < directions.size();) {
            std::size_t j = i;
            std::size_t ahead = 0, back = 0;
            while (j < directions.size() && cross(directions[i], directions[j]) == 0) {
                (directions[j].negated ? back : ahead) += locations.weights[directions[j].index];
                ++j;
            }
            groups_.push_back(directions[i]);
            ahead_.push_back(ahead);
            behind.push_back(back);
            i = j;
        }
        const std::size_t h = groups_.size();
        for (std::size_t j = 0; j < h; ++j) {
            TukeyDirection opposite = groups_[j];
            opposite.negated = !opposite.negated;
            groups_.push_back(opposite);
            ahead_.push_back(behind[j]);
        }

        // g at group j counts the points strictly between j and its opposite.
        const std::size_t m = groups_.size();
        const std::size_t half = m / 2;
        std::vector<std::size_t> prefix(2 * m + 1, 0);
        for (std::size_t t = 0; t < 2 * m; ++t) {
            prefix[t + 1] = prefix[t] + ahead_[t % m];
        }
        left_.resize(m);
        for (std::size_t j = 0; j < m; ++j) {
            left_[j] = prefix[j + half] - prefix[j + 1];
            // Just counterclockwise of group j, the points along its opposite
            // join the left side.
            mostOpen_ = std::max(mostOpen_, left_[j] + ahead_[(j + half) % m]);
        }
    }

    /** @brief Number of distinct directions. */
    [[nodiscard]] std::size_t size() const { return groups_.size(); }

    /** @brief Most points in an open half-plane bounded by a line through the center. */
    [[nodiscard]] std::size_t mostInOpenHalfplane() const { return mostOpen_; }

    /**
     * @brief The cone the center contributes to the region of depth at least
     *        `k`, for each `k` of `thresholds`, which must increase.
     *
     * Requires the locations not all to lie on one line through the center.
     * Starts from every direction forbidden and lifts them in decreasing order
     * of `g`, merging the gaps around each one lifted; a gap of at least half a
     * turn is what makes the cone more than the center.
     */
    [[nodiscard]] std::vector<TukeyCone> cones(const std::vector<std::size_t>& thresholds) const {
        const std::size_t m = groups_.size();
        std::vector<TukeyCone> result(thresholds.size());
        std::vector<std::uint32_t> order(m);
        for (std::size_t j = 0; j < m; ++j) {
            order[j] = static_cast<std::uint32_t>(j);
        }
        std::sort(order.begin(), order.end(),
                  [this](std::uint32_t a, std::uint32_t b) { return left_[a] > left_[b]; });

        std::vector<std::uint32_t> next(m), prev(m);
        for (std::size_t j = 0; j < m; ++j) {
            next[j] = static_cast<std::uint32_t>((j + 1) % m);
            prev[j] = static_cast<std::uint32_t>((j + m - 1) % m);
        }
        std::size_t remaining = m;
        std::uint32_t anyRemaining = 0;
        // Left ends of the gaps of at least half a turn: at most two.
        std::uint32_t big[2];
        std::size_t bigCount = 0;
        const auto dropBig = [&](std::uint32_t j) {
            for (std::size_t t = 0; t < bigCount; ++t) {
                if (big[t] == j) {
                    big[t] = big[--bigCount];
                    return;
                }
            }
        };

        std::size_t lifted = 0;
        for (std::size_t t = thresholds.size(); t-- > 0;) {
            const std::size_t k = thresholds[t];
            // A direction stays forbidden while g < k.
            while (lifted < m && left_[order[lifted]] >= k) {
                const std::uint32_t j = order[lifted++];
                --remaining;
                if (remaining == 0) {
                    bigCount = 0;
                    continue;
                }
                const std::uint32_t a = prev[j], b = next[j];
                next[a] = b;
                prev[b] = a;
                if (anyRemaining == j) {
                    anyRemaining = b;
                }
                dropBig(j);
                dropBig(a);
                if (remaining > 1 && halfTurnOrMore(a, b)) {
                    big[bigCount++] = a;
                }
            }

            TukeyCone& cone = result[t];
            if (remaining == 0) {
                cone.kind = TukeyConeKind::plane;
            } else if (remaining == 1) {
                cone = make(TukeyConeKind::halfplane, {anyRemaining});
            } else if (bigCount == 0) {
                cone.kind = TukeyConeKind::point;
            } else if (bigCount == 2) {
                cone = make(TukeyConeKind::line, {big[0], next[big[0]]});
            } else {
                const std::uint32_t a = big[0], b = next[a];
                if (crossSign(a, b) < 0) {
                    cone = make(TukeyConeKind::wedge, {a, b});
                } else {
                    // Exactly half a turn: the cone is a ray, and a forbidden
                    // direction strictly inside the other half pins its end.
                    cone = make(TukeyConeKind::ray, {a, b, next[b]});
                }
            }
        }
        return result;
    }

  private:
    // The center is an operand of every orientation sign the sort takes, so
    // it is converted for the floating-point filter once, as in sortAround.
    using SignCoordinate = orientation_coordinate_t<typename Center::NumberType, typename PointType::NumberType,
                                                    typename PointType::NumberType>;
    const Center& center_;
    decltype(filtered<SignCoordinate>(std::declval<const Center&>())) filteredCenter_;
    const std::vector<PointType>& points_;
    std::vector<TukeyDirection> groups_;
    std::vector<std::size_t> ahead_;
    std::vector<std::size_t> left_;
    std::size_t mostOpen_ = 0;

    // 0 for an angle in [0, pi), 1 for [pi, 2pi); compares coordinates only.
    [[nodiscard]] int half(const TukeyDirection& d) const {
        const PointType& p = points_[d.index];
        int sy = p.y() > center_.y() ? 1 : (p.y() < center_.y() ? -1 : 0);
        int sx = p.x() > center_.x() ? 1 : (p.x() < center_.x() ? -1 : 0);
        if (d.negated) {
            sy = -sy;
            sx = -sx;
        }
        return (sy > 0 || (sy == 0 && sx > 0)) ? 0 : 1;
    }

    [[nodiscard]] int cross(const TukeyDirection& a, const TukeyDirection& b) const {
        const int s = signOf(orientationSignOf(filteredCenter_, filtered<SignCoordinate>(points_[a.index]),
                                               filtered<SignCoordinate>(points_[b.index]))
                                 .value());
        return a.negated != b.negated ? -s : s;
    }

    [[nodiscard]] int crossSign(std::uint32_t a, std::uint32_t b) const {
        return cross(groups_[a], groups_[b]);
    }

    // Whether the counterclockwise turn from group a to group b, a != b, is at
    // least half a turn: two distinct groups with no cross product are opposite.
    [[nodiscard]] bool halfTurnOrMore(std::uint32_t a, std::uint32_t b) const {
        return crossSign(a, b) <= 0;
    }

    [[nodiscard]] TukeyCone make(TukeyConeKind kind, std::initializer_list<std::uint32_t> groups) const {
        TukeyCone cone;
        cone.kind = kind;
        for (std::uint32_t g : groups) {
            cone.directions[cone.count++] = groups_[g];
        }
        return cone;
    }
};

/**
 * @brief The closed half-plane to the right of a direction through a center:
 *        the left side of the opposite direction.
 */
template <class PointType>
[[nodiscard]] Halfplane<PointType> tukeyRightOf(const PointType& center, const PointType& point,
                                                bool negated) {
    return negated ? Halfplane<PointType>(center, point) : Halfplane<PointType>(point, center);
}

template <class PointType>
[[nodiscard]] HalfplaneIntersection<PointType> tukeyEmptyRegion() {
    HalfplaneIntersection<PointType> region(PointType(0, 0));
    region.insert(Halfplane<PointType>(PointType(1, 1), PointType(2, 1)));
    return region;
}

/** @brief Which of the sorted locations the k-th point from either end of the line is. */
template <class PointType>
[[nodiscard]] std::pair<std::size_t, std::size_t> tukeyLineRange(const TukeyLocations<PointType>& locations,
                                                                 std::size_t k) {
    const auto kth = [&](std::size_t rank) {
        std::size_t seen = 0;
        for (std::size_t i = 0; i < locations.points.size(); ++i) {
            seen += locations.weights[i];
            if (seen >= rank) {
                return i;
            }
        }
        return locations.points.size() - 1;
    };
    return {kth(k), kth(locations.total - k + 1)};
}

/**
 * @brief Region of depth at least `k` when the locations lie on one line:
 *        the points between the k-th from either end.
 */
template <class PointType>
[[nodiscard]] HalfplaneIntersection<PointType> tukeyLineRegion(const TukeyLocations<PointType>& locations,
                                                               std::size_t k) {
    const auto [lo, hi] = tukeyLineRange(locations, k);
    if (lo > hi) {
        return tukeyEmptyRegion<PointType>();
    }
    if (lo == hi) {
        return HalfplaneIntersection<PointType>(locations.points[lo]);
    }
    return HalfplaneIntersection<PointType>(Segment<PointType>(locations.points[lo], locations.points[hi]));
}

/**
 * @brief The point of `side` the line through `pivot` meets first as it turns
 *        counterclockwise, the nearest one if several lie on that line.
 *
 * The stored points must lie on one side of a line through `pivot`, so the
 * answer is the tangent vertex with every stored point to its left.
 *
 * Complexity: `O(log^2 n)`.
 */
template <class PointType>
[[nodiscard]] std::optional<PointType> tukeyFirstHit(const DynamicConvexHull<PointType>& side,
                                                     const PointType& pivot) {
    if (side.empty()) {
        return std::nullopt;
    }
    return side.tangentVertexCW(pivot);
}

/**
 * @brief Removes and returns the point of `side` farthest from `pivot` on the
 *        line through `pivot` and `through`, if the line holds one.
 *
 * The line must support the stored points. Its stored points lie on one ray
 * from `pivot`, along a hull edge whose nearer end is the tangent vertex, so
 * the farthest is that vertex or the next one.
 *
 * Complexity: `O(log^2 n)`.
 */
template <class PointType>
[[nodiscard]] std::optional<PointType> tukeyTakeFarthest(DynamicConvexHull<PointType>& side, const PointType& pivot,
                                                         const PointType& through) {
    if (side.empty()) {
        return std::nullopt;
    }
    PointType farthest = side.tangentVertexCW(pivot);
    if (orientationSign(pivot, through, farthest) != 0) {
        return std::nullopt;
    }
    if (side.hullSize() > 1) {
        const PointType next = side.vertex(side.index(farthest) + 1);
        if (orientationSign(pivot, through, next) == 0) {
            farthest = next;
        }
    }
    side.erase(farthest);
    return farthest;
}

/**
 * @brief Whether the direction `a0 -> a1` comes before `b0 -> b1` in the turn
 *        `(0, 2pi]` counterclockwise from the positive x axis.
 */
template <class PointType>
[[nodiscard]] bool tukeyTurnLess(const PointType& a0, const PointType& a1, const PointType& b0,
                                 const PointType& b1) {
    const auto cls = [](const PointType& s, const PointType& t) {
        if (t.y() != s.y()) {
            return t.y() > s.y() ? 0 : 2;
        }
        return t.x() < s.x() ? 1 : 3;
    };
    const int ca = cls(a0, a1), cb = cls(b0, b1);
    if (ca != cb) {
        return ca < cb;
    }
    return (ca == 0 || ca == 2) && crossSign(a0, a1, b0, b1) > 0;
}

/**
 * @brief The half-planes bounding the region of depth at least `k`, from a
 *        walk around the k-level.
 *
 * A directed line turns once around, always through the pivot, the location
 * holding the k-th point counted from its left: fewer than `k` points lie
 * strictly to its left, and at least `k` to its left or at the pivot. The
 * locations strictly to either side are kept in two dynamic hulls, and the line
 * next meets a location at a tangent from the pivot to one of them. The
 * half-plane to the right of the line at each such event bounds the region, and
 * between events the pivot turns less than half a turn, so together they are
 * the region.
 *
 * At an event the locations on the line reverse their order, the pivot's among
 * them. Only the shorter of the two runs beside the pivot changes side, so the
 * walk peels the locations off the line from the far ends of both runs in step,
 * by weight, until the shorter one is used up and the new pivot is known.
 *
 * The locations must not all be collinear, and `1 <= k <= n`.
 *
 * Complexity: `O(e log^2 n)` for `e` events and peeled locations. For distinct
 * points `e = O(n k^{1/3})`: lifting every point to `(x, y + eps |p|^2)` puts
 * the locations of each line on a convex arc and changes no other orientation,
 * and the walk over the lifted points, whose events are its `(k-1)`-edges
 * (Dey), meets at least as many events near each event of this one as this one
 * peels there. With repeated points, `e` is at most the number of incidences
 * between locations and the lines through two of them, `O(n^2)`.
 */
template <class PointType>
[[nodiscard]] std::vector<Halfplane<PointType>> tukeyWalk(const TukeyLocations<PointType>& locations,
                                                          std::size_t k) {
    const auto& points = locations.points;
    const auto weight = [&](const PointType& p) {
        const auto it = std::lower_bound(points.begin(), points.end(), p, [](const PointType& a, const PointType& b) {
            return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
        });
        return locations.weights[static_cast<std::size_t>(it - points.begin())];
    };

    // Start with the line along the positive x axis, turned infinitesimally
    // counterclockwise: points to its left are higher, or as high and further
    // left.
    std::vector<std::size_t> order(points.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
        order[i] = i;
    }
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return points[a].y() > points[b].y() || (points[a].y() == points[b].y() && points[a].x() < points[b].x());
    });
    std::size_t leftWeight = 0, at = 0;
    while (leftWeight + locations.weights[order[at]] < k) {
        leftWeight += locations.weights[order[at++]];
    }
    PointType pivot = points[order[at]];
    std::size_t pivotWeight = locations.weights[order[at]];
    std::vector<PointType> initial;
    for (std::size_t i = 0; i < at; ++i) {
        initial.push_back(points[order[i]]);
    }
    DynamicConvexHull<PointType> left(initial);
    initial.clear();
    for (std::size_t i = at + 1; i < order.size(); ++i) {
        initial.push_back(points[order[i]]);
    }
    DynamicConvexHull<PointType> right(initial);
    const PointType start = pivot;
    const std::size_t startLeft = leftWeight;

    std::vector<Halfplane<PointType>> halfplanes;
    PointType last0, last1;  // the last event's direction
    bool started = false;
    std::vector<PointType> takenLeft, takenRight, toLeft, toRight;
    for (;;) {
        // The line's forward ray meets the left side first at `ahead`, its
        // backward ray the right side at `behind`; whichever direction comes
        // first counterclockwise is the next event, and both when they agree.
        const auto ahead = tukeyFirstHit(left, pivot);
        const auto behind = tukeyFirstHit(right, pivot);
        PGL_ASSERT(ahead || behind);
        bool hitsLeft = ahead.has_value(), hitsRight = !hitsLeft;
        if (ahead && behind) {
            const int turn = signOf(crossSign(pivot, *ahead, *behind, pivot));
            hitsLeft = turn >= 0;
            hitsRight = turn <= 0;
        }
        const PointType from = hitsLeft ? pivot : *behind;
        const PointType to = hitsLeft ? *ahead : pivot;
        if (started && tukeyTurnLess(from, to, last0, last1)) {
            break;  // past a full turn
        }
        PGL_ASSERT(!started || tukeyTurnLess(last0, last1, from, to));
        started = true;
        last0 = from;
        last1 = to;
        // The closed half-plane to the right of from -> to.
        halfplanes.emplace_back(to, from);

        // Ordered from the left, the line's locations went: the left run from
        // its far end in, the pivot, the right run from its near end out. Now
        // they go the right run from its far end in, the pivot, the left run
        // from its near end out. Peel both runs from their far ends, keeping
        // the weights taken from each in step.
        const PointType through = hitsLeft ? *ahead : *behind;
        const std::size_t rank = k - leftWeight;  // of the k-th point within the pivot's copies
        takenLeft.clear();
        takenRight.clear();
        toLeft.clear();
        toRight.clear();
        std::size_t fromLeft = 0, fromRight = 0;
        const auto take = [&](DynamicConvexHull<PointType>& side, std::vector<PointType>& taken,
                              std::size_t& sum) {
            const auto q = tukeyTakeFarthest(side, pivot, through);
            if (!q) {
                return false;
            }
            taken.push_back(*q);
            sum += weight(*q);
            return true;
        };
        bool moreLeft = hitsLeft, moreRight = hitsRight;
        while (moreLeft && moreRight) {
            if (fromLeft <= fromRight) {
                moreLeft = take(left, takenLeft, fromLeft);
            } else {
                moreRight = take(right, takenRight, fromRight);
            }
        }
        std::optional<PointType> next;
        const auto append = [](std::vector<PointType>& into, const std::vector<PointType>& source,
                               std::size_t begin, std::size_t end) {
            into.insert(into.end(), source.begin() + static_cast<std::ptrdiff_t>(begin),
                        source.begin() + static_cast<std::ptrdiff_t>(end));
        };
        if (!moreLeft) {
            // The whole left run is known. The k-th point is the
            // (fromLeft + rank)-th of the reversed order.
            const std::size_t target = fromLeft + rank;
            while (moreRight && fromRight < target) {
                moreRight = take(right, takenRight, fromRight);
            }
            if (fromRight >= target) {
                next = takenRight.back();
                append(toLeft, takenRight, 0, takenRight.size() - 1);
                append(toRight, takenLeft, 0, takenLeft.size());
                toRight.push_back(pivot);
            } else if (target <= fromRight + pivotWeight) {
                append(toLeft, takenRight, 0, takenRight.size());
                append(toRight, takenLeft, 0, takenLeft.size());
            } else {
                // In the left run, this many points from its far end.
                const std::size_t farRank = fromRight + pivotWeight - rank + 1;
                std::size_t i = 0, sum = weight(takenLeft[0]);
                while (sum < farRank) {
                    sum += weight(takenLeft[++i]);
                }
                next = takenLeft[i];
                append(toRight, takenLeft, 0, i);
                append(toLeft, takenLeft, i + 1, takenLeft.size());
                append(toLeft, takenRight, 0, takenRight.size());
                toLeft.push_back(pivot);
            }
        } else {
            // The whole right run is known and weighs less than the left run,
            // so the k-th point is the pivot or in the left run, this many
            // points from its far end.
            const std::size_t farRank = fromRight + pivotWeight - rank + 1;
            while (moreLeft && fromLeft < farRank) {
                moreLeft = take(left, takenLeft, fromLeft);
            }
            if (fromLeft >= farRank) {
                next = takenLeft.back();
                append(toRight, takenLeft, 0, takenLeft.size() - 1);
                append(toLeft, takenRight, 0, takenRight.size());
                toLeft.push_back(pivot);
            } else {
                append(toLeft, takenRight, 0, takenRight.size());
                append(toRight, takenLeft, 0, takenLeft.size());
            }
        }
        leftWeight -= fromLeft;
        for (const PointType& q : toLeft) {
            left.insert(q);
            leftWeight += weight(q);
        }
        for (const PointType& q : toRight) {
            right.insert(q);
        }
        if (next) {
            pivot = *next;
            pivotWeight = weight(pivot);
        }
        PGL_ASSERT(leftWeight < k && k <= leftWeight + pivotWeight);
    }
    PGL_ASSERT(pivot == start && leftWeight == startLeft);
    return halfplanes;
}

/**
 * @brief The deepest region, by binary search over the depth with @ref
 *        tukeyWalk.
 *
 * `lo` must have a nonempty region and `hi` bound the largest depth.
 */
template <class PointType>
[[nodiscard]] HalfplaneIntersection<PointType> tukeyWalkDeepest(const TukeyLocations<PointType>& locations,
                                                                std::size_t lo, std::size_t hi) {
    HalfplaneIntersection<PointType> deepest(tukeyWalk(locations, lo));
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo + 1) / 2;
        HalfplaneIntersection<PointType> region(tukeyWalk(locations, mid));
        if (region.empty()) {
            hi = mid - 1;
        } else {
            lo = mid;
            deepest = std::move(region);
        }
    }
    return deepest;
}

/** @brief The region of the deepest points: the whole plane when there are none. */
template <class PointType>
[[nodiscard]] HalfplaneIntersection<PointType> tukeyDeepestRegion(const TukeyLocations<PointType>& locations) {
    const std::size_t n = locations.total;
    if (n == 0) {
        return HalfplaneIntersection<PointType>();
    }
    if (tukeyCollinear(locations.points)) {
        // Depth along the line is the smaller of the counts on either side.
        std::size_t lo = 1, hi = n;
        while (lo < hi) {
            const std::size_t mid = lo + (hi - lo + 1) / 2;
            const auto [a, b] = tukeyLineRange(locations, mid);
            if (a <= b) {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        return tukeyLineRegion(locations, lo);
    }
    // Some point has depth at least n/3 (the centerpoint theorem), and none
    // more than (n + w) / 2 for the heaviest multiplicity w: a line through it
    // missing the other points leaves at most half of them on one side.
    return tukeyWalkDeepest(locations, (n + 2) / 3, (n + locations.heaviest) / 2);
}

/**
 * @brief The cones of every location, at every threshold, for locations not
 *        all on one line, with the depth of each location.
 */
template <class PointType>
struct TukeyCones {
    std::vector<std::size_t> thresholds;
    std::vector<TukeyCone> cones;  // location-major
    std::vector<std::size_t> depths;

    [[nodiscard]] const TukeyCone& at(std::size_t location, std::size_t threshold) const {
        return cones[location * thresholds.size() + threshold];
    }
};

template <class PointType>
[[nodiscard]] TukeyCones<PointType> tukeyCones(const TukeyLocations<PointType>& locations,
                                               std::vector<std::size_t> thresholds) {
    TukeyCones<PointType> result;
    result.thresholds = std::move(thresholds);
    result.cones.reserve(locations.points.size() * result.thresholds.size());
    for (std::size_t i = 0; i < locations.points.size(); ++i) {
        const TukeyStar<PointType, PointType> star(locations.points[i], locations);
        result.depths.push_back(locations.total - star.mostInOpenHalfplane());
        const auto cones = star.cones(result.thresholds);
        result.cones.insert(result.cones.end(), cones.begin(), cones.end());
    }
    return result;
}

/**
 * @brief Region of depth at least the threshold numbered `t`, for locations not
 *        all on one line.
 */
template <class PointType>
[[nodiscard]] HalfplaneIntersection<PointType> tukeyRegionFromCones(const TukeyLocations<PointType>& locations,
                                                                    const TukeyCones<PointType>& cones,
                                                                    std::size_t t) {
    const std::size_t k = cones.thresholds[t];
    std::optional<std::size_t> pinned;
    std::vector<Halfplane<PointType>> halfplanes;
    for (std::size_t i = 0; i < locations.points.size(); ++i) {
        const TukeyCone& cone = cones.at(i, t);
        if (cone.kind == TukeyConeKind::point) {
            if (pinned) {
                return tukeyEmptyRegion<PointType>();  // two distinct points
            }
            pinned = i;
            continue;
        }
        for (std::size_t d = 0; d < cone.count; ++d) {
            const TukeyDirection& w = cone.directions[d];
            halfplanes.push_back(tukeyRightOf(locations.points[i], locations.points[w.index], w.negated));
        }
    }
    if (pinned) {
        // The region lies in {p}, and the other cones are exactly the test
        // that p itself is deep enough.
        return cones.depths[*pinned] >= k ? HalfplaneIntersection<PointType>(locations.points[*pinned])
                                          : tukeyEmptyRegion<PointType>();
    }
    return HalfplaneIntersection<PointType>(halfplanes);
}

}  // namespace detail

/**
 * @brief Returns the Tukey depth of a point with respect to a point set: the
 *        fewest points of the set in a closed half-plane containing it.
 *
 * Copies of one point count separately, and copies of @p query count for every
 * half-plane. Only orientation signs and coordinate comparisons are used, so the
 * result is exact for integer and rational coordinates.
 *
 * Complexity: @f$O(n \log n)@f$ time and @f$O(n)@f$ space, for the @f$n@f$
 * points of @p input.
 *
 * @tparam Container Range of `pgl::Point`.
 * @tparam QueryPoint A `pgl::Point`; its number type may differ from the input's.
 * @param input The point set.
 * @param query The point whose depth is measured.
 * @return The depth, between 0 and @f$n@f$.
 */
template <class Container, PointConcept QueryPoint>
[[nodiscard]] std::size_t tukeyDepth(const Container& input, const QueryPoint& query) {
    using InputPoint = detail::tukey_input_point_t<Container>;
    static_assert(PointConcept<InputPoint>, "tukeyDepth requires a container of pgl::Point values");
    using PointType = detail::tukey_point_t<Container>;
    const auto locations = detail::tukeyLocations<PointType>(input);
    const detail::TukeyStar<PointType, QueryPoint> star(query, locations);
    return locations.total - star.mostInOpenHalfplane();
}

/**
 * @brief Returns the region of points of Tukey depth at least @p k with respect
 *        to a point set.
 *
 * The region is closed and convex, and every boundary line passes through two
 * input points, so it is stored exactly over the input's number type; ask its
 * vertices for an exact `ResultNumber`, as with any @ref HalfplaneIntersection.
 * It is the whole plane for `k = 0`, the convex hull of the input for `k = 1`,
 * and empty for `k` above the largest depth; it may be a single point or a
 * segment. Copies of one point count separately.
 *
 * Complexity, for the @f$n@f$ points of @p input: @f$O(n k^{1/3} \log^2 n)@f$
 * time and @f$O(n k^{1/3})@f$ space when no point repeats;
 * @f$O(n^2 \log^2 n)@f$ time and @f$O(n^2)@f$ space otherwise.
 *
 * @tparam Container Range of `pgl::Point`.
 * @param input The point set.
 * @param k The depth.
 * @return The region, over the input's number type without labels.
 */
template <class Container>
[[nodiscard]] HalfplaneIntersection<detail::tukey_point_t<Container>> tukeyRegion(const Container& input,
                                                                                std::size_t k) {
    using InputPoint = detail::tukey_input_point_t<Container>;
    static_assert(PointConcept<InputPoint>, "tukeyRegion requires a container of pgl::Point values");
    using PointType = detail::tukey_point_t<Container>;
    if (k == 0) {
        return HalfplaneIntersection<PointType>();
    }
    const auto locations = detail::tukeyLocations<PointType>(input);
    if (k > locations.total) {
        return detail::tukeyEmptyRegion<PointType>();
    }
    if (detail::tukeyCollinear(locations.points)) {
        return detail::tukeyLineRegion(locations, k);
    }
    return HalfplaneIntersection<PointType>(detail::tukeyWalk(locations, k));
}

/**
 * @brief Returns the region of the deepest points of a point set: the points of
 *        Tukey depth at least that of every other point.
 *
 * The region is stored exactly over the input's number type, as for
 * `tukeyRegion(input, k)`. It may be a polygon, a segment or a single point,
 * and it is the whole plane for an empty input. Copies of one point count
 * separately.
 *
 * Complexity, for the @f$n@f$ points of @p input: @f$O(n^{4/3} \log^3 n)@f$
 * time and @f$O(n^{4/3})@f$ space when no point repeats;
 * @f$O(n^2 \log^3 n)@f$ time and @f$O(n^2)@f$ space otherwise.
 *
 * @tparam Container Range of `pgl::Point`.
 * @param input The point set.
 * @return The region, over the input's number type without labels.
 */
template <class Container>
[[nodiscard]] HalfplaneIntersection<detail::tukey_point_t<Container>> tukeyRegion(const Container& input) {
    using InputPoint = detail::tukey_input_point_t<Container>;
    static_assert(PointConcept<InputPoint>, "tukeyRegion requires a container of pgl::Point values");
    using PointType = detail::tukey_point_t<Container>;
    return detail::tukeyDeepestRegion(detail::tukeyLocations<PointType>(input));
}

/**
 * @brief Returns the Tukey median of a point set: the centroid of the region of
 *        its deepest points.
 *
 * The deepest region may be a polygon, a segment or a single point; the median
 * is the centroid of its area, its midpoint or the point. Its coordinates are
 * rational for rational input, so the default `ResultNumber` is exact.
 *
 * Complexity, for the @f$n@f$ points of @p input: @f$O(n^{4/3} \log^3 n)@f$
 * time and @f$O(n^{4/3})@f$ space when no point repeats;
 * @f$O(n^2 \log^3 n)@f$ time and @f$O(n^2)@f$ space otherwise.
 *
 * @tparam ResultNumber Coordinate type of the median.
 * @tparam Container Range of `pgl::Point`.
 * @param input The point set.
 * @pre @p input is not empty.
 * @return The median.
 */
template <class ResultNumber = void, class Container>
[[nodiscard]] auto tukeyMedian(const Container& input) {
    using InputPoint = detail::tukey_input_point_t<Container>;
    static_assert(PointConcept<InputPoint>, "tukeyMedian requires a container of pgl::Point values");
    using PointType = detail::tukey_point_t<Container>;
    using Number = typename PointType::NumberType;
    using Result = std::conditional_t<std::is_void_v<ResultNumber>, division_result_t<Number>, ResultNumber>;

    const auto locations = detail::tukeyLocations<PointType>(input);
    PGL_ASSERT(locations.total > 0);
    return detail::tukeyDeepestRegion(locations).template centroid<Result>();
}

}  // namespace pgl
