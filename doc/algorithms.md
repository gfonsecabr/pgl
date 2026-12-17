<!-- AUTO-GENERATED from doc/raw/algorithms.md by doc/raw/doxylink.py — do not edit; edit the raw version and regenerate. -->

<img align="left" src="figures/logo.png" width="23%"/>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figures/logotextdark.svg"/>
  <img alt="Pangolin: Plane Geometry Library" src="figures/logotext.svg" width="65%"/>
</picture>

[![Tests](https://github.com/gfonsecabr/pgl/actions/workflows/tests.yml/badge.svg)](https://github.com/gfonsecabr/pgl/actions/workflows/tests.yml)
[![Standard](https://img.shields.io/badge/C%2B%2B-20/23/26-rgb(10,66,158).svg)](https://en.wikipedia.org/wiki/C%2B%2B#Standardization)
[![License](https://img.shields.io/badge/license-MIT-rgb(216,134,42).svg)](https://opensource.org/licenses/MIT)
[![Benchmarks](https://img.shields.io/badge/benchmarks-online-rgb(21,153,135).svg)](https://gfonsecabr.github.io/pgl/benchmarks/index.html)

<br/>

## Algorithms

- [Intersection of Line Segments](#intersection-of-line-segments) reports the intersecting, crossing or overlapping pairs of segments.
- [Convex hull](#convex-hull) and convex layers of a point set.
- [Smallest enclosing disk](#smallest-enclosing-disk) of a point set or a convex polygon.
- [Closest pair of points](#closest-pair-of-points) of a point set.
- [Voronoi and power diagrams](#voronoi-and-power-diagrams) of points or disks, including farthest-point and higher-order diagrams.
- [Clustering](#clustering) partitions a point set by spacing, proximity, diameter or k-means.
- [Tukey depth](#tukey-depth) of a point, the depth regions and the Tukey median of a point set.
- [Sorting points](#sorting-points) lexicographically, around a center, or along a Hilbert curve.
- [Empty polygons](#empty-polygons) enumerates the empty triangles and quadrilaterals of a point set, and finds its largest empty convex polygon.
- [Polyominoes](#polyominoes) enumerates the free polyominoes of given sizes.
- [Visibility](#visibility) builds visibility graphs inside polygons and triangulations.
- [Boolean Operations, Minkowski Sum and Erosion](#boolean-operations-minkowski-sum-and-erosion) points to their documentation among the shape methods.

### Intersection of Line Segments

Given a container of $n$ line segments, we provide several functions to compute their intersections and crossings.

- [`findIntersections(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#adcd493466342b027a48fe7bf0718434b "Finds all intersecting segment pairs.") returns all intersecting pairs of segments from the container `V`. It runs in $O((n+k) \log n)$ time where $n$ is the input size and $k$ is the output size.

- [`findCrossings(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#abf691f267558aaeea543045e723d292e "Finds all proper crossing segment pairs.") returns all crossing pairs of segments from the container `V`. It runs in $O((n+k) \log n)$ time where $n$ is the input size and $k$ is the output size.

- [`findInteriorIntersections(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#afa45af9bbf50aeb1be08b8eabcae4679 "Finds all segment pairs whose relative interiors intersect.") returns all pairs of segments from the container `V` whose interiors intersect, as `interiorsIntersect` defines it: pairs that cross and pairs that overlap along a segment of positive length. It runs in $O((n+k) \log n)$ time where $n$ is the input size and $k$ is the output size.

- [`detectIntersections(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#adea0ebb84e7d7ada3ae27ae23ea116bc "Detects whether any two segments intersect.") returns true if there are two intersecting segments in the container `V` in $O(n \log n)$ time.

- [`detectCrossings(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ade9af54c89044d728daf207e9c534759 "Detects whether any two segments properly cross.") returns true if there are two crossing segments in the container `V` in $O(n \log n)$ time.

- [`detectInteriorIntersections(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a33953e6d8ed9058ea92baf93e65e47cc "Detects whether the relative interiors of any two segments intersect.") returns true if the interiors of two segments in the container `V` intersect in $O(n \log n)$ time.

The pair-returning functions all keep the input segment type, labels on the segments and on their points included, which is the usual way to recover which input a reported pair came from.

These functions use the same predicate conventions documented in
[Predicates](shape_methods.md#predicates).

### Convex hull

- [`convexHull(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a3999bfdf73609b7ec708a4882fcaea2f "Computes the convex hull of a point container.") returns the convex hull vertices in ccw order starting from the smallest (leftmost) point. Complexity $O(n \log n)$ for $n$ input points.

- [`convexHullExtended(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ace788332cf5ee8db888decfb08383cda "Computes the convex hull of a point container.") returns the convex hull points in ccw order including vertices and points on edge interiors, starting from the smallest (leftmost) point. If all points are collinear, each is listed once, in lexicographic order. Complexity $O(n \log n)$ for $n$ input points.

- [`convexLayers(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a86d5e5dccfd4f3c5b084f9bf3135e8cb "Computes the convex layers of a point container.") returns the convex layers of `V`, outermost first: each layer is every remaining point on the boundary of the convex hull of the points not in an earlier layer, in the order [`convexHullExtended`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ace788332cf5ee8db888decfb08383cda "Computes the convex hull of a point container.") gives. Complexity $O(n \log n + nL)$ for $n$ input points and $L$ layers.

### Smallest enclosing disk

- [`smallestEnclosingDisk(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac8734297c4d99750062ee028e743d0d0 "Computes the smallest closed disk containing a set of points.") returns the unique smallest closed disk containing every point in the non-empty container `V`, in expected $O(n)$ time. Constructing a disk supported by two points divides coordinates by two, so all coordinates should be even when an integral type is used; otherwise integer division can truncate the result. The insertion order comes from a fixed seed, so the same input always yields the same disk; an overload accepts a random-bit generator as its second argument when the caller wants another order.

- [`Convex`](https://gfonsecabr.github.io/pgl/structpgl_1_1Convex.html "Closed convex polygon stored by its vertices.") offers the same computation as a method, since a disk containing the hull vertices contains the whole polygon: [`c.smallestEnclosingDisk()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Convex.html#ae185416c0a48808775876b8dfdf0fef3 "Returns the smallest closed disk containing the convex polygon.") returns the smallest disk containing the non-empty convex polygon `c`, and an overload takes a random-bit generator in place of the fixed default one. The disk keeps the coordinate number type and drops labels, with the same caveat about even integral coordinates.

### Closest pair of points

- [`closestPair(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a9d03d057595b9229d8cc245045ce4df4 "Computes a closest pair of points by divide and conquer.") returns a [`Segment`](https://gfonsecabr.github.io/pgl/structpgl_1_1Segment.html "Unoriented closed segment between two endpoints plus optional segment label.") joining two points of the container `V` at minimum distance from each other, in $O(n \log n)$ time. The container must hold at least two points; fewer is undefined behavior. The comparison is exact for integer coordinates. The returned segment keeps the input point type, labels included, and ties are broken arbitrarily.

### Voronoi and power diagrams

- [`voronoiDiagram(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#aeb98a9d64f98d4ae526d5ef3380ccdef "Computes the Voronoi diagram of a set of points.") returns the Voronoi diagram of the points in the container `V` as an unbounded [arrangement](data_structures.md), every face labeled with the one site that owns it. Complexity for $n$ sites in general position: the construction time of their Delaunay triangulation plus $O(n \log n)$.

- [`powerDiagram(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a919d0117ac634be589de6ab56049902b "Computes the power diagram of a set of disks.") is the same diagram for a container of disks, measuring a site by the power distance $|x - c|^2 - r^2$ instead of the squared distance. The cells are still convex polygons, but a disk that its neighbors swallow owns no cell at all and a disk's center may fall outside its own cell, neither of which a point can do; disks of equal radius give the Voronoi diagram of their centers. Complexity $O(n^3 \log n)$ for $n$ disks.

- [`farthestVoronoiDiagram(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a01c60abce6e81ebe1a135f58055623f1 "Computes the farthest-point Voronoi diagram of a set of points.") returns the farthest-point Voronoi diagram of the points in `V`, every face labeled with the one site *farthest* from it. Only a vertex of the convex hull owns a cell, a site the hull contains being strictly farthest nowhere, and every cell is unbounded, so the diagram is a tree of segments and rays with $O(h)$ of them for $h$ hull vertices. Complexity $O(n \log n + h^3)$.

- [`voronoiDiagram(V, k)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#aeb98a9d64f98d4ae526d5ef3380ccdef "Computes the Voronoi diagram of a set of points.") and [`powerDiagram(V, k)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a919d0117ac634be589de6ab56049902b "Computes the power diagram of a set of disks.") return the order-$k$ diagram instead: each face is labeled with the $k$ sites nearest to it, ordered by their position in `V`. The order must be between 1 and the number of sites. Cells that are empty never appear, so there are far fewer faces than $k$-element subsets.

- The labels are the elements of `V` themselves, so `diagram.label(diagram.locateFace(q))` lists the sites nearest to `q` — the one farthest from it, for [`farthestVoronoiDiagram`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a01c60abce6e81ebe1a135f58055623f1 "Computes the farthest-point Voronoi diagram of a set of points."). At a diagram edge or vertex the query ties, and `locateFace` picks one of the tied faces by its usual infinitesimal-perturbation rule; use `locateCell`, then inspect the incident faces, to recover every tied answer. The arrangement's edge labels are default-constructed and have no meaning.

### Clustering

Each function takes a container `V` of $n$ points and returns its clusters as a `std::vector<std::vector<Point>>`: a partition of `V`, every point copied with its label, the clusters largest first and the points of each in input order. Repeated points count separately, so a point appearing twice in `V` appears twice in the result. Squared distances are compared exactly for integer and rational coordinates, and ties between equally good partitions are broken arbitrarily.

- [`maximumSpacingClusters(V, k)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a6f53a8eee2f16fcacab20873be827ae0 "Partitions points into k clusters that are as far apart as possible.") returns the `k` clusters that maximize the smallest distance between points in different clusters, the partition single-linkage clustering reaches at `k` clusters. `k` must be between 1 and $n$. Complexity: the construction time of the Delaunay triangulation of `V` plus $O(n \log n)$.

- [`proximityClusters(V, r2)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a49e3e92cd33063c9269d7012eb7f00a6 "Partitions points into the clusters of points chained by short steps.") returns the connected components of the graph joining every two points at squared distance at most `r2`. Complexity: the construction time of the Delaunay triangulation of `V` plus $O(n \log n)$.

- [`minimumDiameterBipartition(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a5379faa2af2c954eb70c643392c9c304 "Splits points into two clusters minimizing the larger diameter.") returns two clusters minimizing the larger of their diameters; one cluster for a single point, none for an empty `V`. Complexity $O(n^2)$ time and $O(n)$ space.

- [`kMeansClustering(V, k)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a6c1a67eeeb2f0f5b3f07d6d5382148ba "Partitions points into k clusters by Lloyd's k-means iteration.") returns `k` non-empty clusters such that no point is strictly closer to another cluster's centroid than to its own: a fixed point of Lloyd's iteration from k-means++ seeding, which need not minimize the sum of squared distances to the centroids. `V` must hold at least `k` distinct points, and `k` must be at least 1. The seeding uses a fixed seed, so the same input always yields the same clusters; an overload takes a random-bit generator as its third argument. Floating-point coordinates are compared in their promoted floating-point type (`long double` for `double`), which rounds: the fixed point then holds only up to rounding, and the iteration also stops at the first round that fails to lower the computed sum of squared distances, keeping the partition before it. Complexity $O(nk)$ time per round; the number of rounds can be exponential in $n$.

### Tukey depth

The Tukey depth of a point `q` with respect to a container `V` of $n$ points is the fewest points of `V` in a closed half-plane containing `q`. Repeated points count separately. The functions use only exact sign tests on the input coordinates.

- [`tukeyDepth(V, q)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#afd237c37927d07053737f6da249f87ea "Returns the Tukey depth of a point with respect to a point set: the fewest points of the set in a closed half-plane containing it.") returns the depth of `q`, whose number type may differ from that of `V`. Complexity $O(n \log n)$.

- [`tukeyRegion(V, k)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a878e4f19e2e1bb8826558e11b861d9d4 "Returns the region of points of Tukey depth at least k with respect to a point set.") returns the points of depth at least `k` as a [`HalfplaneIntersection`](https://gfonsecabr.github.io/pgl/structpgl_1_1HalfplaneIntersection.html "Intersection of closed half-planes; convex but possibly unbounded or empty.") over the number type of `V`, without labels: the whole plane for `k = 0`, the convex hull of `V` for `k = 1`, and empty when `k` exceeds every depth. Every boundary line passes through two points of `V`. Complexity $O(n k^{1/3} \log^2 n)$ time and $O(n k^{1/3})$ space when no point of `V` repeats and $O(n^2 \log^2 n)$ time and $O(n^2)$ space otherwise.

- [`tukeyRegion(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a878e4f19e2e1bb8826558e11b861d9d4 "Returns the region of points of Tukey depth at least k with respect to a point set.") returns the deepest region: the points whose depth is the largest, as a [`HalfplaneIntersection`](https://gfonsecabr.github.io/pgl/structpgl_1_1HalfplaneIntersection.html "Intersection of closed half-planes; convex but possibly unbounded or empty.") like [`tukeyRegion(V, k)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a878e4f19e2e1bb8826558e11b861d9d4 "Returns the region of points of Tukey depth at least k with respect to a point set."). It may be a polygon, a segment or a point, and is the whole plane for an empty `V`. Complexity $O(n^{4/3} \log^3 n)$ time and $O(n^{4/3})$ space when no point of `V` repeats and $O(n^2 \log^3 n)$ time and $O(n^2)$ space otherwise.

- [`tukeyMedian<ResultNumber>(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac35d5443d209b3cd0a780a122a0d7024 "Returns the Tukey median of a point set: the centroid of the region of its deepest points.") returns the centroid of the deepest region, which may be a polygon, a segment or a point. `V` must not be empty. Complexity $O(n^{4/3} \log^3 n)$ time and $O(n^{4/3})$ space when no point of `V` repeats and $O(n^2 \log^3 n)$ time and $O(n^2)$ space otherwise.

### Sorting points

- [`sortPoints(points)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a337d89a430f1eaa7dcdb19286ca4b896 "Sorts points in place, lexicographically by (x, y).") reorders `points` in place lexicographically by $(x, y)$. Points sharing both coordinates tie, and which comes first is unspecified; labels do not break the tie. Complexity $O(n \log n)$ for $n$ points, and $O(n)$ for an integral coordinate type, which is radix sorted rather than compared.

- [`sortDistinctPoints(points)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a02c08dacc7b95a0081f1fb7484ebee8d "Sorts points in place lexicographically and drops the duplicates.") is [`sortPoints(points)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a337d89a430f1eaa7dcdb19286ca4b896 "Sorts points in place, lexicographically by (x, y).") followed by dropping the points whose coordinates repeat the one before, leaving the survivors distinct. Which of a run of coincident points survives, and with it which label, is unspecified.

- [`sortAround(points, p)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#aab7826153f78fb8c4468ad851564fd8f "Sorts points counterclockwise around a center point.") reorders `points` in place counterclockwise around the center `p`, starting from the lexicographically smallest point and breaking ties by putting farther points first. Points equal to `p` have no direction to sort by and end up last. When `p` lies strictly inside the convex hull of `points`, connecting the result in order traces a simple star-shaped polygon whose kernel contains `p`. Relies only on exact orientation and squared-distance comparisons. Complexity $O(n \log n)$ for $n$ points.

- [`sortAlong(points, d)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#af96458ee5c7d73cbc80a22f70af8c0a6 "Sorts points in place along a direction vector.") reorders `points` in place by increasing projection onto the direction `d`: a [`Point`](https://gfonsecabr.github.io/pgl/structpgl_1_1Point.html "Two-dimensional point with optional label payload.") read as a vector, or an [`OrientedSegment`](https://gfonsecabr.github.io/pgl/structpgl_1_1OrientedSegment.html "Directed segment preserving source-to-target order plus optional segment label."), [`OrientedLine`](https://gfonsecabr.github.io/pgl/structpgl_1_1OrientedLine.html "Directed infinite line with left/right side semantics plus optional line label.") or [`Ray`](https://gfonsecabr.github.io/pgl/structpgl_1_1Ray.html "Half-infinite line starting from one source point plus optional ray label."), whose direction runs from source to target. Points tied on a line perpendicular to `d` come in increasing order along `d` turned a quarter counterclockwise, so `d = (1, 0)` gives the lexicographic order of [`sortPoints`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a337d89a430f1eaa7dcdb19286ca4b896 "Sorts points in place, lexicographically by (x, y)."). Points sharing both coordinates tie, and which comes first is unspecified. `d` must not be the zero vector, nor a shape with equal source and target. Relies only on exact dot and cross product signs. Complexity $O(n \log n)$ for $n$ points.

- [`hilbertSort(points)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a57def78cd131e9c518e478cafe93e137 "Sorts points along a Hilbert space-filling curve.") reorders `points` in place along a Hilbert space-filling curve, so points close in the plane stay close in the sequence — a useful preprocessing step for incremental algorithms. Uses only coordinate comparisons (exact for integer coordinates).

### Empty polygons

A polygon is empty with respect to a container of points `V` when its vertices are points of `V` and no other point of `V` lies in the closed polygon. Degenerate polygons never count: no three vertices of a triangle are collinear, and no angle of a quadrilateral is straight. Quadrilaterals are simple but need not be convex. Coincident points of `V` count once, and a query point or segment endpoint is treated as a point of `V`. Each visit function calls `f` on every such polygon, once each, stopping as soon as `f` returns `true`, and returns whether it stopped. Below, $n$ is the number of points, $k$ the number of polygons visited, and $t$ the number of empty triangles.

- [`visitEmptyTriangles(V, p, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a332b8485233ead3a1bb68cc08c6bba84 "Visits every empty triangle of points with p as a vertex.") visits the empty triangles with vertex `p`, as [`Triangle`](https://gfonsecabr.github.io/pgl/structpgl_1_1Triangle.html "Closed triangle stored by three vertices."). Complexity $O(n \log n + k)$.

- [`visitEmptyTriangles(V, e, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a332b8485233ead3a1bb68cc08c6bba84 "Visits every empty triangle of points with p as a vertex.") visits the empty triangles with the edge `e`, a [`Segment`](https://gfonsecabr.github.io/pgl/structpgl_1_1Segment.html "Unoriented closed segment between two endpoints plus optional segment label.") or [`OrientedSegment`](https://gfonsecabr.github.io/pgl/structpgl_1_1OrientedSegment.html "Directed segment preserving source-to-target order plus optional segment label."). Complexity $O(n \log n)$.

- [`visitEmptyTriangles(V, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a332b8485233ead3a1bb68cc08c6bba84 "Visits every empty triangle of points with p as a vertex.") visits every empty triangle. Complexity $O(n^2 \log n + k)$.

- [`visitEmptyQuadrilaterals(V, p, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a212bed90adc856e341081caf56f4ed96 "Visits every empty quadrilateral of points with p as a vertex.") visits the empty quadrilaterals with vertex `p`, as [`Polygon`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html "Closed simple polygon stored by its vertices."). Complexity $O(n^2 \log n + t + k)$, with $t$ counting the empty triangles of `V` and `p`.

- [`visitEmptyQuadrilaterals(V, e, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a212bed90adc856e341081caf56f4ed96 "Visits every empty quadrilateral of points with p as a vertex.") visits the empty quadrilaterals for which the segment `e` is a diagonal lying inside them. Complexity $O(n \log n + k)$.

- [`visitEmptyQuadrilaterals(V, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a212bed90adc856e341081caf56f4ed96 "Visits every empty quadrilateral of points with p as a vertex.") visits every empty quadrilateral. Complexity $O(n^2 \log n + t + k)$.

- [`visitEmptyConvexQuadrilaterals(V, p, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac212cd56a26a28d25442cd461b1637f0 "Visits every empty convex quadrilateral of points with p as a vertex."), [`visitEmptyConvexQuadrilaterals(V, e, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac212cd56a26a28d25442cd461b1637f0 "Visits every empty convex quadrilateral of points with p as a vertex.") and [`visitEmptyConvexQuadrilaterals(V, f)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac212cd56a26a28d25442cd461b1637f0 "Visits every empty convex quadrilateral of points with p as a vertex.") visit the convex ones among them, as [`Convex`](https://gfonsecabr.github.io/pgl/structpgl_1_1Convex.html "Closed convex polygon stored by its vertices."). Complexity $O(n \log n + t + k)$ with $t$ counting the empty triangles with vertex `p`, $O(n \log n + k)$, and $O(n^2 \log n + t + k)$.

- [`findEmptyTriangles`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac541e0413961f391411afff9d36d4ee0 "Returns every empty triangle of points with p as a vertex."), [`findEmptyQuadrilaterals`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a16982e263323062570ae38926118c12e "Returns every empty quadrilateral of points with p as a vertex.") and [`findEmptyConvexQuadrilaterals`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a3dc3ad5fd96f1cd8aacb0e1301d5acb9 "Returns every empty convex quadrilateral of points with p as a vertex.") take the same arguments without `f` and return the same polygons in a `std::vector`.

- [`maximumAreaEmptyConvex(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a0890398871a63de505ef0dce272820f1 "Returns an empty convex polygon of points with the largest area.") returns an empty convex polygon of `V` with the largest area, as a [`Convex`](https://gfonsecabr.github.io/pgl/structpgl_1_1Convex.html "Closed convex polygon stored by its vertices."). When `V` has no three non-collinear points, it returns the longest empty segment instead. Complexity $O(n^3)$ time and $O(n^2)$ space.

- [`maximumVerticesEmptyConvex(V)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a58cc7c7046c01c535ce3aaa8b45d5096 "Returns an empty convex polygon of points with the most vertices.") does the same for the most vertices. Complexity $O(n^3)$ time and $O(n^2)$ space.

### Polyominoes

- [`polyominoes<T>(size)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a9008f6bc68cdaae01e41b0e572127a43 "Enumerates the free polyominoes of a given size as polygons.") returns one `Polygon<Point<T>>` per free polyomino of `size` cells (counted up to translation, rotation, and reflection). Each polygon traces the polyomino boundary with small non-negative integer coordinates and is normalized like any other [`Polygon`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html "Closed simple polygon stored by its vertices."). Polyominoes that enclose a hole (possible from seven cells onward) are omitted, since their boundary is not a simple polygon; [`polyominoRegions`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac6b73b7ed31a9544846662b7726f1fb3 "Enumerates the free polyominoes of a given size as regions.") below keeps them. `T` defaults to `int`.

- [`polyominoes<T>(n1, n2)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a9008f6bc68cdaae01e41b0e572127a43 "Enumerates the free polyominoes of a given size as polygons.") returns the free polyominoes of every size in `[n1, n2]`, smallest first.

- [`polyominoesUpTo<T>(n)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ab11fd9fab1a04d2a326acb61c619e822 "Enumerates the free polyominoes of every size from 1 to n.") returns the free polyominoes of every size from `1` to `n`, smallest first.

- [`polyominoRegions<T>(size)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac6b73b7ed31a9544846662b7726f1fb3 "Enumerates the free polyominoes of a given size as regions.") returns one `PolygonWithHoles<Point<T>>` per free polyomino of `size` cells, omitting **none** of them: a region represents an enclosed hole, so the counts are the full free-polyomino sequence (108 at size seven, where [`polyominoes`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a9008f6bc68cdaae01e41b0e572127a43 "Enumerates the free polyominoes of a given size as polygons.") returns 107, and 369 at size eight against 363). Each region has small non-negative integer coordinates, canonical rings, and area equal to the cell count.

  A hole may touch the outer boundary at a single point — two diagonally opposite cells pinch the hole shut against the outside, as in the smallest holed polyomino — which `PolygonWithHoles::isValid` accepts. Such a point is in the region but has no region interior around it.

- [`polyominoRegions<T>(n1, n2)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ac6b73b7ed31a9544846662b7726f1fb3 "Enumerates the free polyominoes of a given size as regions.") and [`polyominoRegionsUpTo<T>(n)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a9e59554fb52a45324cc9e7e558be8709 "Enumerates the free polyominoes of every size from 1 to n as regions.") mirror the two [`polyominoes`](https://gfonsecabr.github.io/pgl/namespacepgl.html#a9008f6bc68cdaae01e41b0e572127a43 "Enumerates the free polyominoes of a given size as polygons.") range overloads.

### Visibility

[`Polygon`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html "Closed simple polygon stored by its vertices."), [`PolygonWithHoles`](https://gfonsecabr.github.io/pgl/structpgl_1_1PolygonWithHoles.html "Closed region bounded by one outer simple polygon minus disjoint polygonal holes.") and [`Triangulation`](https://gfonsecabr.github.io/pgl/structpgl_1_1Triangulation.html "Triangulation whose connectivity may change and whose vertex set may grow.") each has 3 methods to compute visibility graphs, all returning a `Graph<PointType>` with the same vertex set. Sight is stopped by the boundary of the domain and, on a [`Triangulation`](https://gfonsecabr.github.io/pgl/structpgl_1_1Triangulation.html "Triangulation whose connectivity may change and whose vertex set may grow."), by every constrained edge as well, so [`poly.triangulation(walls).visibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a55c6ba6ed18502faa4cebbe7e15c60ae "Builds the constrained Delaunay triangulation of this polygon.") is visibility inside `poly` among the segment obstacles `walls`.

- [`visibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a2486c5f87a836c247d28fc5260e673be "Returns the visibility graph of the polygon vertices.") joins two vertices $a,b$ when the segment $ab$ is contained in the domain, possibly touching the boundary multiple times.

- [`clearVisibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a31ffed2f5e3df9aa9a682e410201b69c "Returns the clear visibility graph of the polygon vertices.") is the strict reading: the segment $ab$ must not intersect the boundary of the domain except at $a$ and $b$. Always a subgraph of `visibilityGraph()`. A degenerate polygon has no interior, so its vertices come back with no edges.

- [`reducedVisibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#add9e8b8ce20f931b5e84eb54f74e1e34 "Returns the reduced visibility graph of the polygon vertices.") is the subgraph of [`visibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a2486c5f87a836c247d28fc5260e673be "Returns the visibility graph of the polygon vertices.") that a shortest path can bend along: the edges tangent to the obstacles at both ends, where an edge $uv$ is tangent at $u$ when the walls incident to $u$ all lie in one closed half-plane of the line $uv$. What survives is the boundary edges and the bitangents between reflex corners. Routing between two points, vertices or not, requires adding them joined to everything they see, which is what [`visibleVertices(p)`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#aaf3c63e9821b14fdcdc0584f032d9c43 "The polygon vertices visible from query.") is for.

The same three classes answer the following queries for one query point $p$ in the region (possibly a vertex, but not necessarily).

- [`visibleVertices(p)`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#aaf3c63e9821b14fdcdc0584f032d9c43 "The polygon vertices visible from query.") returns the domain's vertices visible from $p$, under the convention of [`visibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a2486c5f87a836c247d28fc5260e673be "Returns the visibility graph of the polygon vertices."). This is what joins a query point to [`reducedVisibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#add9e8b8ce20f931b5e84eb54f74e1e34 "Returns the reduced visibility graph of the polygon vertices."):

  ```cpp
  auto graph = room.reducedVisibilityGraph();
  for (const Point &w : room.visibleVertices(source))
      graph.addEdge(source, w);          // and the same for the target
  auto path = graph.shortestPath(source, target,
                                 [](const Point &a, const Point &b) { return a.distance(b); });
  ```

- [`clearlyVisibleVertices(p)`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a3a42aa5a22262e155d7062ae83615ad1 "The polygon vertices clearly visible from query.") is the strict counterpart, under the convention of [`clearVisibilityGraph()`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a31ffed2f5e3df9aa9a682e410201b69c "Returns the clear visibility graph of the polygon vertices."): always a subset of [`visibleVertices(p)`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#aaf3c63e9821b14fdcdc0584f032d9c43 "The polygon vertices visible from query.").

  Both return the vertices counterclockwise around $p$ starting from the lexicographically smallest, as [`sortAround(points, p)`](https://gfonsecabr.github.io/pgl/namespacepgl.html#aab7826153f78fb8c4468ad851564fd8f "Sorts points counterclockwise around a center point.") orders them.

- [`regularizedVisiblePolygon(p)`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html#a9b5a5245f11a6874270912af605f1373 "The part of the polygon visible from query, regularized.") returns the *region* visible from $p$ — every point reachable by a segment that stays in the domain and crosses no wall. Star-shaped about $p$, hence simply connected, so one [`Polygon`](https://gfonsecabr.github.io/pgl/structpgl_1_1Polygon.html "Closed simple polygon stored by its vertices.") holds it however many holes or walls the domain has. *Regularized* means the closure of the interior, which drops the one-dimensional spikes grazing sight would add: a sightline running along a wall, or straight through a vertex into a part beyond that has no area, contributes nothing here, and what comes back always bounds area. A $p$ on the boundary is a vertex of the result.

  Its vertices are the domain's own together with the *window* ends where a sightline past a reflex corner lands on a farther edge. Those are ray-edge intersections and need division, so the result type is requested explicitly as everywhere else in the library: `regularizedVisiblePolygon<double>(p)` for a `Polygon<Point<double>>`, with the usual [default](shape_methods.md#other-methods-for-shapes). It is the only visibility method that constructs a coordinate.

All of them triangulate the domain once and then read visibility off the mesh.


### Boolean Operations, Minkowski Sum and Erosion

Boolean operations are documented in [`shape_methods.md`](shape_methods.md#boolean-operations). There is also the free function [`regularizedUnionOf`](https://gfonsecabr.github.io/pgl/namespacepgl.html#ae72efa38504e74942758d2d4fb78ffcd "The regularized union of arbitrarily many shapes, as a set of regions.") to compute the regularized union of multiple shapes at once.
Minkowski sum is documented in [`shape_methods.md`](shape_methods.md#minkowski-sum), and its dual, the Minkowski erosion, in [`shape_methods.md`](shape_methods.md#minkowski-erosion).
