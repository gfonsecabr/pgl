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

- `findIntersections(V)` returns all intersecting pairs of segments from the container `V`. It runs in $O((n+k) \log n)$ time where $n$ is the input size and $k$ is the output size.

- `findCrossings(V)` returns all crossing pairs of segments from the container `V`. It runs in $O((n+k) \log n)$ time where $n$ is the input size and $k$ is the output size.

- `findInteriorIntersections(V)` returns all pairs of segments from the container `V` whose interiors intersect, as `interiorsIntersect` defines it: pairs that cross and pairs that overlap along a segment of positive length. It runs in $O((n+k) \log n)$ time where $n$ is the input size and $k$ is the output size.

- `detectIntersections(V)` returns true if there are two intersecting segments in the container `V` in $O(n \log n)$ time.

- `detectCrossings(V)` returns true if there are two crossing segments in the container `V` in $O(n \log n)$ time.

- `detectInteriorIntersections(V)` returns true if the interiors of two segments in the container `V` intersect in $O(n \log n)$ time.

The pair-returning functions all keep the input segment type, labels on the segments and on their points included, which is the usual way to recover which input a reported pair came from.

These functions use the same predicate conventions documented in
[Predicates](shape_methods.md#predicates).

### Convex hull

- `convexHull(V)` returns the convex hull vertices in ccw order starting from the smallest (leftmost) point. Complexity $O(n \log n)$ for $n$ input points.

- `convexHullExtended(V)` returns the convex hull points in ccw order including vertices and points on edge interiors, starting from the smallest (leftmost) point. If all points are collinear, each is listed once, in lexicographic order. Complexity $O(n \log n)$ for $n$ input points.

- `convexLayers(V)` returns the convex layers of `V`, outermost first: each layer is every remaining point on the boundary of the convex hull of the points not in an earlier layer, in the order `convexHullExtended` gives. Complexity $O(n \log n + nL)$ for $n$ input points and $L$ layers.

### Smallest enclosing disk

- `smallestEnclosingDisk(V)` returns the unique smallest closed disk containing every point in the non-empty container `V`, in expected $O(n)$ time. Constructing a disk supported by two points divides coordinates by two, so all coordinates should be even when an integral type is used; otherwise integer division can truncate the result. The insertion order comes from a fixed seed, so the same input always yields the same disk; an overload accepts a random-bit generator as its second argument when the caller wants another order.

- `Convex` offers the same computation as a method, since a disk containing the hull vertices contains the whole polygon: `c.smallestEnclosingDisk()`{Convex} returns the smallest disk containing the non-empty convex polygon `c`, and an overload takes a random-bit generator in place of the fixed default one. The disk keeps the coordinate number type and drops labels, with the same caveat about even integral coordinates.

### Closest pair of points

- `closestPair(V)` returns a `Segment` joining two points of the container `V` at minimum distance from each other, in $O(n \log n)$ time. The container must hold at least two points; fewer is undefined behavior. The comparison is exact for integer coordinates. The returned segment keeps the input point type, labels included, and ties are broken arbitrarily.

### Voronoi and power diagrams

- `voronoiDiagram(V)` returns the Voronoi diagram of the points in the container `V` as an unbounded [arrangement](data_structures.md), every face labeled with the one site that owns it. Complexity for $n$ sites in general position: the construction time of their Delaunay triangulation plus $O(n \log n)$.

- `powerDiagram(V)` is the same diagram for a container of disks, measuring a site by the power distance $|x - c|^2 - r^2$ instead of the squared distance. The cells are still convex polygons, but a disk that its neighbors swallow owns no cell at all and a disk's center may fall outside its own cell, neither of which a point can do; disks of equal radius give the Voronoi diagram of their centers. Complexity $O(n^3 \log n)$ for $n$ disks.

- `farthestVoronoiDiagram(V)` returns the farthest-point Voronoi diagram of the points in `V`, every face labeled with the one site *farthest* from it. Only a vertex of the convex hull owns a cell, a site the hull contains being strictly farthest nowhere, and every cell is unbounded, so the diagram is a tree of segments and rays with $O(h)$ of them for $h$ hull vertices. Complexity $O(n \log n + h^3)$.

- `voronoiDiagram(V, k)` and `powerDiagram(V, k)` return the order-$k$ diagram instead: each face is labeled with the $k$ sites nearest to it, ordered by their position in `V`. The order must be between 1 and the number of sites. Cells that are empty never appear, so there are far fewer faces than $k$-element subsets.

- The labels are the elements of `V` themselves, so `diagram.label(diagram.locateFace(q))` lists the sites nearest to `q` — the one farthest from it, for `farthestVoronoiDiagram`. At a diagram edge or vertex the query ties, and `locateFace` picks one of the tied faces by its usual infinitesimal-perturbation rule; use `locateCell`, then inspect the incident faces, to recover every tied answer. The arrangement's edge labels are default-constructed and have no meaning.

### Clustering

Each function takes a container `V` of $n$ points and returns its clusters as a `std::vector<std::vector<Point>>`: a partition of `V`, every point copied with its label, the clusters largest first and the points of each in input order. Repeated points count separately, so a point appearing twice in `V` appears twice in the result. Squared distances are compared exactly for integer and rational coordinates, and ties between equally good partitions are broken arbitrarily.

- `maximumSpacingClusters(V, k)` returns the `k` clusters that maximize the smallest distance between points in different clusters, the partition single-linkage clustering reaches at `k` clusters. `k` must be between 1 and $n$. Complexity: the construction time of the Delaunay triangulation of `V` plus $O(n \log n)$.

- `proximityClusters(V, r2)` returns the connected components of the graph joining every two points at squared distance at most `r2`. Complexity: the construction time of the Delaunay triangulation of `V` plus $O(n \log n)$.

- `minimumDiameterBipartition(V)` returns two clusters minimizing the larger of their diameters; one cluster for a single point, none for an empty `V`. Complexity $O(n^2)$ time and $O(n)$ space.

- `kMeansClustering(V, k)` returns `k` non-empty clusters such that no point is strictly closer to another cluster's centroid than to its own: a fixed point of Lloyd's iteration from k-means++ seeding, which need not minimize the sum of squared distances to the centroids. `V` must hold at least `k` distinct points, and `k` must be at least 1. The seeding uses a fixed seed, so the same input always yields the same clusters; an overload takes a random-bit generator as its third argument. Floating-point coordinates are compared in their promoted floating-point type (`long double` for `double`), which rounds: the fixed point then holds only up to rounding, and the iteration also stops at the first round that fails to lower the computed sum of squared distances, keeping the partition before it. Complexity $O(nk)$ time per round; the number of rounds can be exponential in $n$.

### Tukey depth

The Tukey depth of a point `q` with respect to a container `V` of $n$ points is the fewest points of `V` in a closed half-plane containing `q`. Repeated points count separately. The functions use only exact sign tests on the input coordinates.

- `tukeyDepth(V, q)` returns the depth of `q`, whose number type may differ from that of `V`. Complexity $O(n \log n)$.

- `tukeyRegion(V, k)` returns the points of depth at least `k` as a `HalfplaneIntersection` over the number type of `V`, without labels: the whole plane for `k = 0`, the convex hull of `V` for `k = 1`, and empty when `k` exceeds every depth. Every boundary line passes through two points of `V`. Complexity $O(n k^{1/3} \log^2 n)$ time and $O(n k^{1/3})$ space when no point of `V` repeats and $O(n^2 \log^2 n)$ time and $O(n^2)$ space otherwise.

- `tukeyRegion(V)` returns the deepest region: the points whose depth is the largest, as a `HalfplaneIntersection` like `tukeyRegion(V, k)`. It may be a polygon, a segment or a point, and is the whole plane for an empty `V`. Complexity $O(n^{4/3} \log^3 n)$ time and $O(n^{4/3})$ space when no point of `V` repeats and $O(n^2 \log^3 n)$ time and $O(n^2)$ space otherwise.

- `tukeyMedian<ResultNumber>(V)` returns the centroid of the deepest region, which may be a polygon, a segment or a point. `V` must not be empty. Complexity $O(n^{4/3} \log^3 n)$ time and $O(n^{4/3})$ space when no point of `V` repeats and $O(n^2 \log^3 n)$ time and $O(n^2)$ space otherwise.

### Sorting points

- `sortPoints(points)` reorders `points` in place lexicographically by $(x, y)$. Points sharing both coordinates tie, and which comes first is unspecified; labels do not break the tie. Complexity $O(n \log n)$ for $n$ points, and $O(n)$ for an integral coordinate type, which is radix sorted rather than compared.

- `sortDistinctPoints(points)` is `sortPoints(points)` followed by dropping the points whose coordinates repeat the one before, leaving the survivors distinct. Which of a run of coincident points survives, and with it which label, is unspecified.

- `sortAround(points, p)` reorders `points` in place counterclockwise around the center `p`, starting from the lexicographically smallest point and breaking ties by putting farther points first. Points equal to `p` have no direction to sort by and end up last. When `p` lies strictly inside the convex hull of `points`, connecting the result in order traces a simple star-shaped polygon whose kernel contains `p`. Relies only on exact orientation and squared-distance comparisons. Complexity $O(n \log n)$ for $n$ points.

- `sortAlong(points, d)` reorders `points` in place by increasing projection onto the direction `d`: a `Point` read as a vector, or an `OrientedSegment`, `OrientedLine` or `Ray`, whose direction runs from source to target. Points tied on a line perpendicular to `d` come in increasing order along `d` turned a quarter counterclockwise, so `d = (1, 0)` gives the lexicographic order of `sortPoints`. Points sharing both coordinates tie, and which comes first is unspecified. `d` must not be the zero vector, nor a shape with equal source and target. Relies only on exact dot and cross product signs. Complexity $O(n \log n)$ for $n$ points.

- `hilbertSort(points)` reorders `points` in place along a Hilbert space-filling curve, so points close in the plane stay close in the sequence — a useful preprocessing step for incremental algorithms. Uses only coordinate comparisons (exact for integer coordinates).

### Empty polygons

A polygon is empty with respect to a container of points `V` when its vertices are points of `V` and no other point of `V` lies in the closed polygon. Degenerate polygons never count: no three vertices of a triangle are collinear, and no angle of a quadrilateral is straight. Quadrilaterals are simple but need not be convex. Coincident points of `V` count once, and a query point or segment endpoint is treated as a point of `V`. Each visit function calls `f` on every such polygon, once each, stopping as soon as `f` returns `true`, and returns whether it stopped. Below, $n$ is the number of points, $k$ the number of polygons visited, and $t$ the number of empty triangles.

- `visitEmptyTriangles(V, p, f)` visits the empty triangles with vertex `p`, as `Triangle`. Complexity $O(n \log n + k)$.

- `visitEmptyTriangles(V, e, f)` visits the empty triangles with the edge `e`, a `Segment` or `OrientedSegment`. Complexity $O(n \log n)$.

- `visitEmptyTriangles(V, f)` visits every empty triangle. Complexity $O(n^2 \log n + k)$.

- `visitEmptyQuadrilaterals(V, p, f)` visits the empty quadrilaterals with vertex `p`, as `Polygon`. Complexity $O(n^2 \log n + t + k)$, with $t$ counting the empty triangles of `V` and `p`.

- `visitEmptyQuadrilaterals(V, e, f)` visits the empty quadrilaterals for which the segment `e` is a diagonal lying inside them. Complexity $O(n \log n + k)$.

- `visitEmptyQuadrilaterals(V, f)` visits every empty quadrilateral. Complexity $O(n^2 \log n + t + k)$.

- `visitEmptyConvexQuadrilaterals(V, p, f)`, `visitEmptyConvexQuadrilaterals(V, e, f)` and `visitEmptyConvexQuadrilaterals(V, f)` visit the convex ones among them, as `Convex`. Complexity $O(n \log n + t + k)$ with $t$ counting the empty triangles with vertex `p`, $O(n \log n + k)$, and $O(n^2 \log n + t + k)$.

- `findEmptyTriangles`, `findEmptyQuadrilaterals` and `findEmptyConvexQuadrilaterals` take the same arguments without `f` and return the same polygons in a `std::vector`.

- `maximumAreaEmptyConvex(V)` returns an empty convex polygon of `V` with the largest area, as a `Convex`. When `V` has no three non-collinear points, it returns the longest empty segment instead. Complexity $O(n^3)$ time and $O(n^2)$ space.

- `maximumVerticesEmptyConvex(V)` does the same for the most vertices. Complexity $O(n^3)$ time and $O(n^2)$ space.

### Polyominoes

- `polyominoes<T>(size)` returns one `Polygon<Point<T>>` per free polyomino of `size` cells (counted up to translation, rotation, and reflection). Each polygon traces the polyomino boundary with small non-negative integer coordinates and is normalized like any other `Polygon`. Polyominoes that enclose a hole (possible from seven cells onward) are omitted, since their boundary is not a simple polygon; `polyominoRegions` below keeps them. `T` defaults to `int`.

- `polyominoes<T>(n1, n2)` returns the free polyominoes of every size in `[n1, n2]`, smallest first.

- `polyominoesUpTo<T>(n)` returns the free polyominoes of every size from `1` to `n`, smallest first.

- `polyominoRegions<T>(size)` returns one `PolygonWithHoles<Point<T>>` per free polyomino of `size` cells, omitting **none** of them: a region represents an enclosed hole, so the counts are the full free-polyomino sequence (108 at size seven, where `polyominoes` returns 107, and 369 at size eight against 363). Each region has small non-negative integer coordinates, canonical rings, and area equal to the cell count.

  A hole may touch the outer boundary at a single point — two diagonally opposite cells pinch the hole shut against the outside, as in the smallest holed polyomino — which `PolygonWithHoles::isValid` accepts. Such a point is in the region but has no region interior around it.

- `polyominoRegions<T>(n1, n2)` and `polyominoRegionsUpTo<T>(n)` mirror the two `polyominoes` range overloads.

### Visibility

`Polygon`, `PolygonWithHoles` and `Triangulation` each has 3 methods to compute visibility graphs, all returning a `Graph<PointType>` with the same vertex set. Sight is stopped by the boundary of the domain and, on a `Triangulation`, by every constrained edge as well, so `poly.triangulation(walls).visibilityGraph()`{Polygon} is visibility inside `poly` among the segment obstacles `walls`.

- `visibilityGraph()`{Polygon} joins two vertices $a,b$ when the segment $ab$ is contained in the domain, possibly touching the boundary multiple times.

- `clearVisibilityGraph()`{Polygon} is the strict reading: the segment $ab$ must not intersect the boundary of the domain except at $a$ and $b$. Always a subgraph of `visibilityGraph()`. A degenerate polygon has no interior, so its vertices come back with no edges.

- `reducedVisibilityGraph()`{Polygon} is the subgraph of `visibilityGraph()`{Polygon} that a shortest path can bend along: the edges tangent to the obstacles at both ends, where an edge $uv$ is tangent at $u$ when the walls incident to $u$ all lie in one closed half-plane of the line $uv$. What survives is the boundary edges and the bitangents between reflex corners. Routing between two points, vertices or not, requires adding them joined to everything they see, which is what `visibleVertices(p)`{Polygon} is for.

The same three classes answer the following queries for one query point $p$ in the region (possibly a vertex, but not necessarily).

- `visibleVertices(p)`{Polygon} returns the domain's vertices visible from $p$, under the convention of `visibilityGraph()`{Polygon}. This is what joins a query point to `reducedVisibilityGraph()`{Polygon}:

  ```cpp
  auto graph = room.reducedVisibilityGraph();
  for (const Point &w : room.visibleVertices(source))
      graph.addEdge(source, w);          // and the same for the target
  auto path = graph.shortestPath(source, target,
                                 [](const Point &a, const Point &b) { return a.distance(b); });
  ```

- `clearlyVisibleVertices(p)`{Polygon} is the strict counterpart, under the convention of `clearVisibilityGraph()`{Polygon}: always a subset of `visibleVertices(p)`{Polygon}.

  Both return the vertices counterclockwise around $p$ starting from the lexicographically smallest, as `sortAround(points, p)` orders them.

- `regularizedVisiblePolygon(p)`{Polygon} returns the *region* visible from $p$ — every point reachable by a segment that stays in the domain and crosses no wall. Star-shaped about $p$, hence simply connected, so one `Polygon` holds it however many holes or walls the domain has. *Regularized* means the closure of the interior, which drops the one-dimensional spikes grazing sight would add: a sightline running along a wall, or straight through a vertex into a part beyond that has no area, contributes nothing here, and what comes back always bounds area. A $p$ on the boundary is a vertex of the result.

  Its vertices are the domain's own together with the *window* ends where a sightline past a reflex corner lands on a farther edge. Those are ray-edge intersections and need division, so the result type is requested explicitly as everywhere else in the library: `regularizedVisiblePolygon<double>(p)` for a `Polygon<Point<double>>`, with the usual [default](shape_methods.md#other-methods-for-shapes). It is the only visibility method that constructs a coordinate.

All of them triangulate the domain once and then read visibility off the mesh.


### Boolean Operations, Minkowski Sum and Erosion

Boolean operations are documented in [`shape_methods.md`](shape_methods.md#boolean-operations). There is also the free function `regularizedUnionOf` to compute the regularized union of multiple shapes at once.
Minkowski sum is documented in [`shape_methods.md`](shape_methods.md#minkowski-sum), and its dual, the Minkowski erosion, in [`shape_methods.md`](shape_methods.md#minkowski-erosion).
