using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    public class TriangleTests
    {
        /// <summary>Random triangles; every 6th lies in a z plane (on a face of its bounds) and every 17th is degenerate (collinear).</summary>
        private static Triangle[] RandomTriangles(int n, int seed, double side = BvhTestData.Side)
        {
            var rng = new Random(seed);
            var t = new Triangle[n];
            double R() => (rng.NextDouble() - 0.5) * 40_000;
            for (int i = 0; i < n; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side;
                t[i] = new Triangle(x + R(), y + R(), z + R(), x + R(), y + R(), z + R(), x + R(), y + R(), z + R());
                if (i % 6 == 2) t[i].AZ = t[i].BZ = t[i].CZ = z;
                if (i % 17 == 9) { t[i].CX = 2 * t[i].BX - t[i].AX; t[i].CY = 2 * t[i].BY - t[i].AY; t[i].CZ = 2 * t[i].BZ - t[i].AZ; }
            }
            return t;
        }

        private static TestQuery[] Queries(Triangle[] tris, int count, int seed, double minR = 0, double maxR = 1e5) =>
            BvhTestData.RandomQueries(tris.Select(t => new Sphere4(t.AX, t.AY, t.AZ, 1000)).ToArray(), count, seed, minR, maxR);

        private static Triangle Scale(Triangle t, double k) =>
            new Triangle(t.AX * k, t.AY * k, t.AZ * k, t.BX * k, t.BY * k, t.BZ * k, t.CX * k, t.CY * k, t.CZ * k);

        [Theory]
        [InlineData(1, 1)]
        [InlineData(37, 4)]
        [InlineData(2000, 1)]
        [InlineData(2000, 4)]
        [InlineData(2000, 16)]
        public void FlatBvh_RandomTriangles_MatchesBruteForce(int n, int leafSize)
        {
            // Arrange
            var tris = RandomTriangles(n, n + leafSize);
            var queries = Queries(tris, 200, 7, minR: -2e4);
            var bvh = new FlatPrimitiveBvh<Triangle, TriangleOps> { LeafSize = leafSize };

            // Act
            bvh.Build(tris);
            var actual = PrimitiveHarness<Triangle, TriangleOps>.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(PrimitiveHarness<Triangle, TriangleOps>.BruteForce(tris, queries), o => o.WithStrictOrdering());
            actual.Pairs.Should().BeEmpty("triangles have no interior");
            actual.PointHits.Should().OnlyContain(h => h.Length == 0);
        }

        [Fact]
        public void DynamicTree_RandomCreateMoveDestroy_StaysValidAndMatchesBruteForce()
        {
            // Arrange
            var rng = new Random(11);
            var tree = new DynamicPrimitiveTree<Triangle, TriangleOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var live = new Dictionary<int, (int proxy, Triangle tri)>();
            var checkpoints = new List<(int validLeaves, int liveCount, Triangle[] tris, List<int> ids, TestQuery[] queries, QueryResults actual)>();
            int nextId = 0;

            // Act
            for (int step = 0; step < 4000; step++)
            {
                int op = rng.Next(10);
                if (op < 4 || live.Count < 10)
                {
                    var t = RandomTriangles(1, rng.Next())[0];
                    live[nextId] = (tree.CreateProxy(t, nextId), t);
                    nextId++;
                }
                else if (op < 8)
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    var (proxy, t) = live[key];
                    double dx = (rng.NextDouble() - 0.5) * 3e4;
                    t.AX += dx; t.BX += dx; t.CX += dx;
                    tree.MoveProxy(proxy, t);
                    live[key] = (proxy, t);
                }
                else
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    tree.DestroyProxy(live[key].proxy);
                    live.Remove(key);
                }
                if (step % 500 == 499)
                {
                    var ids = live.Keys.ToList();
                    var tris = ids.Select(k => live[k].tri).ToArray();
                    var queries = Queries(tris, 50, step);
                    checkpoints.Add((tree.Validate(), live.Count, tris, ids, queries, PrimitiveHarness<Triangle, TriangleOps>.Run(tree, queries)));
                }
            }

            // Assert
            foreach (var c in checkpoints)
            {
                c.validLeaves.Should().Be(c.liveCount);
                var expected = PrimitiveHarness<Triangle, TriangleOps>.BruteForce(c.tris, c.queries, pairs: false, nearest: false, ids: c.ids);
                c.actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            }
        }

        [Fact]
        public void TriangleOps_FollowsPrimitiveContract()
        {
            // Arrange
            var tris = RandomTriangles(150, 21);
            var queries = Queries(tris, 60, 22, minR: -2e4);

            // Act
            var errors = PrimitiveHarness<Triangle, TriangleOps>.CheckContract(tris, queries, 1e-6, Scale);

            // Assert
            errors.Should().BeEmpty();
        }

        [Fact]
        public void DistanceSq_MatchesExactRationalVoronoiRegions()
        {
            // Arrange: integer coordinates, so every vertex, edge and face region boundary is hit exactly by some points
            var rng = new Random(31);
            int Coord() => rng.Next(-12, 13);
            var cases = new List<(Triangle t, double x, double y, double z)>();
            while (cases.Count < 20_000)
            {
                var t = new Triangle(Coord(), Coord(), Coord(), Coord(), Coord(), Coord(), Coord(), Coord(), Coord());
                if (!t.IsValid) continue;
                for (int k = 0; k < 20; k++) cases.Add((t, Coord(), Coord(), Coord()));
            }

            // Act
            var errors = cases.Select(c => (c, expected: ExactDistanceSq(c.t, c.x, c.y, c.z), actual: c.t.DistanceSq(c.x, c.y, c.z)))
                .Where(r => Math.Abs(r.actual - r.expected) > 1e-12 * Math.Max(1, r.expected))
                .Take(10).ToList();

            // Assert
            errors.Should().BeEmpty();
        }

        [Fact]
        public void WatertightRay_ThroughSharedEdgesAndVerticesOfAMesh_NeverMisses()
        {
            // Arrange: a 16 x 16 heightfield of two triangles per cell; rays from above aimed exactly at edge midpoints and vertices
            const int K = 16;
            var rng = new Random(41);
            var h = new double[K + 1, K + 1];
            for (int i = 0; i <= K; i++) for (int j = 0; j <= K; j++) h[i, j] = rng.Next(0, 4);
            var tris = new List<Triangle>();
            for (int i = 0; i < K; i++)
                for (int j = 0; j < K; j++)
                {
                    tris.Add(new Triangle(i, j, h[i, j], i + 1, j, h[i + 1, j], i + 1, j + 1, h[i + 1, j + 1]));
                    tris.Add(new Triangle(i, j, h[i, j], i + 1, j + 1, h[i + 1, j + 1], i, j + 1, h[i, j + 1]));
                }
            var bvh = new FlatPrimitiveBvh<Triangle, TriangleOps> { LeafSize = 1 };
            bvh.Build(tris.ToArray());
            var misses = new List<(double x, double y, double z)>();

            // Act
            for (int i = 1; i < K; i++)
                for (int j = 1; j < K; j++)
                    foreach (var (x, y, z) in new[]
                    {
                        ((double)i, (double)j, h[i, j]),
                        (i + 0.5, j, 0.5 * (h[i, j] + h[i + 1, j])),
                        (i, j + 0.5, 0.5 * (h[i, j] + h[i, j + 1])),
                        (i + 0.5, j + 0.5, 0.5 * (h[i, j] + h[i + 1, j + 1])),
                    })
                        foreach (var (dx, dy, dz) in new[] { (0.0, 0.0, -1.0), (0.25, -0.5, -1.0), (-0.5, 0.75, -1.0), (0.125, 0.375, -0.5) })
                        {
                            // dyadic directions, not normalized, so the origin is exact and the ray passes exactly through the
                            // target; with a rounded origin a ray aimed at a peak vertex can pass beside it and rightly miss
                            var ray = new RayQuery(x - 8 * dx, y - 8 * dy, z - 8 * dz, dx, dy, dz);
                            if (bvh.RayCastClosest(ray, double.PositiveInfinity, out _) < 0) misses.Add((x, y, z));
                        }

            // Assert
            misses.Should().BeEmpty();
        }

        [Fact]
        public void BoxFaces_AgreeWithAabbOnRaysAndDistances()
        {
            // Arrange: each box as 12 triangles; rays and points from outside
            var rng = new Random(51);
            var ao = new AabbOps();
            var to = new TriangleOps();
            var mismatches = new List<string>();

            // Act
            for (int n = 0; n < 300; n++)
            {
                double x0 = rng.Next(-1000, 1000), y0 = rng.Next(-1000, 1000), z0 = rng.Next(-1000, 1000);
                var box = new Aabb(x0, y0, z0, x0 + rng.Next(1, 500), y0 + rng.Next(1, 500), z0 + rng.Next(1, 500));
                var faces = Faces(box);
                for (int k = 0; k < 20; k++)
                {
                    double px = rng.Next(-3000, 3000), py = rng.Next(-3000, 3000), pz = rng.Next(-3000, 3000);
                    if (box.ContainsPoint(px, py, pz)) continue;
                    double dx = box.MinX + rng.NextDouble() * (box.MaxX - box.MinX) - px, dy = box.MinY + rng.NextDouble() * (box.MaxY - box.MinY) - py, dz = box.MinZ + rng.NextDouble() * (box.MaxZ - box.MinZ) - pz;
                    double l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                    var ray = new RayQuery(px, py, pz, dx / l, dy / l, dz / l);
                    double tb = ao.Ray(box, ray), tt = faces.Min(f => to.Ray(f, ray));
                    if (Math.Abs(tb - tt) > 1e-12 * tb) mismatches.Add($"ray {tb} vs {tt}");
                    double db = ao.Distance(box, px, py, pz), dt = faces.Min(f => to.Distance(f, px, py, pz));
                    if (Math.Abs(db - dt) > 1e-12 * Math.Max(1, db)) mismatches.Add($"distance {db} vs {dt}");
                }
            }

            // Assert
            mismatches.Should().BeEmpty();
        }

        [Fact]
        public void Predicates_KnownGeometry_GiveExactAnswers()
        {
            // Arrange: right triangle in the z = 0 plane
            var t = new Triangle(0, 0, 0, 4, 0, 0, 0, 4, 0);
            var ops = new TriangleOps();

            // Act
            var results = new
            {
                AboveFace = ops.Distance(t, 1, 1, 3),
                BeyondEdge = ops.Distance(t, 2, -3, 0),
                BeyondVertex = ops.Distance(t, -3, -4, 0),
                BeyondHypotenuse = ops.Distance(t, 3, 3, 0),
                SphereTouching = ops.OverlapsSphere(t, 1, 1, 3, 3),
                SphereCrossing = ops.OverlapsSphere(t, 1, 1, 3, 3.001),
                NegativeRadius = ops.OverlapsSphere(t, 1, 1, 0, -1),
                ContainsPointOnFace = ops.ContainsPoint(t, 1, 1, 0),
                RayDown = ops.Ray(t, new RayQuery(1, 1, 5, 0, 0, -1)),
                RayUpFromBelow = ops.Ray(t, new RayQuery(1, 1, -5, 0, 0, 1)),
                RayThroughVertex = ops.Ray(t, new RayQuery(4, 0, 2, 0, 0, -1)),
                RayFromFace = ops.Ray(t, new RayQuery(1, 1, 0, 0, 0, 1)),
                RayInPlane = ops.Ray(t, new RayQuery(-1, 1, 0, 1, 0, 0)),
                RayAway = ops.Ray(t, new RayQuery(1, 1, 5, 0, 0, 1)),
                RayOutside = ops.Ray(t, new RayQuery(3, 3, 5, 0, 0, -1)),
            };

            // Assert
            results.Should().BeEquivalentTo(new
            {
                AboveFace = 3.0,
                BeyondEdge = 3.0,
                BeyondVertex = 5.0,
                BeyondHypotenuse = Math.Sqrt(2),
                SphereTouching = false,
                SphereCrossing = true,
                NegativeRadius = false,
                ContainsPointOnFace = false,
                RayDown = 5.0,
                RayUpFromBelow = 5.0,
                RayThroughVertex = 2.0,
                RayFromFace = 0.0,
                RayInPlane = double.PositiveInfinity,
                RayAway = double.PositiveInfinity,
                RayOutside = double.PositiveInfinity,
            });
        }

        [Fact]
        public void QuerySphere_TriangleOnItsBoxFace_IsFoundWhenRoundingPutsItInsideButTheBoxOutside()
        {
            // Arrange: a flat triangle whose exact test matches at a radius the unwidened box test rejects
            var t = new Triangle(4.351168304845304, 1.0177170629695604, 1.4595845721008185, 18.207403080634492, 0.3165688460304257,
                1.4595845721008185, 5.808012070510542, 12.19617155017153, 1.4595845721008185);
            double qx = 5.130393562433493, qy = 5.363442812749857, qz = 15.659680898608492, r = 14.200096326507673;
            var ops = new TriangleOps();
            var flat = new FlatPrimitiveBvh<Triangle, TriangleOps>();
            var dynamic = new DynamicPrimitiveTree<Triangle, TriangleOps>();
            var flatHits = new CountVisitor();
            var dynamicHits = new CountVisitor();

            // Act
            flat.Build(new[] { t });
            dynamic.CreateProxy(t, 0);
            flat.QuerySphere(qx, qy, qz, r, ref flatHits);
            dynamic.QuerySphere(qx, qy, qz, r, ref dynamicHits);

            // Assert
            ops.OverlapsSphere(t, qx, qy, qz, r).Should().BeTrue();
            ops.Bounds(t).OverlapsSphere(qx, qy, qz, r).Should().BeFalse();
            flatHits.Count.Should().Be(1);
            dynamicHits.Count.Should().Be(1);
        }

        [Fact]
        public void DegenerateAndNonFiniteTriangles_BuildAndNeverMatch()
        {
            // Arrange
            var tris = RandomTriangles(300, 61);
            var poison = new[] { 3, 10, 20, 30 };
            tris[3] = new Triangle(0, 0, 0, 1, 1, 1, 2, 2, 2);         // collinear
            tris[10] = new Triangle(0, 0, 0, 0, 0, 0, 0, 0, 0);       // a point
            tris[20] = new Triangle(double.NaN, 0, 0, 1, 0, 0, 0, 1, 0);
            tris[30] = new Triangle(0, 0, 0, double.PositiveInfinity, 0, 0, 0, 1, 0);
            var queries = Queries(tris, 100, 62)
                .Concat(new[] { new TestQuery(1, 1, 1, 10, 1, 1, 1, 0.6, 0.8, 0), new TestQuery(-1, -1, -1, 10, 0, 0, 0, 1, 1, 1) })
                .ToArray();
            var bvh = new FlatPrimitiveBvh<Triangle, TriangleOps>();
            var tree = new DynamicPrimitiveTree<Triangle, TriangleOps>(4, marginAbsolute: 1, marginRelative: 0.25);

            // Act
            bvh.Build(tris);
            for (int i = 0; i < tris.Length; i++) tree.CreateProxy(tris[i], i);
            var actual = PrimitiveHarness<Triangle, TriangleOps>.Run(bvh, queries);
            var dynamic = PrimitiveHarness<Triangle, TriangleOps>.Run(tree, queries);

            // Assert
            var expected = PrimitiveHarness<Triangle, TriangleOps>.BruteForce(tris, queries);
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            dynamic.SphereHits.Should().BeEquivalentTo(expected.SphereHits, o => o.WithStrictOrdering());
            dynamic.ClosestRay.Should().Equal(expected.ClosestRay);
            tree.Validate().Should().Be(tris.Length);
            actual.SphereHits.Should().OnlyContain(h => !h.Intersect(poison).Any());
            actual.ClosestRay.Should().NotContain(poison);
            actual.Nearest.Should().NotContain(poison);
        }

        [Fact]
        public void Triangle_IsUnmanagedAndDoesNotAllocate()
        {
            // Arrange
            var tris = RandomTriangles(3000, 71);
            var moved = tris.Select(t => new Triangle(t.AX + 1e5, t.AY, t.AZ, t.BX + 1e5, t.BY, t.BZ, t.CX + 1e5, t.CY, t.CZ)).ToArray();

            // Act
            long allocated = PrimitiveHarness<Triangle, TriangleOps>.AllocatedBytes(tris, moved);

            // Assert
            RuntimeHelpers.IsReferenceOrContainsReferences<Triangle>().Should().BeFalse();
            RuntimeHelpers.IsReferenceOrContainsReferences<TriangleOps>().Should().BeFalse();
            Unsafe.SizeOf<Triangle>().Should().Be(72);
            allocated.Should().Be(0);
        }

        private static Triangle[] Faces(Aabb b)
        {
            var c = new (double x, double y, double z)[8];
            for (int i = 0; i < 8; i++) c[i] = ((i & 1) == 0 ? b.MinX : b.MaxX, (i & 2) == 0 ? b.MinY : b.MaxY, (i & 4) == 0 ? b.MinZ : b.MaxZ);
            var quads = new[] { (0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5) };
            Triangle T(int p, int q, int r) => new Triangle(c[p].x, c[p].y, c[p].z, c[q].x, c[q].y, c[q].z, c[r].x, c[r].y, c[r].z);
            return quads.SelectMany(f => new[] { T(f.Item1, f.Item2, f.Item3), T(f.Item1, f.Item3, f.Item4) }).ToArray();
        }

        /// <summary>
        /// Ericson's closest point by Voronoi regions (Real-Time Collision Detection 5.1.5) in exact rational arithmetic:
        /// a different algorithm from Triangle.DistanceSq and free of rounding, so it checks both the regions and the precision.
        /// </summary>
        private static double ExactDistanceSq(Triangle t, double x, double y, double z)
        {
            var a = V(t.AX, t.AY, t.AZ); var b = V(t.BX, t.BY, t.BZ); var c = V(t.CX, t.CY, t.CZ); var p = V(x, y, z);
            var ab = Sub(b, a); var ac = Sub(c, a); var ap = Sub(p, a);
            Q d1 = Dot(ab, ap), d2 = Dot(ac, ap);
            if (d1 <= Q.Zero && d2 <= Q.Zero) return Dist(p, a);
            var bp = Sub(p, b);
            Q d3 = Dot(ab, bp), d4 = Dot(ac, bp);
            if (d3 >= Q.Zero && d4 <= d3) return Dist(p, b);
            Q vc = d1 * d4 - d3 * d2;
            if (vc <= Q.Zero && d1 >= Q.Zero && d3 <= Q.Zero) return Dist(p, Add(a, Mul(ab, d1 / (d1 - d3))));
            var cp = Sub(p, c);
            Q d5 = Dot(ab, cp), d6 = Dot(ac, cp);
            if (d6 >= Q.Zero && d5 <= d6) return Dist(p, c);
            Q vb = d5 * d2 - d1 * d6;
            if (vb <= Q.Zero && d2 >= Q.Zero && d6 <= Q.Zero) return Dist(p, Add(a, Mul(ac, d2 / (d2 - d6))));
            Q va = d3 * d6 - d5 * d4;
            if (va <= Q.Zero && d4 - d3 >= Q.Zero && d5 - d6 >= Q.Zero)
                return Dist(p, Add(b, Mul(Sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6)))));
            Q sum = va + vb + vc;
            return Dist(p, Add(a, Add(Mul(ab, vb / sum), Mul(ac, vc / sum))));
        }

        private static Q[] V(double x, double y, double z) => new[] { Q.Of(x), Q.Of(y), Q.Of(z) };
        private static Q[] Sub(Q[] u, Q[] v) => new[] { u[0] - v[0], u[1] - v[1], u[2] - v[2] };
        private static Q[] Add(Q[] u, Q[] v) => new[] { u[0] + v[0], u[1] + v[1], u[2] + v[2] };
        private static Q[] Mul(Q[] u, Q s) => new[] { u[0] * s, u[1] * s, u[2] * s };
        private static Q Dot(Q[] u, Q[] v) => u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
        private static double Dist(Q[] p, Q[] q) { var d = Sub(p, q); return Dot(d, d).ToDouble(); }

        /// <summary>Exact rational number for the oracle; integer inputs only.</summary>
        private readonly struct Q
        {
            private readonly BigInteger _n, _d;
            private Q(BigInteger n, BigInteger d)
            {
                if (d.Sign < 0) { n = -n; d = -d; }
                var g = BigInteger.GreatestCommonDivisor(n, d);
                if (!g.IsZero && !g.IsOne) { n /= g; d /= g; }
                _n = n; _d = d;
            }
            public static Q Zero => new Q(0, 1);
            public static Q Of(double v) => new Q(new BigInteger(v), 1);
            public static Q operator +(Q a, Q b) => new Q(a._n * b._d + b._n * a._d, a._d * b._d);
            public static Q operator -(Q a, Q b) => new Q(a._n * b._d - b._n * a._d, a._d * b._d);
            public static Q operator *(Q a, Q b) => new Q(a._n * b._n, a._d * b._d);
            public static Q operator /(Q a, Q b) => new Q(a._n * b._d, a._d * b._n);
            public static bool operator <=(Q a, Q b) => a._n * b._d <= b._n * a._d;
            public static bool operator >=(Q a, Q b) => a._n * b._d >= b._n * a._d;
            public double ToDouble() => (double)_n / (double)_d;
        }
    }
}
