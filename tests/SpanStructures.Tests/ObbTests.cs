using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    public class ObbTests
    {
        /// <summary>Random boxes in random orientation; every 7th is flat and every 5th has the axes of the world.</summary>
        internal static Obb[] RandomObbs(int n, int seed, double side = BvhTestData.Side, double size = 20_000, bool flats = true)
        {
            var rng = new Random(seed);
            var b = new Obb[n];
            for (int i = 0; i < n; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side;
                double hx = size * (0.005 + rng.NextDouble()), hy = size * (0.005 + rng.NextDouble()), hz = size * (0.005 + rng.NextDouble());
                double qx = rng.NextDouble() - 0.5, qy = rng.NextDouble() - 0.5, qz = rng.NextDouble() - 0.5, qw = rng.NextDouble() - 0.5;
                if (flats && i % 7 == 3) hy = 0;
                if (i % 5 == 1) { qx = qy = qz = 0; qw = 1; }
                b[i] = Obb.FromRotation(x, y, z, qx, qy, qz, qw, hx, hy, hz);
            }
            return b;
        }

        /// <summary>Cubes of side 2 that fill a grid, turned by multiples of 90 degrees that are not exact, so that queries, rays and neighbours touch faces to within rounding.</summary>
        private static Obb[] TouchingCubes(int k, int seed)
        {
            var rng = new Random(seed);
            double h = Math.Sqrt(0.5);
            var turns = new[] { (0.0, 0.0, 0.0, 1.0), (h, 0.0, 0.0, h), (0.0, h, 0.0, h), (0.0, 0.0, h, h), (0.5, 0.5, 0.5, 0.5), (h, h, 0.0, 0.0), (0.1 * h, 0.0, 0.0, -0.1 * h) };
            var b = new List<Obb>();
            for (int x = 0; x < k; x++)
                for (int y = 0; y < k; y++)
                    for (int z = 0; z < k; z++)
                    {
                        var (qx, qy, qz, qw) = turns[rng.Next(turns.Length)];
                        b.Add(Obb.FromRotation(2 * x, 2 * y, 2 * z, qx, qy, qz, qw, 1, 1, 1));
                    }
            return b.OrderBy(_ => rng.Next()).ToArray();
        }

        private static TestQuery[] Queries(Obb[] boxes, int count, int seed, double minR = 0, double maxR = 1e5) =>
            BvhTestData.RandomQueries(boxes.Select(b => new Sphere4(b.X, b.Y, b.Z, Math.Min(b.HU, Math.Min(b.HV, b.HW)))).ToArray(), count, seed, minR, maxR);

        private static Obb Moved(Obb b, double dx, double dy, double dz) { b.X += dx; b.Y += dy; b.Z += dz; return b; }

        private static Obb Scale(Obb b, double k)
        {
            b.X *= k; b.Y *= k; b.Z *= k; b.HU *= k; b.HV *= k; b.HW *= k;
            return b;
        }

        [Theory]
        [InlineData(1, 1)]
        [InlineData(37, 4)]
        [InlineData(2000, 1)]
        [InlineData(2000, 4)]
        [InlineData(2000, 16)]
        public void FlatBvh_RandomObbs_MatchesBruteForce(int n, int leafSize)
        {
            // Arrange
            var boxes = RandomObbs(n, n + leafSize);
            var queries = Queries(boxes, 200, 7, minR: -2e4);
            var bvh = new FlatPrimitiveBvh<Obb, ObbOps> { LeafSize = leafSize };

            // Act
            bvh.Build(boxes);
            var actual = PrimitiveHarness<Obb, ObbOps>.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(PrimitiveHarness<Obb, ObbOps>.BruteForce(boxes, queries), o => o.WithStrictOrdering());
        }

        [Fact]
        public void DynamicTree_RandomCreateMoveDestroy_StaysValidAndMatchesBruteForce()
        {
            // Arrange
            var rng = new Random(11);
            var tree = new DynamicPrimitiveTree<Obb, ObbOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var live = new Dictionary<int, (int proxy, Obb box)>();
            var checkpoints = new List<(int validLeaves, int liveCount, Obb[] boxes, List<int> ids, TestQuery[] queries, QueryResults actual)>();
            int nextId = 0;

            // Act
            for (int step = 0; step < 4000; step++)
            {
                int op = rng.Next(10);
                if (op < 4 || live.Count < 10)
                {
                    var b = RandomObbs(1, rng.Next())[0];
                    live[nextId] = (tree.CreateProxy(b, nextId), b);
                    nextId++;
                }
                else if (op < 8)
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    var (proxy, b) = live[key];
                    b.X += (rng.NextDouble() - 0.5) * 3e4;
                    b.SetRotation(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    tree.MoveProxy(proxy, b);
                    live[key] = (proxy, b);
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
                    var boxes = ids.Select(k => live[k].box).ToArray();
                    var queries = Queries(boxes, 50, step);
                    checkpoints.Add((tree.Validate(), live.Count, boxes, ids, queries, PrimitiveHarness<Obb, ObbOps>.Run(tree, queries)));
                }
            }

            // Assert
            foreach (var c in checkpoints)
            {
                c.validLeaves.Should().Be(c.liveCount);
                var expected = PrimitiveHarness<Obb, ObbOps>.BruteForce(c.boxes, c.queries, ids: c.ids);
                c.actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            }
        }

        [Fact]
        public void ObbOps_FollowsPrimitiveContract()
        {
            // Arrange
            var boxes = RandomObbs(150, 21);
            var queries = Queries(boxes, 60, 22, minR: -2e4);

            // Act
            var errors = PrimitiveHarness<Obb, ObbOps>.CheckContract(boxes, queries, 1e-6, Scale);

            // Assert
            errors.Should().BeEmpty();
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void TouchingCubes_GiveTheSameResultsOnEveryTree(int leafSize)
        {
            // Arrange: points and rays on the faces, and an ulp beside them
            const int k = 5;
            var boxes = TouchingCubes(k, 31);
            var rng = new Random(32);
            double Coordinate()
            {
                double c = rng.Next(-2, 2 * k + 1);
                int side = rng.Next(3);
                return side == 0 ? c : side == 1 ? Math.BitIncrement(c) : Math.BitDecrement(c);
            }
            var queries = new TestQuery[3000];
            for (int i = 0; i < queries.Length; i++)
            {
                double x = Coordinate(), y = Coordinate(), z = Coordinate(), d = rng.Next(2) == 0 ? 1 : -1;
                int axis = rng.Next(3);
                queries[i] = new TestQuery(x, y, z, 0.5 + rng.NextDouble(), x, y, z, axis == 0 ? d : 0, axis == 1 ? d : 0, axis == 2 ? d : 0);
            }
            var bvh = new FlatPrimitiveBvh<Obb, ObbOps> { LeafSize = leafSize };
            var tree = new DynamicPrimitiveTree<Obb, ObbOps>(4);

            // Act
            bvh.Build(boxes);
            for (int i = 0; i < boxes.Length; i++) tree.CreateProxy(boxes[i], i);
            var flat = PrimitiveHarness<Obb, ObbOps>.Run(bvh, queries);
            var dynamic = PrimitiveHarness<Obb, ObbOps>.Run(tree, queries);

            // Assert
            var expected = PrimitiveHarness<Obb, ObbOps>.BruteForce(boxes, queries);
            foreach (var actual in new[] { flat, dynamic })
            {
                actual.SphereHits.Should().BeEquivalentTo(expected.SphereHits, o => o.WithStrictOrdering());
                actual.PointHits.Should().BeEquivalentTo(expected.PointHits, o => o.WithStrictOrdering());
                actual.ClosestRay.Should().Equal(expected.ClosestRay);
                actual.ClosestRayT.Should().Equal(expected.ClosestRayT);
                actual.Pairs.Should().Equal(expected.Pairs);
            }
        }

        [Fact]
        public void FromRotation_TurnsTheAxesByTheQuaternion()
        {
            // Arrange: 90 degrees about Z, then 120 degrees about (1, 1, 1), which takes X to Y, Y to Z and Z to X
            double h = Math.Sqrt(0.5);

            // Act
            var identity = Obb.FromRotation(1, 2, 3, 0, 0, 0, 1, 4, 5, 6);
            var aboutZ = Obb.FromRotation(1, 2, 3, 0, 0, h, h, 4, 5, 6);
            var cycle = Obb.FromRotation(1, 2, 3, 0.5, 0.5, 0.5, 0.5, 4, 5, 6);

            // Assert
            identity.Should().Be(Obb.FromAabb(new Aabb(-3, -3, -3, 5, 7, 9)));
            Axes(aboutZ).Should().BeEquivalentTo(new[] { 0.0, 1, 0, -1, 0, 0 }, o => o.WithStrictOrdering().Using<double>(c => c.Subject.Should().BeApproximately(c.Expectation, 1e-15)).WhenTypeIs<double>());
            Axes(cycle).Should().Equal(0, 1, 0, 0, 0, 1);
            (cycle.X, cycle.Y, cycle.Z, cycle.HU, cycle.HV, cycle.HW).Should().Be((1, 2, 3, 4, 5, 6));
        }

        [Fact]
        public void FromRotation_MatchesRotatingTheAxesAsVectors_ForAQuaternionOfAnyLength()
        {
            // Arrange
            var rng = new Random(41);
            double worst = 0, worstSkew = 0;

            for (int i = 0; i < 10_000; i++)
            {
                double x = rng.NextDouble() - 0.5, y = rng.NextDouble() - 0.5, z = rng.NextDouble() - 0.5, w = rng.NextDouble() - 0.5;
                if (i % 4 == 0) w *= 1e-12; // near half a turn
                double l = Math.Sqrt(x * x + y * y + z * z + w * w), length = Math.Pow(10, rng.Next(-100, 101)) / l;

                // Act
                var box = Obb.FromRotation(0, 0, 0, x * length, y * length, z * length, w * length, 1, 1, 1);

                // Assert: v + 2 q x (q x v + w v) with the unit quaternion
                var (ux, uy, uz) = Rotate(x / l, y / l, z / l, w / l, 1, 0, 0);
                var (vx, vy, vz) = Rotate(x / l, y / l, z / l, w / l, 0, 1, 0);
                worst = Axes(box).Zip(new[] { ux, uy, uz, vx, vy, vz }, (a, b) => Math.Abs(a - b)).Append(worst).Max();
                worstSkew = new[] { worstSkew, Math.Abs(box.UX * box.VX + box.UY * box.VY + box.UZ * box.VZ), Math.Abs(box.UX * box.UX + box.UY * box.UY + box.UZ * box.UZ - 1),
                    Math.Abs(box.VX * box.VX + box.VY * box.VY + box.VZ * box.VZ - 1) }.Max();
            }
            worst.Should().BeLessThan(4e-15);
            worstSkew.Should().BeLessThan(4e-15);
        }

        private static (double, double, double) Rotate(double qx, double qy, double qz, double qw, double x, double y, double z)
        {
            double cx = qy * z - qz * y + qw * x, cy = qz * x - qx * z + qw * y, cz = qx * y - qy * x + qw * z;
            return (x + 2 * (qy * cz - qz * cy), y + 2 * (qz * cx - qx * cz), z + 2 * (qx * cy - qy * cx));
        }

        private static double[] Axes(Obb b) => new[] { b.UX, b.UY, b.UZ, b.VX, b.VY, b.VZ };

        [Fact]
        public void SetRotation_ReplacesTheAxesAndKeepsTheRest()
        {
            // Arrange
            var box = Obb.FromRotation(1, 2, 3, 0.1, 0.2, 0.3, 0.4, 4, 5, 6);

            // Act
            box.SetRotation(-0.4, 0.3, 0.2, 0.1);

            // Assert
            box.Should().Be(Obb.FromRotation(1, 2, 3, -0.4, 0.3, 0.2, 0.1, 4, 5, 6));
        }

        [Fact]
        public void Constructor_NormalizesTheAxesAndMakesVPerpendicularToU()
        {
            // Act
            var box = new Obb(1, 2, 3, 0, 5, 0, 3, 7, 0, 4, 5, 6);

            // Assert
            Axes(box).Should().Equal(0, 1, 0, 1, 0, 0);
            box.IsValid.Should().BeTrue();
        }

        [Fact]
        public void Predicates_KnownGeometry_GiveExactAnswers()
        {
            // Arrange: half extents 3, 2 and 1, turned so that U is Y, V is Z and W is X
            var box = Obb.FromRotation(10, 0, 0, 0.5, 0.5, 0.5, 0.5, 3, 2, 1);
            Obb At(double x, double y, double z) => Obb.FromRotation(x, y, z, 0, 0, 0, 1, 1, 1, 1);
            var flat = Obb.FromRotation(0, 0, 0, 0.5, 0.5, 0.5, 0.5, 3, 2, 0);
            var ops = new ObbOps();

            // Act
            var results = new
            {
                Bounds = ops.Bounds(box),
                FatBounds = ops.FatBounds(box, 1, 0.5),
                DistanceFace = ops.Distance(box, 14, 0, 0),
                DistanceCorner = ops.Distance(box, 14, 7, 2),
                DistanceInside = ops.Distance(box, 10.5, 0, 0),
                SphereTouching = ops.OverlapsSphere(box, 14, 0, 0, 3),
                SphereEntering = ops.OverlapsSphere(box, 14, 0, 0, 3.001),
                PointOnFace = ops.ContainsPoint(box, 10, 3, 0),
                PointInside = ops.ContainsPoint(box, 10, 2.999, 0),
                Ray = ops.Ray(box, new RayQuery(0, 0, 0, 1, 0, 0)),
                RayInFace = ops.Ray(box, new RayQuery(0, 3, 0, 1, 0, 0)),
                RayFromInside = ops.Ray(box, new RayQuery(10, 0, 0, 1, 0, 0)),
                RayMisses = ops.Ray(box, new RayQuery(0, 3.001, 0, 1, 0, 0)),
                PairTouching = ops.Overlaps(box, At(8, 0, 0)),
                PairEntering = ops.Overlaps(box, At(8.001, 0, 0)),
                FlatContains = ops.ContainsPoint(flat, 0, 0, 0),
                FlatRay = ops.Ray(flat, new RayQuery(-5, 0, 0, 1, 0, 0)),
                FlatSphere = ops.OverlapsSphere(flat, 0, 0, 0, 0.1),
                FlatPair = ops.Overlaps(flat, At(0.5, 0, 0)),
                FlatInFace = ops.Overlaps(flat, At(1, 0, 0)),
            };

            // Assert
            results.Should().BeEquivalentTo(new
            {
                Bounds = new Box3 { MinX = 9, MinY = -3, MinZ = -2, MaxX = 11, MaxY = 3, MaxZ = 2 },
                FatBounds = new Box3 { MinX = 6.5, MinY = -5.5, MinZ = -4.5, MaxX = 13.5, MaxY = 5.5, MaxZ = 4.5 },
                DistanceFace = 3.0,
                DistanceCorner = 5.0,
                DistanceInside = -0.5,
                SphereTouching = false,
                SphereEntering = true,
                PointOnFace = false,
                PointInside = true,
                Ray = 9.0,
                RayInFace = 9.0,
                RayFromInside = 0.0,
                RayMisses = double.PositiveInfinity,
                PairTouching = false,
                PairEntering = true,
                FlatContains = false,
                FlatRay = 5.0,
                FlatSphere = true,
                FlatPair = true,
                FlatInFace = false,
            });
        }

        [Fact]
        public void WithTheAxesOfTheWorld_MatchesAabb()
        {
            // Arrange
            var aabbs = AabbTests.RandomBoxes(400, 51, side: 2e5);
            var boxes = aabbs.Select(a => Obb.FromAabb(a)).ToArray();
            var queries = Queries(boxes, 200, 52, minR: -2e4);

            // Act
            var actual = PrimitiveHarness<Obb, ObbOps>.BruteForce(boxes, queries);

            // Assert
            var expected = PrimitiveHarness<Aabb, AabbOps>.BruteForce(aabbs, queries);
            actual.SphereHits.Should().BeEquivalentTo(expected.SphereHits, o => o.WithStrictOrdering());
            actual.PointHits.Should().BeEquivalentTo(expected.PointHits, o => o.WithStrictOrdering());
            actual.ClosestRay.Should().Equal(expected.ClosestRay);
            actual.Nearest.Should().Equal(expected.Nearest);
            actual.Pairs.Should().Equal(expected.Pairs);
            actual.Pairs.Length.Should().BeGreaterThan(100);
        }

        [Fact]
        public void PairTest_MatchesObbVolumeInTheFrameOfTheOtherBox_AndIsSymmetric()
        {
            // Arrange
            var a = RandomObbs(20_000, 61, side: 2, size: 1);
            var b = RandomObbs(20_000, 62, side: 2, size: 1);
            int overlapping = 0, wrong = 0, asymmetric = 0, missed = 0;
            var rng = new Random(63);

            for (int i = 0; i < a.Length; i++)
            {
                // Act
                bool actual = a[i].Overlaps(b[i]);

                // Assert: a seen from b, which is an Aabb there
                b[i].AxisW(out double wx, out double wy, out double wz);
                (double, double, double) Turn(double x, double y, double z) =>
                    (x * b[i].UX + y * b[i].UY + z * b[i].UZ, x * b[i].VX + y * b[i].VY + z * b[i].VZ, x * wx + y * wy + z * wz);
                var (cx, cy, cz) = Turn(a[i].X - b[i].X, a[i].Y - b[i].Y, a[i].Z - b[i].Z);
                var (ux, uy, uz) = Turn(a[i].UX, a[i].UY, a[i].UZ);
                var (vx, vy, vz) = Turn(a[i].VX, a[i].VY, a[i].VZ);
                var seen = new ObbVolume(cx, cy, cz, ux, uy, uz, vx, vy, vz, a[i].HU, a[i].HV, a[i].HW);
                if (actual != seen.Overlaps(new Aabb(-b[i].HU, -b[i].HV, -b[i].HW, b[i].HU, b[i].HV, b[i].HW))) wrong++;
                if (actual != b[i].Overlaps(a[i])) asymmetric++;
                if (actual) { overlapping++; continue; }
                // and no point of a lies in b
                a[i].AxisW(out double ax, out double ay, out double az);
                for (int k = 0; k < 50; k++)
                {
                    double u = (2 * rng.NextDouble() - 1) * a[i].HU, v = (2 * rng.NextDouble() - 1) * a[i].HV, w = (2 * rng.NextDouble() - 1) * a[i].HW;
                    if (b[i].ContainsPoint(a[i].X + u * a[i].UX + v * a[i].VX + w * ax, a[i].Y + u * a[i].UY + v * a[i].VY + w * ay, a[i].Z + u * a[i].UZ + v * a[i].VZ + w * az)) missed++;
                }
            }
            (wrong, asymmetric, missed).Should().Be((0, 0, 0));
            overlapping.Should().BeInRange(2_000, 18_000);
        }

        [Fact]
        public void PairTest_NearTouching_PassesTheNodeTestInBothDirections()
        {
            // Arrange: a cube and a cube or a needle that touch along X to within rounding. Each is turned so that one
            // of its axes is X but for rounding, so the axis test and the bounds round differently.
            var rng = new Random(65);
            var ops = new ObbOps();
            int overlapping = 0, apart = 0, lost = 0;
            Obb AlongX(double x, double half, bool needle)
            {
                // a turn about X by any angle, after one that takes U, W or V to X
                int axis = rng.Next(3);
                double angle = rng.NextDouble() * Math.PI, sin = Math.Sin(angle), cos = Math.Cos(angle);
                double q = axis == 0 ? 0 : axis == 1 ? 0.5 : -0.5, w = axis == 0 ? 1 : 0.5;
                return Obb.FromRotation(x, 0, 0, cos * q + sin * w, cos * q - sin * q, cos * q + sin * q, cos * w - sin * q,
                    needle && axis != 0 ? 0 : half, needle && axis != 2 ? 0 : half, needle && axis != 1 ? 0 : half);
            }

            for (int i = 0; i < 200_000; i++)
            {
                double x = rng.NextDouble(), ha = 0.1 + rng.NextDouble(), hb = 0.1 + rng.NextDouble();
                var a = AlongX(x, ha, needle: i % 2 == 0);
                var b = AlongX(x + ha + hb, hb, needle: false);
                for (int ulps = rng.Next(3); ulps > 0; ulps--) b.X = Math.BitDecrement(b.X);

                // Act
                bool actual = ops.Overlaps(a, b);

                // Assert
                if (actual) overlapping++; else apart++;
                if (actual && !(ops.MayOverlap(a, ops.Bounds(b)) && ops.MayOverlap(b, ops.Bounds(a)))) lost++;
            }
            lost.Should().Be(0);
            overlapping.Should().BeGreaterThan(1_000);
            apart.Should().BeGreaterThan(1_000);
        }

        [Fact]
        public void ObbVolume_FromObb_IsTheSameBox()
        {
            // Arrange
            var boxes = RandomObbs(300, 71, side: 1e5, flats: false);
            var spheres = BvhTestData.RandomSpheres(300, 72, side: 1e5);
            int hits = 0, wrong = 0;

            // Act
            foreach (var box in boxes)
            {
                var volume = new ObbVolume(box);
                foreach (var s in spheres)
                {
                    bool expected = box.OverlapsSphere(s.X, s.Y, s.Z, s.R);
                    if (volume.Overlaps(s) != expected) wrong++;
                    if (expected) hits++;
                }
            }

            // Assert
            wrong.Should().Be(0);
            hits.Should().BeInRange(1_000, 80_000);
            new ObbVolume(default(Obb)).Overlaps(new Sphere4(0, 0, 0, 1)).Should().BeFalse();
            ObbVolume.FromRotation(0, 0, 0, 1e200, 0, 0, 0, 1, 1, 1).Overlaps(new Sphere4(0, 0, 0, 1)).Should().BeFalse("the square of the length overflows");
        }

        [Fact]
        public void InvalidObbs_BuildAndNeverMatch()
        {
            // Arrange: every one of them would cover the scene if it were valid
            const double nan = double.NaN, inf = double.PositiveInfinity, h = 2e6;
            var valid = Obb.FromRotation(0, 0, 0, 0, 0, 0, 1, h, h, h);
            Obb With(Func<Obb, Obb> change) => change(valid);
            var invalid = new[]
            {
                default, With(b => { b.X = nan; return b; }), With(b => { b.Z = inf; return b; }), With(b => { b.HU = -1; return b; }), With(b => { b.HV = nan; return b; }),
                With(b => { b.HW = inf; return b; }), With(b => { b.UX = nan; return b; }), With(b => { b.UX = 0; return b; }), With(b => { b.VZ = nan; return b; }),
                With(b => { b.VY = 0; return b; }), With(b => { b.VZ = -inf; return b; }), Obb.FromRotation(0, 0, 0, 0, 0, 0, 0, h, h, h), Obb.FromRotation(0, 0, 0, 0, nan, 0, 1, h, h, h),
                Obb.FromRotation(0, 0, 0, 0, inf, 0, 1, h, h, h), Obb.FromRotation(0, 0, 0, 0, 0, 0, 1e200, h, h, h), new Obb(0, 0, 0, 0, 0, 0, 0, 1, 0, h, h, h),
                new Obb(0, 0, 0, 1, 0, 0, 2, 0, 0, h, h, h), Obb.FromAabb(new Aabb(h, -h, -h, -h, h, h)), Obb.FromAabb(new Aabb(-inf, -h, -h, inf, h, h)),
            };
            var boxes = RandomObbs(300, 81);
            for (int i = 0; i < invalid.Length; i++) boxes[10 * i + 3] = invalid[i];
            var queries = Queries(RandomObbs(300, 81), 100, 82);
            var bvh = new FlatPrimitiveBvh<Obb, ObbOps>();
            var tree = new DynamicPrimitiveTree<Obb, ObbOps>(4, marginAbsolute: 1, marginRelative: 0.5);
            var ops = new ObbOps();

            // Act
            bvh.Build(boxes);
            for (int i = 0; i < boxes.Length; i++) tree.CreateProxy(boxes[i], i);
            var flat = PrimitiveHarness<Obb, ObbOps>.Run(bvh, queries);
            var dynamic = PrimitiveHarness<Obb, ObbOps>.Run(tree, queries);

            // Assert
            valid.IsValid.Should().BeTrue();
            foreach (var b in invalid)
            {
                b.IsValid.Should().BeFalse();
                ops.Bounds(b).Should().Be(Box3.Empty);
                ops.FatBounds(b, 1, 1).Should().Be(Box3.Empty);
                ops.OverlapsSphere(b, 0, 0, 0, 1).Should().BeFalse();
                ops.ContainsPoint(b, 0, 0, 0).Should().BeFalse();
                ops.Distance(b, 0, 0, 0).Should().Be(inf);
                ops.Ray(b, new RayQuery(0, 0, 0, 1, 0, 0)).Should().Be(inf);
                (ops.Overlaps(b, valid) || ops.Overlaps(valid, b) || ops.Overlaps(b, b)).Should().BeFalse();
            }
            var expected = PrimitiveHarness<Obb, ObbOps>.BruteForce(boxes, queries);
            tree.Validate().Should().Be(boxes.Length);
            flat.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            dynamic.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
        }

        [Fact]
        public void Obb_IsUnmanaged96BytesAndDoesNotAllocate()
        {
            // Arrange
            var boxes = RandomObbs(3000, 91);
            var moved = boxes.Select(b => Moved(b, 1e5, 0, 0)).ToArray();

            // Act
            long allocated = PrimitiveHarness<Obb, ObbOps>.AllocatedBytes(boxes, moved);

            // Assert
            RuntimeHelpers.IsReferenceOrContainsReferences<Obb>().Should().BeFalse();
            RuntimeHelpers.IsReferenceOrContainsReferences<ObbOps>().Should().BeFalse();
            Unsafe.SizeOf<Obb>().Should().Be(96);
            allocated.Should().Be(0);
        }
    }
}
