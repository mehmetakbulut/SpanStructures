using System;
using System.Linq;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>
    /// Pairs within rounding of tangency: the exact test and the node boxes round separately, so Overlaps can accept
    /// a pair that a node box rejects. The pair query reports FlatBvh.IsPair, which does not depend on the tree.
    /// </summary>
    public class PairTangencyTests
    {
        private static (int, int)[] Pairs<T, TOps>(FlatPrimitiveBvh<T, TOps> bvh) where T : unmanaged where TOps : struct, IPrimitiveOps<T> =>
            PrimitiveHarness<T, TOps>.Run(bvh, Array.Empty<TestQuery>()).Pairs;

        private static (int, int)[] TreePairs<T, TOps>(T[] prims, int leafSize) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var bvh = new FlatPrimitiveBvh<T, TOps> { LeafSize = leafSize };
            bvh.Build(prims);
            return Pairs(bvh);
        }

        /// <summary>
        /// Every (i, j), i &lt; j, with FlatBvh.IsPair, sorted. <paramref name="rejected"/> counts the pairs that Overlaps
        /// accepts and IsPair does not: without any, a scene cannot tell IsPair from Overlaps.
        /// </summary>
        private static (int, int)[] BrutePairs<T, TOps>(T[] prims, out int rejected) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var ops = new TOps();
            var pairs = new System.Collections.Generic.List<(int, int)>();
            rejected = 0;
            for (int i = 0; i < prims.Length; i++)
                for (int j = i + 1; j < prims.Length; j++)
                {
                    if (FlatBvh<T, TOps>.IsPair(prims[i], prims[j], ref ops)) pairs.Add((i, j));
                    else if (ops.Overlaps(prims[i], prims[j])) rejected++;
                }
            return pairs.ToArray();
        }

        /// <summary>A unit offset: along an axis, a 3-4-5 diagonal or a random direction.</summary>
        private static (double, double, double) Direction(Random rng)
        {
            double s = rng.Next(2) * 2 - 1;
            switch (rng.Next(4))
            {
                case 0: return (s, 0, 0);
                case 1: return (0, 0, s);
                case 2: return (0.6 * s, 0.8 * (rng.Next(2) * 2 - 1), 0);
                default:
                    double x = rng.NextDouble() - 0.5, y = rng.NextDouble() - 0.5, z = rng.NextDouble() - 0.5;
                    double l = Math.Sqrt(x * x + y * y + z * z);
                    return (x / l, y / l, z / l);
            }
        }

        /// <summary>
        /// Spheres in tangent couples: the second lies at R + r from the first, off by up to a few ulps. Centers lie
        /// within 4 of <paramref name="offset"/> on every axis and radii are tenths times <paramref name="radiusScale"/>.
        /// </summary>
        private static Sphere4[] TangentSpheres(int couples, int seed, double offset, double radiusScale)
        {
            var rng = new Random(seed);
            var s = new Sphere4[2 * couples];
            for (int i = 0; i < couples; i++)
            {
                double Tenth(double lo, double hi) => Math.Round((lo + rng.NextDouble() * (hi - lo)) * 10) / 10;
                double x = offset + Tenth(-4, 4), y = offset + Tenth(-4, 4), z = offset + Tenth(-4, 4);
                double R = Tenth(0.1, 2) * radiusScale, r = Tenth(0.1, 2) * radiusScale;
                var (dx, dy, dz) = Direction(rng);
                double d = (R + r) * (1 + (rng.Next(9) - 4) * 1.1e-16);
                s[2 * i] = new Sphere4(x, y, z, R);
                s[2 * i + 1] = new Sphere4(x + dx * d, y + dy * d, z + dz * d, r);
            }
            return s;
        }

        /// <summary>
        /// Capsules in tangent couples: short oblique segments on a grid of tenths, the second starting at R + r from
        /// the first's middle or one of its ends, off by up to a few ulps.
        /// </summary>
        private static Capsule[] TangentCapsules(int couples, int seed, double offset, double radiusScale)
        {
            var rng = new Random(seed);
            var c = new Capsule[2 * couples];
            for (int i = 0; i < couples; i++)
            {
                double Tenth(double lo, double hi) => Math.Round((lo + rng.NextDouble() * (hi - lo)) * 10) / 10;
                double x = offset + Tenth(-4, 4), y = offset + Tenth(-4, 4), z = offset + Tenth(-4, 4);
                double R = Tenth(0.1, 2) * radiusScale, r = Tenth(0.1, 2) * radiusScale;
                var (dx, dy, dz) = Direction(rng);
                double d = (R + r) * (1 + (rng.Next(9) - 4) * 1.1e-16);
                double ux = Tenth(-0.5, 0.5), uy = Tenth(-0.5, 0.5), uz = Tenth(-0.5, 0.5);
                double wx = Tenth(-0.5, 0.5), wy = Tenth(-0.5, 0.5), wz = Tenth(-0.5, 0.5);
                double t = rng.Next(3) - 1;
                double px = x + t * ux + dx * d, py = y + t * uy + dy * d, pz = z + t * uz + dz * d;
                c[2 * i] = new Capsule(x - ux, y - uy, z - uz, x + ux, y + uy, z + uz, R);
                c[2 * i + 1] = new Capsule(px, py, pz, px + wx, py + wy, pz + wz, r);
            }
            return c;
        }

        [Theory]
        [InlineData(1, false)]
        [InlineData(1, true)]
        [InlineData(4, false)]
        [InlineData(4, true)]
        public void SpherePair_CenterDistanceRoundsBelowRadiusSum_NoTreeReportsThePair(int leafSize, bool swapped)
        {
            // Arrange: the center distance rounds just below 1.6, but b's center is 0.6000000000000001 from a's bounds, above its radius
            var a = new Sphere4(-1.3, -.9, .5, 1);
            var b = new Sphere4(-2.9, -.9, .5, .6);
            var spheres = swapped ? new[] { b, a } : new[] { a, b };
            var ops = new SphereOps();

            // Act
            var pairs = TreePairs<Sphere4, SphereOps>(spheres, leafSize);

            // Assert: the bounds decide, so no tree and no order reports the pair
            ops.Overlaps(a, b).Should().BeTrue();
            ops.MayOverlap(a, ops.Bounds(b)).Should().BeTrue();
            ops.MayOverlap(b, ops.Bounds(a)).Should().BeFalse();
            FlatBvh.IsPair(a, b).Should().BeFalse();
            FlatBvh.IsPair(b, a).Should().BeFalse();
            pairs.Should().BeEmpty();
        }

        [Theory]
        [InlineData(1, false)]
        [InlineData(1, true)]
        [InlineData(4, false)]
        [InlineData(4, true)]
        public void CapsulePair_BoundsApartButSegmentDistanceBelowRadiusSum_NoTreeReportsThePair(int leafSize, bool swapped)
        {
            // Arrange: b starts 0.0014 along x past a's end B, where the bounds of the two round apart
            var a = new Capsule(-0.8, 3.4, -2.4, -0.2, 2.8000000000000003, -1.6, 0.0008);
            var b = new Capsule(-0.1986, 2.8000000000000003, -1.6, 0.10139999999999999, 3.3000000000000003, -1.4000000000000001, 0.0006);
            var capsules = swapped ? new[] { b, a } : new[] { a, b };
            var ops = new CapsuleOps();

            // Act
            var pairs = TreePairs<Capsule, CapsuleOps>(capsules, leafSize);

            // Assert: the bounds decide, so no tree and no order reports the pair
            ops.Overlaps(a, b).Should().BeTrue();
            ops.MayOverlap(b, ops.Bounds(a)).Should().BeFalse();
            FlatBvh<Capsule, CapsuleOps>.IsPair(a, b, ref ops).Should().BeFalse();
            FlatBvh<Capsule, CapsuleOps>.IsPair(b, a, ref ops).Should().BeFalse();
            pairs.Should().BeEmpty();
        }

        [Theory]
        [InlineData(1, 0, 1)]
        [InlineData(4, 0, 1)]
        [InlineData(1, 0, 1e-3)]
        [InlineData(4, 0, 1e-3)]
        [InlineData(1, 1e3, 1e-3)]
        [InlineData(4, 1e3, 1e-3)]
        [InlineData(1, 1e6, 1)]
        [InlineData(4, 1e6, 1)]
        [InlineData(1, -1e9, 1e-3)]
        public void FlatBvh_NearTangentSpheres_ReportsThePairsOfIsPair(int leafSize, double offset, double radiusScale)
        {
            // Arrange
            var spheres = TangentSpheres(1500, 61 + leafSize, offset, radiusScale);
            var reversed = Enumerable.Reverse(spheres).ToArray();
            var expected = BrutePairs<Sphere4, SphereOps>(spheres, out int rejected);

            // Act
            var pairs = TreePairs<Sphere4, SphereOps>(spheres, leafSize);
            var reversedPairs = TreePairs<Sphere4, SphereOps>(reversed, leafSize);

            // Assert
            expected.Length.Should().BeGreaterThan(300);
            rejected.Should().BeGreaterThan(0, "the scene must hold pairs that only the bounds reject");
            pairs.Should().Equal(expected);
            reversedPairs.Should().Equal(BrutePairs<Sphere4, SphereOps>(reversed, out _));
        }

        [Theory]
        [InlineData(33)]
        [InlineData(103)]
        [InlineData(274)]
        public void FlatBvh_NearTangentCapsules_ReportsThePairsOfIsPair(int seed)
        {
            // Arrange: the bounds reject few capsule pairs, so the seeds are ones whose scene holds such a pair in one leaf
            var caps = TangentCapsules(1500, seed, 0, 1e-3);
            var reversed = Enumerable.Reverse(caps).ToArray();
            var expected = BrutePairs<Capsule, CapsuleOps>(caps, out int rejected);

            // Act
            var pairs = TreePairs<Capsule, CapsuleOps>(caps, 4);
            var reversedPairs = TreePairs<Capsule, CapsuleOps>(reversed, 4);

            // Assert
            expected.Length.Should().BeGreaterThan(300);
            rejected.Should().BeGreaterThan(0, "the scene must hold pairs that only the bounds reject");
            pairs.Should().Equal(expected);
            reversedPairs.Should().Equal(BrutePairs<Capsule, CapsuleOps>(reversed, out _));
        }

        [Fact]
        public void FlatBvh_NearTangentSpheres_PairsDoNotDependOnLeafSizeOrInputOrder()
        {
            // Arrange
            var spheres = TangentSpheres(1500, 64, 0, 1e-3);
            var reversed = Enumerable.Reverse(spheres).ToArray();
            int last = spheres.Length - 1;
            var expected = BrutePairs<Sphere4, SphereOps>(spheres, out int rejected);

            // Act: reversed pairs are mapped back to the indices of the forward input
            var forward = new[] { 1, 4, 16 }.Select(leafSize => TreePairs<Sphere4, SphereOps>(spheres, leafSize)).ToArray();
            var backward = new[] { 1, 4, 16 }.Select(leafSize =>
                TreePairs<Sphere4, SphereOps>(reversed, leafSize).Select(p => (last - p.Item2, last - p.Item1)).OrderBy(p => p).ToArray()).ToArray();

            // Assert
            rejected.Should().BeGreaterThan(0, "the scene must hold pairs that only the bounds reject");
            foreach (var pairs in forward.Concat(backward)) pairs.Should().Equal(expected);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void FlatSphereBvh_RefittedToNearTangentSpheres_ReportsThePairsOfIsPair(int leafSize)
        {
            // Arrange: the tree keeps the layout of another scene, so its leaves do not follow the couples
            var built = TangentSpheres(1500, 62, 0, 1e-3);
            var moved = TangentSpheres(1500, 63, 0, 1e-3);
            var expected = BrutePairs<Sphere4, SphereOps>(moved, out int rejected);
            var bvh = new FlatSphereBvh { LeafSize = leafSize };
            bvh.Build(built);

            // Act
            for (int i = 0; i < moved.Length; i++) bvh.Set(i, moved[i]);
            bvh.Refit();
            var pairs = Pairs(bvh);

            // Assert
            rejected.Should().BeGreaterThan(0, "the scene must hold pairs that only the bounds reject");
            pairs.Should().Equal(expected);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void FlatBvh_NearTangentSpheresAndCapsulesAsShapes_ReportsThePairsOfIsPair(int leafSize)
        {
            // Arrange
            var shapes = TangentSpheres(750, 66, 0, 1e-3).Select(s => new Shape(s))
                .Concat(TangentCapsules(750, 103, 0, 1e-3).Select(c => new Shape(c))).ToArray();
            var expected = BrutePairs<Shape, ShapeOps>(shapes, out int rejected);

            // Act
            var pairs = TreePairs<Shape, ShapeOps>(shapes, leafSize);

            // Assert
            rejected.Should().BeGreaterThan(0, "the scene must hold pairs that only the bounds reject");
            pairs.Should().Equal(expected);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        [InlineData(16)]
        public void FlatBvh_SpheresWithSpecialValues_IsPairEqualsOverlapsAndTreeMatches(int leafSize)
        {
            // Arrange: every combination of a special center x and a special radius
            var xs = new[] { 0, 1, double.PositiveInfinity, double.NegativeInfinity, double.NaN, 1e308 };
            var rs = new[] { 0, 1, -1, double.PositiveInfinity, double.NegativeInfinity, double.NaN, 1e308 };
            var spheres = xs.SelectMany(x => rs.Select(r => new Sphere4(x, 0.5, -0.5, r))).ToArray();
            var expected = BrutePairs<Sphere4, SphereOps>(spheres, out int rejected);

            // Act
            var pairs = TreePairs<Sphere4, SphereOps>(spheres, leafSize);
            var reversedPairs = TreePairs<Sphere4, SphereOps>(Enumerable.Reverse(spheres).ToArray(), leafSize);

            // Assert: away from tangency the bounds reject nothing
            expected.Should().NotBeEmpty();
            rejected.Should().Be(0);
            pairs.Should().Equal(expected);
            reversedPairs.Should().HaveCount(expected.Length);
        }
    }
}
