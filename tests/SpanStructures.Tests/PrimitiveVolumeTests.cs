using System;
using System.Collections.Generic;
using System.Linq;
using FluentAssertions;
using SpanStructures;
using Xunit;
using ShapeOps = SpanStructures.ShapeOps<SpanStructures.Shape, SpanStructures.ShapeLayout>;

namespace SpanStructures.Tests
{
    /// <summary>
    /// <see cref="PrimitiveVolume{T, TOps}"/>: volumes in the shape of a primitive against the pair test of the ops,
    /// on trees of different shapes, and against the pairs of the flat tree.
    /// </summary>
    public class PrimitiveVolumeTests
    {
        private struct Collect : IHitVisitor, IPairVisitor
        {
            public List<int> Hits;
            public HashSet<(int, int)> Pairs;
            public bool Hit(int index) { Hits.Add(index); return true; }
            public void Pair(int a, int b) { Pairs.Add((a, b)); Pairs.Add((b, a)); }
        }

        /// <summary>
        /// Each volume on flat trees of three leaf sizes and on a dynamic tree with fat boxes, against
        /// <see cref="IPrimitiveOps{T}.Overlaps"/> of every item. Returns the number of hits.
        /// </summary>
        private static int AssertMatchesPairTest<T, TOps>(T[] items, T[] queries) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var volumes = queries.Select(r => new PrimitiveVolume<T, TOps>(r)).ToArray();
            int[] counts = VolumeQueryTests.AssertMatchesBruteForce<T, TOps, PrimitiveVolume<T, TOps>>(items, volumes);
            var ops = new TOps();
            for (int q = 0; q < queries.Length; q++)
                counts[q].Should().Be(items.Count(item => ops.Overlaps(item, queries[q])), $"volume {q}");
            return counts.Sum();
        }

        [Fact]
        public void SphereVolumes_OverSpheres_MatchThePairTestOnEveryTree()
        {
            // Arrange: a fifth of the items have a negative radius; one volume covers everything
            var spheres = BvhTestData.RandomSpheres(2000, 101, minR: -5000);
            var queries = BvhTestData.RandomSpheres(60, 102, minR: 2e4, maxR: 3e5);
            queries[0].R = double.PositiveInfinity;

            // Act
            int hits = AssertMatchesPairTest<Sphere4, SphereOps>(spheres, queries);

            // Assert
            hits.Should().BeGreaterThan(spheres.Length + 1000);
        }

        [Fact]
        public void BoxVolumes_OverBoxes_MatchThePairTestOnEveryTree()
        {
            // Arrange
            var boxes = AabbTests.RandomBoxes(2000, 103);
            var queries = VolumeQueryTests.RandomBoxVolumes(60, 104).Select(v => v.Box).ToArray();

            // Act
            int hits = AssertMatchesPairTest<Aabb, AabbOps>(boxes, queries);

            // Assert
            hits.Should().BeGreaterThan(1000);
        }

        [Fact]
        public void CapsuleVolumes_OverCapsules_MatchThePairTestOnEveryTree()
        {
            // Arrange: the volumes are the generator's capsules with a large radius
            var capsules = CapsuleTests.RandomCapsules(2000, 105);
            var queries = CapsuleTests.RandomCapsules(60, 106);
            for (int i = 0; i < queries.Length; i++) queries[i].R = 5e4 + 10 * Math.Abs(queries[i].R);

            // Act
            int hits = AssertMatchesPairTest<Capsule, CapsuleOps>(capsules, queries);

            // Assert
            hits.Should().BeGreaterThan(1000);
        }

        [Fact]
        public void VolumesOfEveryType_OverShapes_MatchThePairTestOnEveryTree()
        {
            // Arrange: a dense mixed scene; the volumes are spheres, boxes, capsules and triangles
            var shapes = ShapeTests.RandomShapes(1500, 107);
            var queries = ShapeTests.RandomShapes(80, 108);

            // Act
            int hits = AssertMatchesPairTest<Shape, ShapeOps>(shapes, queries);

            // Assert
            queries.Select(r => r.Type).Distinct().Should().HaveCount(5);
            hits.Should().BeGreaterThan(200);
        }

        [Fact]
        public void TriangleVolume_OverTriangles_ReportsNothing()
        {
            // Arrange
            var triangles = TriangleTests.RandomTriangles(500, 109);

            // Act
            int hits = AssertMatchesPairTest<Triangle, TriangleOps>(triangles, triangles.Take(20).ToArray());

            // Assert
            hits.Should().Be(0, "two triangles never overlap");
        }

        [Fact]
        public void EachItemAsVolume_ReportsItsOverlappingPairs()
        {
            // Arrange
            var shapes = ShapeTests.RandomShapes(800, 110);
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps>();
            bvh.Build(shapes);
            var expected = new Collect { Pairs = new HashSet<(int, int)>() };
            bvh.ForEachOverlappingPair(ref expected);
            var actual = new HashSet<(int, int)>();

            // Act
            for (int i = 0; i < shapes.Length; i++)
            {
                var volume = new PrimitiveVolume<Shape, ShapeOps>(shapes[i]);
                var hits = new Collect { Hits = new List<int>() };
                bvh.Query(ref volume, ref hits);
                foreach (int j in hits.Hits)
                    if (j != i) actual.Add((i, j)); // a shape with an interior also overlaps itself
            }

            // Assert
            expected.Pairs.Count.Should().BeGreaterThan(200);
            actual.SetEquals(expected.Pairs).Should().BeTrue("the queries and the pair traversal use the same tests");
        }

        [Fact]
        public void InvalidVolume_ReportsNothing()
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(300, 111);
            var boxes = AabbTests.RandomBoxes(300, 112);
            var shapes = ShapeTests.RandomShapes(300, 113);
            var all = new Sphere4(0, 0, 0, 1e9);
            var allBox = new Aabb(-1e9, -1e9, -1e9, 1e9, 1e9, 1e9);

            // Act
            int nanSphere = AssertMatchesPairTest<Sphere4, SphereOps>(spheres, new[] { new Sphere4(double.NaN, 0, 0, 1e9), new Sphere4(0, 0, 0, double.NaN) });
            int badBox = AssertMatchesPairTest<Aabb, AabbOps>(boxes, new[] { new Aabb(1e9, -1e9, -1e9, -1e9, 1e9, 1e9), new Aabb(-1e9, -1e9, double.NaN, 1e9, 1e9, 1e9) });
            int noShape = AssertMatchesPairTest<Shape, ShapeOps>(shapes, new[] { default(Shape), new Shape(all) { Type = (ShapeType)99 } });
            int valid = AssertMatchesPairTest<Sphere4, SphereOps>(spheres, new[] { all }) + AssertMatchesPairTest<Aabb, AabbOps>(boxes, new[] { allBox });

            // Assert
            nanSphere.Should().Be(0);
            badBox.Should().Be(0);
            noShape.Should().Be(0);
            valid.Should().Be(spheres.Length + boxes.Length, "the same volumes without the defect report everything");
        }
    }
}
