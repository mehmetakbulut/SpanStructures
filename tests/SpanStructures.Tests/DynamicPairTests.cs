using System;
using System.Collections.Generic;
using System.Linq;
using FluentAssertions;
using SpanStructures;
using Xunit;
using ShapeOps = SpanStructures.ShapeOps<SpanStructures.Shape, SpanStructures.ShapeLayout>;

namespace SpanStructures.Tests
{
    /// <summary>ForEachOverlappingPair on the dynamic tree, against the flat tree and a test of every pair.</summary>
    public class DynamicPairTests
    {
        private struct PairList : IPairVisitor
        {
            public List<(int, int)> Pairs;
            public void Pair(int a, int b) => Pairs.Add(a < b ? (a, b) : (b, a));
        }

        private static (int, int)[] Pairs<T, TOps>(DynamicPrimitiveTree<T, TOps> tree) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var v = new PairList { Pairs = new List<(int, int)>() };
            tree.ForEachOverlappingPair(ref v);
            return v.Pairs.OrderBy(p => p).ToArray();
        }

        private static (int, int)[] Pairs<T, TOps>(FlatPrimitiveBvh<T, TOps> bvh) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var v = new PairList { Pairs = new List<(int, int)>() };
            bvh.ForEachOverlappingPair(ref v);
            return v.Pairs.OrderBy(p => p).ToArray();
        }

        /// <summary>
        /// Creates the proxies, moves each by a step inside or outside its margin, and compares the pairs after every phase
        /// with a flat tree over the same primitives. The pair lists are sorted, so a pair reported twice also fails.
        /// </summary>
        private static void MatchesFlatTree<T, TOps>(T[] prims, T[] moved, double marginAbsolute, bool expectPairs)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            // Arrange
            var tree = new DynamicPrimitiveTree<T, TOps>(4, marginAbsolute, marginRelative: 0.1);
            var flat = new FlatPrimitiveBvh<T, TOps>();
            var proxies = new int[prims.Length];

            // Act
            for (int i = 0; i < prims.Length; i++) proxies[i] = tree.CreateProxy(prims[i], i);
            var created = Pairs(tree);
            flat.Build(prims);
            var expectedCreated = Pairs(flat);
            for (int i = 0; i < prims.Length; i++) tree.MoveProxy(proxies[i], moved[i]);
            var afterMove = Pairs(tree);
            flat.Build(moved);
            var expectedAfterMove = Pairs(flat);
            for (int i = 0; i < prims.Length; i += 2) tree.DestroyProxy(proxies[i]);
            var afterDestroy = Pairs(tree);

            // Assert
            created.Should().Equal(expectedCreated);
            afterMove.Should().Equal(expectedAfterMove);
            afterDestroy.Should().Equal(expectedAfterMove.Where(p => p.Item1 % 2 == 1 && p.Item2 % 2 == 1));
            if (expectPairs)
            {
                created.Should().NotBeEmpty();
                afterDestroy.Should().NotBeEmpty();
                afterMove.Should().NotEqual(created, "the moves must change the pairs");
            }
            tree.Reinserts.Should().BeInRange(1, prims.Length - 1, "some moves stay inside the margin and some leave it");
        }

        /// <summary>Every third element comes from <paramref name="far"/>, the others from <paramref name="near"/>.</summary>
        private static T[] Mix<T>(T[] near, T[] far) => near.Select((p, i) => i % 3 == 0 ? far[i] : p).ToArray();

        [Fact]
        public void DynamicPairs_Spheres_MatchFlatTree()
        {
            var spheres = BvhTestData.RandomSpheres(700, 700, side: 2e5);
            spheres[7] = new Sphere4(double.NaN, 0, 0, 100);
            spheres[17] = new Sphere4(0, 0, 0, double.PositiveInfinity);
            spheres[28] = new Sphere4(1e4, 0, 0, -3000);
            for (int i = 40; i < 60; i++) spheres[i] = new Sphere4(1000 * (i % 4), 0, 0, 500);
            var nudged = spheres.Select(s => new Sphere4(s.X + 50, s.Y, s.Z, s.R)).ToArray();
            MatchesFlatTree<Sphere4, SphereOps>(spheres, Mix(nudged, BvhTestData.RandomSpheres(700, 701, side: 2e5)), 100, expectPairs: true);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(100)]
        public void DynamicPairs_OneOrTwoProxies_RootIsALeafOrTheOnlyInteriorNode(double margin)
        {
            // Arrange
            var tree = new DynamicSphereTree(4, marginAbsolute: margin);

            // Act
            int a = tree.CreateProxy(new Sphere4(0, 0, 0, 2), 11);
            var one = Pairs(tree);
            int b = tree.CreateProxy(new Sphere4(3, 0, 0, 2), 12);
            var overlapping = Pairs(tree);
            tree.MoveProxy(b, new Sphere4(300, 0, 0, 2));
            var apart = Pairs(tree);
            tree.MoveProxy(a, new Sphere4(299, 1, 0, 2));
            var together = Pairs(tree);

            // Assert
            one.Should().BeEmpty();
            overlapping.Should().Equal((11, 12));
            apart.Should().BeEmpty();
            together.Should().Equal((11, 12));
        }

        [Fact]
        public void DynamicPairs_Boxes_MatchFlatTree()
        {
            var boxes = AabbTests.RandomBoxes(700, 81, side: 2e5);
            var nudged = boxes.Select(b => new Aabb(b.MinX + 50, b.MinY, b.MinZ, b.MaxX + 50, b.MaxY, b.MaxZ)).ToArray();
            MatchesFlatTree<Aabb, AabbOps>(boxes, Mix(nudged, AabbTests.RandomBoxes(700, 82, side: 2e5)), 100, expectPairs: true);
        }

        [Fact]
        public void DynamicPairs_Capsules_MatchFlatTree()
        {
            var caps = CapsuleTests.RandomCapsules(700, 83, side: 2e5);
            var nudged = caps.Select(c => new Capsule(c.AX + 50, c.AY, c.AZ, c.BX + 50, c.BY, c.BZ, c.R)).ToArray();
            MatchesFlatTree<Capsule, CapsuleOps>(caps, Mix(nudged, CapsuleTests.RandomCapsules(700, 84, side: 2e5)), 100, expectPairs: true);
        }

        [Fact]
        public void DynamicPairs_Shapes_MatchFlatTree()
        {
            var shapes = ShapeTests.RandomShapes(700, 85, side: 2e5);
            var other = ShapeTests.RandomShapes(700, 86, side: 2e5);
            MatchesFlatTree<Shape, ShapeOps>(shapes, shapes.Select((s, i) => i % 3 == 0 ? other[i] : s).ToArray(), 100, expectPairs: true);
        }

        [Fact]
        public void DynamicPairs_Triangles_ReportNothing()
        {
            // Arrange
            var tree = new DynamicPrimitiveTree<Triangle, TriangleOps>(4, marginAbsolute: 100);
            foreach (var (t, i) in TriangleTests.RandomTriangles(300, 87, side: 1e5).Select((t, i) => (t, i))) tree.CreateProxy(t, i);

            // Act
            var pairs = Pairs(tree);

            // Assert
            pairs.Should().BeEmpty("triangles have no interior");
        }

        [Fact]
        public void DynamicPairs_ReportUserData_AndTestPrimitivesNotFatBoxes()
        {
            // Arrange: the fat boxes of a and b overlap, the spheres do not until b moves inside its margin
            var tree = new DynamicSphereTree(4, marginAbsolute: 10);
            int a = tree.CreateProxy(new Sphere4(0, 0, 0, 1), 100);
            int b = tree.CreateProxy(new Sphere4(5, 0, 0, 1), -200);
            tree.CreateProxy(new Sphere4(500, 0, 0, 1), 300);

            // Act
            var apart = Pairs(tree);
            bool reinserted = tree.MoveProxy(b, new Sphere4(1.5, 0, 0, 1));
            var overlapping = Pairs(tree);
            tree.DestroyProxy(a);
            var afterDestroy = Pairs(tree);

            // Assert
            apart.Should().BeEmpty();
            reinserted.Should().BeFalse("the move stays inside the fat box");
            overlapping.Should().Equal((-200, 100));
            afterDestroy.Should().BeEmpty();
        }
    }
}
