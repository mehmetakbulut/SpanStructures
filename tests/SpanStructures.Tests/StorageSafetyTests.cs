using System;
using SpanStructures;
using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>Stale ids, short spans and oversized counts must not make the static API corrupt memory or hang.</summary>
    public class StorageSafetyTests
    {
        private static (DynamicTreeState state, DynamicTreeNode[] nodes, Sphere4[] spheres) NewTree(int capacity = 16)
        {
            var state = default(DynamicTreeState);
            var nodes = new DynamicTreeNode[capacity];
            DynamicTree.Initialize(ref state, nodes);
            return (state, nodes, new Sphere4[capacity]);
        }

        [Fact]
        public void DestroyProxy_FreedId_ChangesNothing()
        {
            // Arrange
            var (state, nodes, spheres) = NewTree();
            DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(0, 0, 0, 1), 0);
            int b = DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(10, 0, 0, 1), 1);
            DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(20, 0, 0, 1), 2);
            DynamicTree.DestroyProxy(ref state, nodes, b).Should().BeTrue();
            var before = state;

            // Act
            bool second = DynamicTree.DestroyProxy(ref state, nodes, b);
            bool outOfRange = DynamicTree.DestroyProxy(ref state, nodes, nodes.Length);
            bool negative = DynamicTree.DestroyProxy(ref state, nodes, -1);
            int created = DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(30, 0, 0, 1), 3);

            // Assert
            second.Should().BeFalse();
            outOfRange.Should().BeFalse();
            negative.Should().BeFalse();
            created.Should().NotBe(DynamicTree.Null);
            state.ProxyCount.Should().Be(before.ProxyCount + 1);
            DynamicTree.Validate(state, nodes).Should().Be(3);
        }

        [Fact]
        public void DestroyProxy_InteriorNodeId_ChangesNothing()
        {
            // Arrange
            var (state, nodes, spheres) = NewTree();
            for (int i = 0; i < 4; i++) DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(10 * i, 0, 0, 1), i);

            // Act
            bool destroyed = DynamicTree.DestroyProxy(ref state, nodes, state.Root);

            // Assert
            destroyed.Should().BeFalse();
            DynamicTree.Validate(state, nodes).Should().Be(4);
        }

        [Fact]
        public void MoveProxy_FreedId_ChangesNothing()
        {
            // Arrange
            var (state, nodes, spheres) = NewTree();
            DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(0, 0, 0, 1), 0);
            int b = DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(10, 0, 0, 1), 1);
            DynamicTree.DestroyProxy(ref state, nodes, b);
            var stale = spheres[b];

            // Act
            bool moved = DynamicTree.MoveProxy(ref state, nodes, spheres, b, new Sphere4(1000, 0, 0, 1));

            // Assert
            moved.Should().BeFalse();
            spheres[b].Should().Be(stale);
            DynamicTree.Validate(state, nodes).Should().Be(1);
            DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(30, 0, 0, 1), 2).Should().NotBe(DynamicTree.Null);
        }

        [Fact]
        public void ProxyMethods_NodeSpanShorterThanCapacity_ChangeNothing()
        {
            // Arrange: 25 proxies use 49 of the 64 nodes
            var (state, nodes, spheres) = NewTree(64);
            var ids = new int[25];
            for (int i = 0; i < ids.Length; i++) ids[i] = DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(i * 10, i % 3, 0, 1), i);
            var snapshot = (DynamicTreeNode[])nodes.Clone();
            var before = state;

            // Act
            bool anyChanged = false;
            for (int length = 0; length < nodes.Length; length++)
            {
                foreach (int id in ids)
                {
                    anyChanged |= DynamicTree.DestroyProxy(ref state, nodes.AsSpan(0, length), id);
                    anyChanged |= DynamicTree.MoveProxy(ref state, nodes.AsSpan(0, length), spheres, id, new Sphere4(1e6, 0, 0, 1));
                }
            }
            int created = DynamicTree.CreateProxy(ref state, nodes.AsSpan(0, nodes.Length - 1), spheres, new Sphere4(0, 0, 0, 1), 99);
            var visitor = new CountVisitor();
            DynamicTree.QuerySphere(state, nodes.AsSpan(0, nodes.Length - 1), spheres, 0, 0, 0, 1e9, ref visitor);

            // Assert
            anyChanged.Should().BeFalse();
            created.Should().Be(DynamicTree.Null);
            visitor.Count.Should().Be(0, "a query over a span shorter than the capacity finds nothing");
            state.Should().Be(before);
            nodes.Should().Equal(snapshot);
            DynamicTree.Validate(state, nodes).Should().Be(ids.Length);
        }

        [Fact]
        public void CreateProxy_PrimitiveSpanShorterThanCapacity_ReturnsNull()
        {
            // Arrange
            var (state, nodes, _) = NewTree();
            var shortSpheres = new Sphere4[nodes.Length - 1];

            // Act
            int id = DynamicTree.CreateProxy(ref state, nodes, shortSpheres, new Sphere4(0, 0, 0, 1), 0);

            // Assert
            id.Should().Be(DynamicTree.Null);
            state.ProxyCount.Should().Be(0);
            state.NodeCount.Should().Be(0);
        }

        [Fact]
        public void NeedsCapacity_HugeRequest_DoesNotOverflow()
        {
            // Arrange
            var (state, _, _) = NewTree();

            // Act and assert: twice each request exceeds int.MaxValue
            DynamicTree.NeedsCapacity(state, int.MaxValue).Should().BeTrue();
            DynamicTree.NeedsCapacity(state, 1_100_000_000).Should().BeTrue();
        }

        [Fact]
        public void MaxNodes_AtAndAboveMaxCount()
        {
            // Act and assert
            FlatBvh.MaxNodes(FlatBvh.MaxCount).Should().Be(int.MaxValue);
            FlatBvh.MaxNodes(FlatBvh.MaxCount + 1).Should().Be(-1);
            FlatBvh.MaxNodes(int.MaxValue).Should().Be(-1);
        }

        [Theory]
        [InlineData(1, 0, 0, 0, 0)]
        [InlineData(0, 1, 0, 0, 0)]
        [InlineData(0, 0, 1, 0, 0)]
        [InlineData(0, 0, 0, 1, 0)]
        [InlineData(0, 0, 0, 0, 1)]
        public void Build_ShortSpan_ReturnsMinusOneAndWritesNothing(int nodesShort, int primsShort, int leafShort, int inputShort, int itemsShort)
        {
            // Arrange
            var input = BvhTestData.RandomSpheres(100, 3);
            var nodes = new FlatBvhNode[FlatBvh.MaxNodes(input.Length) - nodesShort];
            var prims = new Sphere4[input.Length - primsShort];
            var leafToInput = new int[input.Length - leafShort];
            var inputToLeaf = new int[input.Length - inputShort];

            // Act
            int count = FlatBvh.Build(input, nodes, prims, leafToInput, inputToLeaf, new FlatBvhBuildItem[input.Length - itemsShort]);

            // Assert
            count.Should().Be(-1);
            nodes.Should().OnlyContain(n => n.Count == 0 && n.Start == 0);
            prims.Should().OnlyContain(p => p.Equals(default(Sphere4)));
            leafToInput.Should().OnlyContain(i => i == 0);
            inputToLeaf.Should().OnlyContain(i => i == 0);
        }

        [Fact]
        public void Build_ExactSpans_Builds()
        {
            // Arrange
            var input = BvhTestData.RandomSpheres(100, 3);

            // Act
            int count = FlatBvh.Build(input, new FlatBvhNode[FlatBvh.MaxNodes(input.Length)], new Sphere4[input.Length],
                                      new int[input.Length], new int[input.Length], new FlatBvhBuildItem[input.Length]);

            // Assert
            count.Should().BeGreaterThan(0);
        }

        [Fact]
        public void Build_ScratchOfALargerBuild_GivesTheSameTree()
        {
            // Arrange
            var larger = BvhTestData.RandomSpheres(300, 4);
            var input = BvhTestData.RandomSpheres(100, 3);
            var items = new FlatBvhBuildItem[300];
            FlatBvh.Build(larger, new FlatBvhNode[FlatBvh.MaxNodes(300)], new Sphere4[300], new int[300], new int[300], items);
            var nodes = new FlatBvhNode[FlatBvh.MaxNodes(input.Length)];
            var expected = new FlatSphereBvh();
            expected.Build(input);

            // Act
            int count = FlatBvh.Build(input, nodes, new Sphere4[input.Length], new int[input.Length], new int[input.Length], items);

            // Assert
            nodes.AsSpan(0, count).ToArray().Should().Equal(expected.Nodes.ToArray());
        }

        [Theory]
        [InlineData(double.NaN, 0, 0)]
        [InlineData(0, double.NaN, 0)]
        [InlineData(double.PositiveInfinity, 0, 0)]
        public void RayEnter_NonFiniteOrigin_Misses(double ox, double oy, double oz)
        {
            // Arrange
            var box = new Box3 { MinX = -1, MinY = -1, MinZ = -1, MaxX = 1, MaxY = 1, MaxZ = 1 };
            var ray = new RayQuery(ox, oy, oz, 0.6, 0.8, 0);

            // Act and assert
            box.RayEnter(ray.OX, ray.OY, ray.OZ, ray.IX, ray.IY, ray.IZ, double.PositiveInfinity)
                .Should().Be(double.PositiveInfinity);
        }

        [Fact]
        public void RayEnter_NaNBox_Misses()
        {
            // Arrange
            var box = new Box3 { MinX = double.NaN, MinY = -1, MinZ = -1, MaxX = 1, MaxY = 1, MaxZ = 1 };
            var ray = new RayQuery(-5, 0.1, 0.1, 1, 0, 0);

            // Act and assert
            box.RayEnter(ray.OX, ray.OY, ray.OZ, ray.IX, ray.IY, ray.IZ, double.PositiveInfinity)
                .Should().Be(double.PositiveInfinity);
        }

        [Fact]
        public void RayEnter_FiniteHit_ReturnsEntry()
        {
            // Arrange
            var box = new Box3 { MinX = -1, MinY = -1, MinZ = -1, MaxX = 1, MaxY = 1, MaxZ = 1 };
            var ray = new RayQuery(-5, 0.1, 0.1, 1, 0, 0);

            // Act and assert
            box.RayEnter(ray.OX, ray.OY, ray.OZ, ray.IX, ray.IY, ray.IZ, double.PositiveInfinity).Should().Be(4);
            box.RayEnter(ray.OX, ray.OY, ray.OZ, ray.IX, ray.IY, ray.IZ, 3).Should().Be(double.PositiveInfinity);
        }
    }
}
