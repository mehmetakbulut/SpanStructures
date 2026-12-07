using System;
using System.Linq;
using SpanStructures;
using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>Members of the managed owners that mirror the native owners.</summary>
    public class OwnerApiTests
    {
        [Fact]
        public void FlatGet_ReturnsInputElement()
        {
            // Arrange
            var input = BvhTestData.RandomSpheres(200, 5);
            var bvh = new FlatSphereBvh();

            // Act
            bvh.Build(input);

            // Assert
            Enumerable.Range(0, input.Length).Select(i => bvh.Get(i)).Should().Equal(input);
            bvh.InputToLeaf.Length.Should().Be(input.Length);
            for (int i = 0; i < input.Length; i++) bvh.LeafToInput[bvh.InputToLeaf[i]].Should().Be(i);
            FluentActions.Invoking(() => bvh.Get(input.Length)).Should().Throw<ArgumentOutOfRangeException>();
        }

        [Theory]
        [InlineData(1e3, false)]
        [InlineData(1e6, true)]
        public void FlatUpdate_MatchesSetThenRefitOrRebuild(double jitter, bool expectRebuild)
        {
            // Arrange
            var input = BvhTestData.RandomSpheres(500, 9);
            var rng = new Random(2);
            var moved = input.Select(s => new Sphere4(s.X + (rng.NextDouble() - 0.5) * jitter, s.Y + (rng.NextDouble() - 0.5) * jitter,
                                                       s.Z + (rng.NextDouble() - 0.5) * jitter, s.R)).ToArray();
            var updated = new FlatSphereBvh();
            var reference = new FlatSphereBvh();
            updated.Build(input);
            reference.Build(input);

            // Act
            bool rebuilt = updated.Update(moved);
            for (int i = 0; i < moved.Length; i++) reference.Set(i, moved[i]);
            bool referenceRebuilt = reference.RefitOrRebuild();

            // Assert
            rebuilt.Should().Be(referenceRebuilt).And.Be(expectRebuild);
            updated.Nodes.ToArray().Should().Equal(reference.Nodes.ToArray());
            updated.LeafToInput.ToArray().Should().Equal(reference.LeafToInput.ToArray());
            updated.SahCost.Should().Be(reference.SahCost);
            updated.Degradation.Should().Be(reference.Degradation);
        }

        [Fact]
        public void FlatUpdate_AliasedOrResizedInput()
        {
            // Arrange
            var input = BvhTestData.RandomSpheres(100, 4);
            var aliased = new FlatSphereBvh();
            var copied = new FlatSphereBvh();
            aliased.Build(input);
            copied.Build(input);

            // Act: update each tree from its own primitives, in place and from a copy
            bool aliasedRebuilt = aliased.Update(aliased.Primitives);
            bool copiedRebuilt = copied.Update(copied.Primitives.ToArray());

            // Assert
            aliasedRebuilt.Should().Be(copiedRebuilt);
            aliased.Nodes.ToArray().Should().Equal(copied.Nodes.ToArray());
            aliased.Primitives.ToArray().Should().Equal(copied.Primitives.ToArray());
            aliased.Update(input.AsSpan(0, 50)).Should().BeTrue("a new length rebuilds");
            aliased.Count.Should().Be(50);
        }

        [Fact]
        public void DynamicReserve_IsProxy_Capacity()
        {
            // Arrange
            var tree = new DynamicSphereTree(capacity: 4);

            // Act
            tree.Reserve(100);
            int capacity = tree.Capacity;
            var ids = Enumerable.Range(0, 100).Select(i => tree.CreateProxy(new Sphere4(i * 10, 0, 0, 1), i)).ToArray();
            tree.DestroyProxy(ids[7]);

            // Assert
            capacity.Should().BeGreaterOrEqualTo(200);
            tree.Capacity.Should().Be(capacity, "reserved storage needs no further growth");
            tree.IsProxy(ids[0]).Should().BeTrue();
            tree.IsProxy(ids[7]).Should().BeFalse();
            tree.IsProxy(-1).Should().BeFalse();
            tree.IsProxy(tree.Root()).Should().BeFalse("interior nodes are not proxies");
            tree.Nodes.Length.Should().Be(tree.Capacity);
            tree.Primitives[ids[3]].Should().Be(new Sphere4(30, 0, 0, 1));
            tree.State.ProxyCount.Should().Be(99);
            FluentActions.Invoking(() => tree.Reserve(int.MaxValue)).Should().Throw<ArgumentOutOfRangeException>();
        }
    }

    internal static class DynamicTreeTestExtensions
    {
        public static int Root<T, TOps>(this DynamicPrimitiveTree<T, TOps> tree) where T : unmanaged where TOps : struct, IPrimitiveOps<T> =>
            tree.State.Root;
    }
}
