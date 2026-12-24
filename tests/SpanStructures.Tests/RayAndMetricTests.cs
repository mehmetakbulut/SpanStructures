using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    public class RayAndMetricTests
    {
        private static readonly Sphere4[] Row = { new Sphere4(10, 0, 0, 1), new Sphere4(20, 0, 0, 1) };

        [Theory]
        [InlineData(9.0, 0, 9.0)]
        [InlineData(8.999, -1, 8.999)]
        [InlineData(double.PositiveInfinity, 0, 9.0)]
        public void FlatSphereBvh_RayCastClosest_IsClosedAtMaxT(double maxT, int expected, double expectedT)
        {
            // Arrange
            var bvh = new FlatSphereBvh();
            bvh.Build(Row);

            // Act
            int hit = bvh.RayCastClosest(0, 0, 0, 1, 0, 0, maxT, out double t);

            // Assert
            hit.Should().Be(expected);
            t.Should().Be(expectedT);
        }

        [Theory]
        [InlineData(9.0, 7, 9.0)]
        [InlineData(8.999, -1, 8.999)]
        [InlineData(double.PositiveInfinity, 7, 9.0)]
        public void DynamicSphereTree_RayCastClosest_IsClosedAtMaxT(double maxT, int expected, double expectedT)
        {
            // Arrange
            var tree = new DynamicSphereTree();
            tree.CreateProxy(Row[0], 7);
            tree.CreateProxy(Row[1], 8);

            // Act
            int hit = tree.RayCastClosest(0, 0, 0, 1, 0, 0, maxT, out double t);

            // Assert
            hit.Should().Be(expected);
            t.Should().Be(expectedT);
        }

        [Fact]
        public void RayCastClosest_OriginInsideHitsWithZeroMaxT()
        {
            // Arrange
            var bvh = new FlatSphereBvh();
            bvh.Build(Row);
            var tree = new DynamicSphereTree();
            tree.CreateProxy(Row[0], 3);

            // Act
            int flat = bvh.RayCastClosest(10, 0, 0, 1, 0, 0, 0, out double flatT);
            int dynamic = tree.RayCastClosest(10, 0, 0, 1, 0, 0, 0, out double dynamicT);

            // Assert
            flat.Should().Be(0);
            flatT.Should().Be(0);
            dynamic.Should().Be(3);
            dynamicT.Should().Be(0);
        }

        [Fact]
        public void RayCastClosest_MissWithInfiniteMaxT_ReturnsNone()
        {
            // Arrange
            var bvh = new FlatSphereBvh();
            bvh.Build(Row);
            var tree = new DynamicSphereTree();
            tree.CreateProxy(Row[0], 3);

            // Act
            int flat = bvh.RayCastClosest(0, 5, 0, 1, 0, 0, double.PositiveInfinity, out _);
            int dynamic = tree.RayCastClosest(0, 5, 0, 1, 0, 0, double.PositiveInfinity, out _);

            // Assert
            flat.Should().Be(-1);
            dynamic.Should().Be(-1);
        }

        [Theory]
        [InlineData(-5, -3)]
        [InlineData(-3, -5)]
        public void DynamicSphereTree_RayCastClosest_TiesGoToLowestNegativeUserData(int first, int second)
        {
            // Arrange: two identical spheres, so both hits tie
            var tree = new DynamicSphereTree();
            tree.CreateProxy(Row[0], first);
            tree.CreateProxy(Row[0], second);

            // Act
            int hit = tree.RayCastClosest(0, 0, 0, 1, 0, 0, 100, out double t);

            // Assert
            hit.Should().Be(-5);
            t.Should().Be(9);
        }

        [Fact]
        public void SahCost_IsFiniteWhenALeafHoldsOnlyInvalidPrimitives()
        {
            // Arrange: the second triangle is degenerate, so its leaf box is empty
            var bvh = new FlatPrimitiveBvh<Triangle, TriangleOps> { LeafSize = 1 };
            bvh.Build(new[]
            {
                new Triangle(0, 0, 0, 1, 0, 0, 0, 1, 1),
                new Triangle(5, 5, 5, 5, 5, 5, 5, 5, 5),
                new Triangle(9, 0, 0, 10, 0, 0, 9, 1, 1),
            });

            // Act
            double cost = bvh.SahCost;

            // Assert
            double.IsFinite(cost).Should().BeTrue();
            cost.Should().BeGreaterThan(0);
        }
    }
}
