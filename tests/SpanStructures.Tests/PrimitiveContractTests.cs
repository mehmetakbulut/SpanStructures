using System.Linq;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    public class PrimitiveContractTests
    {
        [Fact]
        public void SphereOps_FollowsPrimitiveContract()
        {
            // Arrange: finite spheres, a third with negative and some with zero radius, plus coincident ones
            var spheres = BvhTestData.RandomSpheres(150, 41);
            for (int i = 0; i < spheres.Length; i += 3) spheres[i].R = -spheres[i].R;
            for (int i = 1; i < spheres.Length; i += 10) spheres[i].R = 0;
            spheres[2] = spheres[5];
            var queries = BvhTestData.RandomQueries(spheres, 60, 42, minR: -2e4, maxR: 1e5);

            // Act
            var errors = PrimitiveHarness<Sphere4, SphereOps>.CheckContract(spheres, queries, 1e-6,
                (s, k) => new Sphere4(s.X * k, s.Y * k, s.Z * k, s.R * k), fatExempt: s => s.R < 0); // legacy fat box, see SphereOps.FatBounds

            // Assert
            errors.Should().BeEmpty();
        }

        [Fact]
        public void GenericCore_OverSpheres_DoesNotAllocate()
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(3000, 43);
            var moved = spheres.Select(s => new Sphere4(s.X + 1e5, s.Y, s.Z, s.R)).ToArray();

            // Act
            long allocated = PrimitiveHarness<Sphere4, SphereOps>.AllocatedBytes(spheres, moved);

            // Assert
            allocated.Should().Be(0);
        }
    }
}
