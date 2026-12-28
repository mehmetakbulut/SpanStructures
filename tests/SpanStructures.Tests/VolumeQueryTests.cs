using System;
using System.Collections.Generic;
using System.Linq;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>
    /// <c>Query</c> with caller-defined volumes on both trees: box and frustum volumes against brute force, on trees of
    /// different shapes, with invalid items, empty trees and early stop.
    /// </summary>
    public class VolumeQueryTests
    {
        private const double Side = BvhTestData.Side;

        private struct Collect : IHitVisitor
        {
            public List<int> Hits;
            public bool Hit(int index) { Hits.Add(index); return true; }
        }

        private struct StopAfter : IHitVisitor
        {
            public int Limit, Calls;
            public bool Hit(int index) => ++Calls < Limit;
        }

        /// <summary>A box volume that counts its calls, to show that the tree passes the volume by reference and prunes.</summary>
        private struct CountingBox : IVolumeQuery<Sphere4>
        {
            public BoxVolume Inner;
            public int NodeTests, ItemTests;
            public bool MayOverlap(in Box3 nodeBox) { NodeTests++; return Inner.MayOverlap(nodeBox); }
            public bool Overlaps(in Sphere4 item) { ItemTests++; return Inner.Overlaps(item); }
        }

        private static List<int> Flat<T, TOps, TQ>(FlatPrimitiveBvh<T, TOps> bvh, TQ volume)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TQ : struct, IVolumeQuery<T>
        {
            var v = new Collect { Hits = new List<int>() };
            bvh.Query(ref volume, ref v);
            return v.Hits;
        }

        private static List<int> Dynamic<T, TOps, TQ>(DynamicPrimitiveTree<T, TOps> tree, TQ volume)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TQ : struct, IVolumeQuery<T>
        {
            var v = new Collect { Hits = new List<int>() };
            tree.Query(ref volume, ref v);
            return v.Hits;
        }

        /// <summary>
        /// Runs every volume on flat trees with leaf sizes 1, 4 and 16 and on a dynamic tree with fat boxes. Each must
        /// report exactly the items the volume's exact test accepts, so the result does not depend on the tree.
        /// Returns the number of hits per volume.
        /// </summary>
        internal static int[] AssertMatchesBruteForce<T, TOps, TQ>(T[] items, TQ[] volumes)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TQ : struct, IVolumeQuery<T>
        {
            var flats = new[] { 1, 4, 16 }.Select(leafSize =>
            {
                var bvh = new FlatPrimitiveBvh<T, TOps> { LeafSize = leafSize };
                bvh.Build(items);
                return bvh;
            }).ToArray();
            var dynamic = new DynamicPrimitiveTree<T, TOps>(marginAbsolute: 2000, marginRelative: 0.1);
            for (int i = 0; i < items.Length; i++) dynamic.CreateProxy(items[i], i);

            var counts = new int[volumes.Length];
            for (int q = 0; q < volumes.Length; q++)
            {
                TQ volume = volumes[q];
                int[] expected = Enumerable.Range(0, items.Length).Where(i => volume.Overlaps(items[i])).ToArray();
                foreach (var bvh in flats)
                    BvhTestData.Sorted(Flat(bvh, volume)).Should().Equal(expected, $"flat tree with leaf size {bvh.LeafSize}, volume {q}");
                BvhTestData.Sorted(Dynamic(dynamic, volume)).Should().Equal(expected, $"dynamic tree, volume {q}");
                counts[q] = expected.Length;
            }
            return counts;
        }

        /// <summary>Random volumes hit some items and miss others; otherwise the comparison proves little.</summary>
        internal static void AssertSelective(int[] counts, int items)
        {
            counts.Count(c => c > 0).Should().BeGreaterThan(counts.Length / 2, "most volumes should hit something");
            counts.Max().Should().BeLessThan(items, "no random volume should hit everything");
        }

        internal static BoxVolume[] RandomBoxVolumes(int count, int seed)
        {
            var rng = new Random(seed);
            var v = new BoxVolume[count];
            for (int i = 0; i < count; i++)
            {
                double x = (rng.NextDouble() - 0.5) * Side, y = (rng.NextDouble() - 0.5) * Side, z = (rng.NextDouble() - 0.5) * Side;
                double hx = 2e4 + rng.NextDouble() * 2e5, hy = 2e4 + rng.NextDouble() * 2e5, hz = 2e4 + rng.NextDouble() * 2e5;
                v[i].Box = new Aabb(x - hx, y - hy, z - hz, x + hx, y + hy, z + hz);
            }
            return v;
        }

        /// <summary>Perspective frusta with the eye inside the scene and a random view direction.</summary>
        internal static PlaneCullingVolume[] RandomFrustumVolumes(int count, int seed)
        {
            var rng = new Random(seed);
            var v = new PlaneCullingVolume[count];
            for (int i = 0; i < count; i++)
            {
                double ex = (rng.NextDouble() - 0.5) * Side, ey = (rng.NextDouble() - 0.5) * Side, ez = (rng.NextDouble() - 0.5) * Side;
                double fx = rng.NextDouble() - 0.5, fy = rng.NextDouble() - 0.5, fz = rng.NextDouble() - 0.5;
                Normalize(ref fx, ref fy, ref fz);
                // right = forward x a random vector, up = right x forward
                double ax = rng.NextDouble() - 0.5, ay = rng.NextDouble() - 0.5, az = rng.NextDouble() - 0.5;
                double rx = fy * az - fz * ay, ry = fz * ax - fx * az, rz = fx * ay - fy * ax;
                Normalize(ref rx, ref ry, ref rz);
                double ux = ry * fz - rz * fy, uy = rz * fx - rx * fz, uz = rx * fy - ry * fx;
                double near = 1e3 + rng.NextDouble() * 2e4, far = near + 1e5 + rng.NextDouble() * 6e5;
                double tanH = 0.3 + rng.NextDouble() * 0.6, tanV = 0.2 + rng.NextDouble() * 0.5;
                v[i] = new PlaneCullingVolume
                {
                    P0 = Plane(fx, fy, fz, ex + fx * near, ey + fy * near, ez + fz * near),
                    P1 = Plane(-fx, -fy, -fz, ex + fx * far, ey + fy * far, ez + fz * far),
                    P2 = Plane(fx * tanH + rx, fy * tanH + ry, fz * tanH + rz, ex, ey, ez),
                    P3 = Plane(fx * tanH - rx, fy * tanH - ry, fz * tanH - rz, ex, ey, ez),
                    P4 = Plane(fx * tanV + ux, fy * tanV + uy, fz * tanV + uz, ex, ey, ez),
                    P5 = Plane(fx * tanV - ux, fy * tanV - uy, fz * tanV - uz, ex, ey, ez),
                };
            }
            return v;
        }

        /// <summary>The box as six axis-aligned planes, whose zero normal components give 0 * infinity on unbounded node boxes.</summary>
        internal static PlaneCullingVolume AxisAlignedFrustum(in Aabb b) => new PlaneCullingVolume
        {
            P0 = new HalfSpace { NX = 1, D = -b.MinX }, P1 = new HalfSpace { NX = -1, D = b.MaxX },
            P2 = new HalfSpace { NY = 1, D = -b.MinY }, P3 = new HalfSpace { NY = -1, D = b.MaxY },
            P4 = new HalfSpace { NZ = 1, D = -b.MinZ }, P5 = new HalfSpace { NZ = -1, D = b.MaxZ },
        };

        /// <summary>The half space on the side of the normal, through the point.</summary>
        private static HalfSpace Plane(double nx, double ny, double nz, double px, double py, double pz)
        {
            Normalize(ref nx, ref ny, ref nz);
            return new HalfSpace { NX = nx, NY = ny, NZ = nz, D = -(nx * px + ny * py + nz * pz) };
        }

        private static void Normalize(ref double x, ref double y, ref double z)
        {
            double l = Math.Sqrt(x * x + y * y + z * z);
            x /= l; y /= l; z /= l;
        }

        private static readonly Aabb Everything = new Aabb(-1e9, -1e9, -1e9, 1e9, 1e9, 1e9);

        [Fact]
        public void BoxAndFrustum_OverSpheres_MatchBruteForceOnEveryTree()
        {
            // Arrange: a fifth of the radii are negative
            var spheres = BvhTestData.RandomSpheres(2000, 71, minR: -5000);

            // Act + Assert
            AssertSelective(AssertMatchesBruteForce<Sphere4, SphereOps, BoxVolume>(spheres, RandomBoxVolumes(60, 72)), spheres.Length);
            AssertSelective(AssertMatchesBruteForce<Sphere4, SphereOps, PlaneCullingVolume>(spheres, RandomFrustumVolumes(60, 73)), spheres.Length);
        }

        [Fact]
        public void BoxAndFrustum_OverAabbs_MatchBruteForceOnEveryTree()
        {
            // Arrange
            var boxes = AabbTests.RandomBoxes(2000, 74);

            // Act + Assert
            AssertSelective(AssertMatchesBruteForce<Aabb, AabbOps, BoxVolume>(boxes, RandomBoxVolumes(60, 75)), boxes.Length);
            AssertSelective(AssertMatchesBruteForce<Aabb, AabbOps, PlaneCullingVolume>(boxes, RandomFrustumVolumes(60, 76)), boxes.Length);
        }

        [Fact]
        public void BoxAndFrustum_OverCapsules_MatchBruteForceOnEveryTree()
        {
            // Arrange
            var capsules = CapsuleTests.RandomCapsules(2000, 77);

            // Act + Assert
            AssertSelective(AssertMatchesBruteForce<Capsule, CapsuleOps, BoxVolume>(capsules, RandomBoxVolumes(60, 78)), capsules.Length);
            AssertSelective(AssertMatchesBruteForce<Capsule, CapsuleOps, PlaneCullingVolume>(capsules, RandomFrustumVolumes(60, 79)), capsules.Length);
        }

        [Fact]
        public void BoxAndFrustum_OverTriangles_MatchBruteForceOnEveryTree()
        {
            // Arrange
            var triangles = TriangleTests.RandomTriangles(2000, 80);

            // Act + Assert
            AssertSelective(AssertMatchesBruteForce<Triangle, TriangleOps, BoxVolume>(triangles, RandomBoxVolumes(60, 81)), triangles.Length);
            AssertSelective(AssertMatchesBruteForce<Triangle, TriangleOps, PlaneCullingVolume>(triangles, RandomFrustumVolumes(60, 82)), triangles.Length);
        }

        [Fact]
        public void NaNSpheres_AreNeverReported_AndAnUnboundedSphereAlwaysIs()
        {
            // Arrange: every fourth sphere has a NaN in one field; one sphere covers everything
            var spheres = BvhTestData.RandomSpheres(600, 83);
            for (int i = 0; i < spheres.Length; i += 4)
            {
                if (i % 16 == 0) spheres[i].X = double.NaN;
                else if (i % 16 == 4) spheres[i].Y = double.NaN;
                else if (i % 16 == 8) spheres[i].Z = double.NaN;
                else spheres[i].R = double.NaN;
            }
            spheres[1].R = double.PositiveInfinity;
            int[] valid = Enumerable.Range(0, spheres.Length).Where(i => i % 4 != 0).ToArray();
            var boxes = RandomBoxVolumes(40, 84).Append(new BoxVolume { Box = Everything }).ToArray();
            var frusta = RandomFrustumVolumes(40, 85).Append(AxisAlignedFrustum(Everything)).ToArray();

            // Act
            int[] boxCounts = AssertMatchesBruteForce<Sphere4, SphereOps, BoxVolume>(spheres, boxes);
            int[] frustumCounts = AssertMatchesBruteForce<Sphere4, SphereOps, PlaneCullingVolume>(spheres, frusta);

            // Assert: the volume around the scene reports every valid sphere, and every volume the unbounded one
            boxCounts.Last().Should().Be(valid.Length);
            frustumCounts.Last().Should().Be(valid.Length);
            boxCounts.Should().OnlyContain(c => c >= 1);
            frustumCounts.Should().OnlyContain(c => c >= 1);
            valid.Should().OnlyContain(i => boxes.Last().Overlaps(spheres[i]) && frusta.Last().Overlaps(spheres[i]));
        }

        [Fact]
        public void InvalidBoxesCapsulesAndTriangles_AreNeverReported()
        {
            // Arrange: every fifth item is invalid; the generators also add flat boxes and collinear triangles
            var boxes = AabbTests.RandomBoxes(600, 86);
            var capsules = CapsuleTests.RandomCapsules(600, 87);
            var triangles = TriangleTests.RandomTriangles(600, 88);
            for (int i = 0; i < 600; i += 5)
            {
                if (i % 10 == 0) (boxes[i].MinX, boxes[i].MaxX) = (boxes[i].MaxX + 1, boxes[i].MinX);
                else boxes[i].MaxZ = double.NaN;
                if (i % 10 == 0) capsules[i].AX = double.NaN;
                else capsules[i].R = double.NaN;
                if (i % 10 == 0) triangles[i].BY = double.NaN;
                else triangles[i] = new Triangle(triangles[i].AX, triangles[i].AY, triangles[i].AZ, triangles[i].AX, triangles[i].AY, triangles[i].AZ,
                                                 triangles[i].CX, triangles[i].CY, triangles[i].CZ);
            }
            var boxVolumes = RandomBoxVolumes(30, 89).Append(new BoxVolume { Box = Everything }).ToArray();
            var frusta = RandomFrustumVolumes(30, 90).Append(AxisAlignedFrustum(Everything)).ToArray();

            // Act
            int[][] counts =
            {
                AssertMatchesBruteForce<Aabb, AabbOps, BoxVolume>(boxes, boxVolumes),
                AssertMatchesBruteForce<Aabb, AabbOps, PlaneCullingVolume>(boxes, frusta),
                AssertMatchesBruteForce<Capsule, CapsuleOps, BoxVolume>(capsules, boxVolumes),
                AssertMatchesBruteForce<Capsule, CapsuleOps, PlaneCullingVolume>(capsules, frusta),
                AssertMatchesBruteForce<Triangle, TriangleOps, BoxVolume>(triangles, boxVolumes),
                AssertMatchesBruteForce<Triangle, TriangleOps, PlaneCullingVolume>(triangles, frusta),
            };

            // Assert: the volume around the scene reports no invalid item, and most of the others
            for (int i = 0; i < 600; i += 5)
            {
                boxVolumes.Last().Overlaps(boxes[i]).Should().BeFalse($"box {i} is invalid");
                frusta.Last().Overlaps(boxes[i]).Should().BeFalse($"box {i} is invalid");
                boxVolumes.Last().Overlaps(capsules[i]).Should().BeFalse($"capsule {i} is invalid");
                frusta.Last().Overlaps(capsules[i]).Should().BeFalse($"capsule {i} is invalid");
                boxVolumes.Last().Overlaps(triangles[i]).Should().BeFalse($"triangle {i} is invalid");
                frusta.Last().Overlaps(triangles[i]).Should().BeFalse($"triangle {i} is invalid");
            }
            counts.Should().OnlyContain(c => c.Last() > 300 && c.Last() <= 480);
        }

        [Fact]
        public void SphereAsVolume_MatchesQuerySphere_InHitsAndOrder()
        {
            // Arrange: triangles, where QuerySphere needs its slack
            var triangles = TriangleTests.RandomTriangles(1500, 91);
            var bvh = new FlatPrimitiveBvh<Triangle, TriangleOps>();
            bvh.Build(triangles);
            var tree = new DynamicPrimitiveTree<Triangle, TriangleOps>(marginAbsolute: 500);
            for (int i = 0; i < triangles.Length; i++) tree.CreateProxy(triangles[i], i);
            var rng = new Random(92);
            long total = 0;

            for (int q = 0; q < 200; q++)
            {
                double x = (rng.NextDouble() - 0.5) * Side, y = (rng.NextDouble() - 0.5) * Side, z = (rng.NextDouble() - 0.5) * Side;
                double r = rng.NextDouble() * 1.5e5;
                var flatExpected = new Collect { Hits = new List<int>() };
                var dynamicExpected = new Collect { Hits = new List<int>() };

                // Act
                bvh.QuerySphere(x, y, z, r, ref flatExpected);
                tree.QuerySphere(x, y, z, r, ref dynamicExpected);
                var volume = new SphereVolume<Triangle, TriangleOps>(x, y, z, r);

                // Assert
                Flat(bvh, volume).Should().Equal(flatExpected.Hits, $"flat tree, query {q}");
                Dynamic(tree, volume).Should().Equal(dynamicExpected.Hits, $"dynamic tree, query {q}");
                total += flatExpected.Hits.Count;
            }
            total.Should().BeGreaterThan(200);
        }

        [Fact]
        public void EmptyTrees_ReportNothing()
        {
            // Arrange
            var volume = new BoxVolume { Box = Everything };
            var count = new CountVisitor();
            var neverBuilt = new FlatSphereBvh();
            var builtEmpty = new FlatSphereBvh();
            builtEmpty.Build(ReadOnlySpan<Sphere4>.Empty);
            var emptied = new DynamicSphereTree();
            emptied.DestroyProxy(emptied.CreateProxy(new Sphere4(0, 0, 0, 1), 0));

            // Act
            neverBuilt.Query(ref volume, ref count);
            builtEmpty.Query(ref volume, ref count);
            new DynamicSphereTree().Query(ref volume, ref count);
            emptied.Query(ref volume, ref count);
            FlatBvh.Query(ReadOnlySpan<FlatBvhNode>.Empty, ReadOnlySpan<Sphere4>.Empty, ReadOnlySpan<int>.Empty, ref volume, ref count);

            // Assert
            count.Count.Should().Be(0);
        }

        [Fact]
        public void DynamicTree_SpanShorterThanCapacity_ReportsNothing()
        {
            // Arrange
            var state = default(DynamicTreeState);
            var nodes = new DynamicTreeNode[16];
            var spheres = new Sphere4[16];
            DynamicTree.Initialize(ref state, nodes);
            for (int i = 0; i < 5; i++) DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(10 * i, 0, 0, 1), i);
            var volume = new BoxVolume { Box = Everything };
            var whole = new CountVisitor();
            var shortNodes = new CountVisitor();
            var shortSpheres = new CountVisitor();

            // Act
            DynamicTree.Query(state, nodes, spheres, ref volume, ref whole);
            DynamicTree.Query(state, nodes.AsSpan(0, 15), spheres, ref volume, ref shortNodes);
            DynamicTree.Query(state, nodes, spheres.AsSpan(0, 15), ref volume, ref shortSpheres);

            // Assert
            whole.Count.Should().Be(5);
            shortNodes.Count.Should().Be(0);
            shortSpheres.Count.Should().Be(0);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(3)]
        public void Visitor_ReturningFalse_StopsTheQuery(int limit)
        {
            // Arrange: every sphere is inside the volume
            var spheres = BvhTestData.RandomSpheres(500, 93);
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var tree = new DynamicSphereTree();
            for (int i = 0; i < spheres.Length; i++) tree.CreateProxy(spheres[i], i);
            var volume = new BoxVolume { Box = Everything };
            var flatVisitor = new StopAfter { Limit = limit };
            var dynamicVisitor = new StopAfter { Limit = limit };

            // Act
            bvh.Query(ref volume, ref flatVisitor);
            tree.Query(ref volume, ref dynamicVisitor);

            // Assert
            flatVisitor.Calls.Should().Be(limit);
            dynamicVisitor.Calls.Should().Be(limit);
        }

        [Fact]
        public void SmallVolume_SkipsMostOfTheTree()
        {
            // Arrange: a box of a thousandth of the scene
            var spheres = BvhTestData.RandomSpheres(8000, 94, maxR: 2000);
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var tree = new DynamicSphereTree(marginAbsolute: 100);
            for (int i = 0; i < spheres.Length; i++) tree.CreateProxy(spheres[i], i);
            var box = new BoxVolume { Box = new Aabb(0, 0, 0, Side / 10, Side / 10, Side / 10) };
            int expected = spheres.Count(s => box.Overlaps(s));
            var flatVolume = new CountingBox { Inner = box };
            var dynamicVolume = new CountingBox { Inner = box };
            var flatCount = new CountVisitor();
            var dynamicCount = new CountVisitor();

            // Act
            bvh.Query(ref flatVolume, ref flatCount);
            tree.Query(ref dynamicVolume, ref dynamicCount);

            // Assert: the counts come back through the ref, and few nodes and items were tested
            expected.Should().BeGreaterThan(0);
            flatCount.Count.Should().Be(expected);
            dynamicCount.Count.Should().Be(expected);
            flatVolume.NodeTests.Should().BeInRange(1, bvh.NodeCount / 10);
            flatVolume.ItemTests.Should().BeInRange(expected, spheres.Length / 20);
            dynamicVolume.NodeTests.Should().BeInRange(1, tree.NodeCount / 10);
            dynamicVolume.ItemTests.Should().BeInRange(expected, spheres.Length / 20);
        }
    }
}
