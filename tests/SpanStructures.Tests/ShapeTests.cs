using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    public class ShapeTests
    {
        /// <summary>Scenes this dense have overlapping pairs of every type combination; at <see cref="BvhTestData.Side"/> they have none.</summary>
        private const double DenseSide = 2.5e5;

        private static Sphere4 MakeSphere(Random rng, int i, double side)
        {
            double r = 100 + rng.NextDouble() * 20_000;
            return new Sphere4(U(rng, side), U(rng, side), U(rng, side), i % 11 == 7 ? -r : i % 13 == 6 ? 0 : r);
        }

        /// <summary>Every 7th box is flat.</summary>
        private static Aabb MakeBox(Random rng, int i, double side)
        {
            double x = U(rng, side), y = U(rng, side), z = U(rng, side);
            double hx = 100 + rng.NextDouble() * 20_000, hy = 100 + rng.NextDouble() * 20_000, hz = 100 + rng.NextDouble() * 20_000;
            if (i % 7 == 3) hy = 0;
            return new Aabb(x - hx, y - hy, z - hz, x + hx, y + hy, z + hz);
        }

        /// <summary>Every 9th capsule is degenerate (A == B), every 5th axis-aligned, every 11th has a negative and every 13th a zero radius.</summary>
        private static Capsule MakeCapsule(Random rng, int i, double side)
        {
            double x = U(rng, side), y = U(rng, side), z = U(rng, side);
            double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
            if (i % 5 == 1) { dx = 1; dy = 0; dz = 0; }
            double l = Math.Sqrt(dx * dx + dy * dy + dz * dz), h = i % 9 == 4 ? 0 : rng.NextDouble() * 20_000 / l;
            double r = 100 + rng.NextDouble() * 20_000;
            if (i % 11 == 7) r = -r;
            if (i % 13 == 6) r = 0;
            return new Capsule(x - dx * h, y - dy * h, z - dz * h, x + dx * h, y + dy * h, z + dz * h, r);
        }

        private static Triangle MakeTriangle(Random rng, int i, double side)
        {
            double x = U(rng, side), y = U(rng, side), z = U(rng, side);
            double R() => (rng.NextDouble() - 0.5) * 40_000;
            var t = new Triangle(x + R(), y + R(), z + R(), x + R(), y + R(), z + R(), x + R(), y + R(), z + R());
            if (i % 6 == 2) t.AZ = t.BZ = t.CZ = z;
            return t;
        }

        /// <summary>Random orientation, and the axes of the world for every 5th box. Every 7th box is flat.</summary>
        private static Obb MakeObb(Random rng, int i, double side)
        {
            double R() => rng.NextDouble() - 0.5;
            var b = Obb.FromRotation(U(rng, side), U(rng, side), U(rng, side), R(), R(), R(), R(),
                100 + rng.NextDouble() * 20_000, i % 7 == 3 ? 0 : 100 + rng.NextDouble() * 20_000, 100 + rng.NextDouble() * 20_000);
            if (i % 5 == 1) b.SetRotation(0, 0, 0, 1);
            return b;
        }

        private static double U(Random rng, double side) => (rng.NextDouble() - 0.5) * side;

        /// <summary>Shapes of the five types in random order, with the special cases of the Make methods.</summary>
        internal static Shape[] RandomShapes(int n, int seed, double side = DenseSide)
        {
            var rng = new Random(seed);
            var s = new Shape[n];
            for (int i = 0; i < n; i++)
                switch (rng.Next(5))
                {
                    case 0: s[i] = MakeSphere(rng, i, side); break;
                    case 4: s[i] = MakeObb(rng, i, side); break;
                    case 1: s[i] = MakeBox(rng, i, side); break;
                    case 2: s[i] = MakeCapsule(rng, i, side); break;
                    default: s[i] = MakeTriangle(rng, i, side); break;
                }
            return s;
        }

        /// <summary>Shapes that match nothing: no type, an unknown tag, and a NaN or invalid primitive of each type.</summary>
        private static Shape[] Unmatchable()
        {
            var unknown = new Shape(new Sphere4(0, 0, 0, 1e9)) { Type = (ShapeType)99 };
            var forgotten = new Shape { Sphere = new Sphere4(0, 0, 0, 1e9) };
            return new[]
            {
                default, unknown, forgotten,
                new Sphere4(double.NaN, 0, 0, 1e9), new Sphere4(0, 0, 0, double.NaN),
                new Aabb(1, 0, 0, -1, 1e9, 1e9), new Aabb(double.NaN, -1e9, -1e9, 1e9, 1e9, 1e9),
                new Capsule(0, double.NaN, 0, 1, 1, 1, 1e9), new Capsule(0, 0, 0, 1, 1, 1, double.NaN),
                new Triangle(0, 0, 0, 1, 1, 1, 2, 2, 2), new Triangle(0, 0, 0, 1e9, 0, double.NaN, 0, 1e9, 0),
                new Obb(0, 0, 0, 1, 0, 0, 0, 1, 0, 1e9, -1, 1e9), new Obb(0, double.NaN, 0, 1, 0, 0, 0, 1, 0, 1e9, 1e9, 1e9),
                Obb.FromRotation(0, 0, 0, 0, 0, 0, 0, 1e9, 1e9, 1e9),
            };
        }

        private static Shape Scale(Shape s, double k)
        {
            switch (s.Type)
            {
                case ShapeType.Sphere: return new Sphere4(s.Sphere.X * k, s.Sphere.Y * k, s.Sphere.Z * k, s.Sphere.R * k);
                case ShapeType.Aabb: return new Aabb(s.Aabb.MinX * k, s.Aabb.MinY * k, s.Aabb.MinZ * k, s.Aabb.MaxX * k, s.Aabb.MaxY * k, s.Aabb.MaxZ * k);
                case ShapeType.Capsule:
                    var c = s.Capsule;
                    return new Capsule(c.AX * k, c.AY * k, c.AZ * k, c.BX * k, c.BY * k, c.BZ * k, c.R * k);
                case ShapeType.Triangle:
                    var t = s.Triangle;
                    return new Triangle(t.AX * k, t.AY * k, t.AZ * k, t.BX * k, t.BY * k, t.BZ * k, t.CX * k, t.CY * k, t.CZ * k);
                case ShapeType.Obb:
                    var b = s.Obb;
                    b.X *= k; b.Y *= k; b.Z *= k; b.HU *= k; b.HV *= k; b.HW *= k;
                    return b;
                default: return s;
            }
        }

        /// <summary>Spheres and capsules with R &lt; 0 keep the sphere tree's fat box, which can be smaller than the bounds.</summary>
        private static bool FatExempt(Shape s) =>
            (s.Type == ShapeType.Sphere && s.Sphere.R < 0) || (s.Type == ShapeType.Capsule && s.Capsule.R < 0);

        /// <summary>A sphere inside the shape, so that point queries land inside spheres, boxes and capsules.</summary>
        private static Sphere4 StandIn(Shape s)
        {
            switch (s.Type)
            {
                case ShapeType.Sphere: return s.Sphere;
                case ShapeType.Aabb:
                    var b = s.Aabb;
                    double hx = 0.5 * (b.MaxX - b.MinX), hy = 0.5 * (b.MaxY - b.MinY), hz = 0.5 * (b.MaxZ - b.MinZ);
                    return new Sphere4(0.5 * b.MinX + 0.5 * b.MaxX, 0.5 * b.MinY + 0.5 * b.MaxY, 0.5 * b.MinZ + 0.5 * b.MaxZ, Math.Min(hx, Math.Min(hy, hz)));
                case ShapeType.Capsule: return new Sphere4(s.Capsule.AX, s.Capsule.AY, s.Capsule.AZ, s.Capsule.R);
                case ShapeType.Triangle: return new Sphere4(s.Triangle.AX, s.Triangle.AY, s.Triangle.AZ, 1000);
                case ShapeType.Obb: return new Sphere4(s.Obb.X, s.Obb.Y, s.Obb.Z, Math.Min(s.Obb.HU, Math.Min(s.Obb.HV, s.Obb.HW)));
                default: return new Sphere4(0, 0, 0, 1);
            }
        }

        private static TestQuery[] Queries(Shape[] shapes, int count, int seed, double minR = 0, double maxR = 1e5) =>
            BvhTestData.RandomQueries(shapes.Select(StandIn).ToArray(), count, seed, minR, maxR);

        /// <summary>The two types of a pair, in a fixed order.</summary>
        private static string Combination(Shape a, Shape b) =>
            a.Type <= b.Type ? $"{a.Type}-{b.Type}" : $"{b.Type}-{a.Type}";

        private static readonly string[] PairCombinations =
        {
            "Sphere-Sphere", "Sphere-Aabb", "Sphere-Capsule", "Aabb-Aabb", "Aabb-Capsule", "Capsule-Capsule",
            "Sphere-Triangle", "Aabb-Triangle", "Capsule-Triangle",
            "Sphere-Obb", "Aabb-Obb", "Capsule-Obb", "Triangle-Obb", "Obb-Obb",
        };

        /// <summary>Closed overlap of two boxes.</summary>
        private static bool Meet(in Box3 a, in Box3 b) =>
            a.MinX <= b.MaxX && b.MinX <= a.MaxX && a.MinY <= b.MaxY && b.MinY <= a.MaxY && a.MinZ <= b.MaxZ && b.MinZ <= a.MaxZ;

        [Theory]
        [InlineData(1, 1)]
        [InlineData(37, 4)]
        [InlineData(2000, 1)]
        [InlineData(2000, 4)]
        [InlineData(2000, 16)]
        public void FlatBvh_MixedShapes_MatchesBruteForce(int n, int leafSize)
        {
            // Arrange
            var shapes = RandomShapes(n, n + leafSize);
            var queries = Queries(shapes, 200, 7, minR: -2e4);
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps> { LeafSize = leafSize };

            // Act
            bvh.Build(shapes);
            var actual = PrimitiveHarness<Shape, ShapeOps>.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(PrimitiveHarness<Shape, ShapeOps>.BruteForce(shapes, queries), o => o.WithStrictOrdering());
        }

        [Fact]
        public void FlatBvh_MixedShapes_ReportsPairsOfEveryCombinationAndPointHitsOfEverySolid()
        {
            // Arrange
            var shapes = RandomShapes(2000, 3);
            var queries = Queries(shapes, 300, 4);
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps>();

            // Act
            bvh.Build(shapes);
            var actual = PrimitiveHarness<Shape, ShapeOps>.Run(bvh, queries);
            var pairCombinations = actual.Pairs.Select(p => Combination(shapes[p.Item1], shapes[p.Item2])).Distinct();
            var throughTheBodyOnly = actual.Pairs.Select(p => (a: shapes[p.Item1], b: shapes[p.Item2]))
                .Where(p => Combination(p.a, p.b) == "Aabb-Capsule")
                .Select(p => p.a.Type == ShapeType.Aabb ? (box: p.a.Aabb, capsule: p.b.Capsule) : (box: p.b.Aabb, capsule: p.a.Capsule))
                .Count(p => !p.box.OverlapsSphere(p.capsule.AX, p.capsule.AY, p.capsule.AZ, p.capsule.R) &&
                            !p.box.OverlapsSphere(p.capsule.BX, p.capsule.BY, p.capsule.BZ, p.capsule.R));
            var pointHitTypes = actual.PointHits.SelectMany(h => h).Select(i => shapes[i].Type).Distinct();

            // Assert: the comparison with brute force in the other tests covers every kind of result
            pairCombinations.Should().BeEquivalentTo(PairCombinations);
            throughTheBodyOnly.Should().BeGreaterThan(5);
            pointHitTypes.Should().BeEquivalentTo(new[] { ShapeType.Sphere, ShapeType.Aabb, ShapeType.Capsule, ShapeType.Obb });
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void FlatBvh_WithUnmatchableShapes_MatchesBruteForceAndNeverReportsThem(int leafSize)
        {
            // Arrange: every 20th shape has no type, an unknown tag, or a NaN or invalid primitive
            var shapes = RandomShapes(1000, 5);
            var unmatchable = Unmatchable();
            for (int i = 0; i < shapes.Length; i += 20) shapes[i] = unmatchable[i / 20 % unmatchable.Length];
            var queries = Queries(shapes, 200, 6, minR: -2e4);
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps> { LeafSize = leafSize };

            // Act
            bvh.Build(shapes);
            var actual = PrimitiveHarness<Shape, ShapeOps>.Run(bvh, queries);
            var reported = actual.SphereHits.Concat(actual.PointHits).SelectMany(h => h)
                .Concat(actual.ClosestRay).Concat(actual.Nearest).Concat(actual.Pairs.SelectMany(p => new[] { p.Item1, p.Item2 }));

            // Assert
            actual.Should().BeEquivalentTo(PrimitiveHarness<Shape, ShapeOps>.BruteForce(shapes, queries), o => o.WithStrictOrdering());
            reported.Where(i => i >= 0 && i % 20 == 0).Should().BeEmpty();
        }

        [Fact]
        public void FlatBvh_OnlyUnmatchableShapes_FindsNothing()
        {
            // Arrange
            var shapes = Enumerable.Repeat(Unmatchable(), 5).SelectMany(u => u).ToArray();
            var queries = Queries(RandomShapes(50, 1), 20, 2);
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps>();

            // Act
            bvh.Build(shapes);
            var actual = PrimitiveHarness<Shape, ShapeOps>.Run(bvh, queries);

            // Assert
            actual.SphereHits.Should().OnlyContain(h => h.Length == 0);
            actual.PointHits.Should().OnlyContain(h => h.Length == 0);
            actual.ClosestRay.Should().OnlyContain(i => i == -1);
            actual.Nearest.Should().OnlyContain(i => i == -1);
            actual.Pairs.Should().BeEmpty();
        }

        [Fact]
        public void FlatBvh_ShapesWithoutTypeFarFromTheOrigin_DoNotDegradeTheTree()
        {
            // Arrange: a centroid of 0 for the empty slots would stretch every binning range to the origin
            var shapes = RandomShapes(2000, 8, side: 1e5);
            for (int i = 0; i < shapes.Length; i++) shapes[i] = Shift(shapes[i], 1e8);
            var withGaps = (Shape[])shapes.Clone();
            for (int i = 0; i < withGaps.Length; i += 50) withGaps[i] = default;
            var full = new FlatPrimitiveBvh<Shape, ShapeOps>();
            var gapped = new FlatPrimitiveBvh<Shape, ShapeOps>();

            // Act
            full.Build(shapes);
            gapped.Build(withGaps);

            // Assert
            gapped.SahCost.Should().BeLessThan(1.2 * full.SahCost);
        }

        private static Shape Shift(Shape s, double dx)
        {
            switch (s.Type)
            {
                case ShapeType.Sphere: s.Sphere.X += dx; break;
                case ShapeType.Aabb: s.Aabb.MinX += dx; s.Aabb.MaxX += dx; break;
                case ShapeType.Capsule: s.Capsule.AX += dx; s.Capsule.BX += dx; break;
                case ShapeType.Triangle: s.Triangle.AX += dx; s.Triangle.BX += dx; s.Triangle.CX += dx; break;
                case ShapeType.Obb: s.Obb.X += dx; break;
            }
            return s;
        }

        [Fact]
        public void DynamicTree_RandomCreateMoveRetypeDestroy_StaysValidAndMatchesBruteForce()
        {
            // Arrange
            var rng = new Random(11);
            var tree = new DynamicPrimitiveTree<Shape, ShapeOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var live = new Dictionary<int, (int proxy, Shape shape)>();
            var checkpoints = new List<(int validLeaves, int liveCount, Shape[] shapes, List<int> ids, TestQuery[] queries, QueryResults actual)>();
            var unmatchable = Unmatchable();
            int nextId = 0;

            // Act: moves shift a shape, replace it by one of another type, or make it unmatchable and later real again
            for (int step = 0; step < 4000; step++)
            {
                int op = rng.Next(10);
                if (op < 4 || live.Count < 10)
                {
                    var s = rng.Next(12) == 0 ? unmatchable[rng.Next(unmatchable.Length)] : RandomShapes(1, rng.Next())[0];
                    live[nextId] = (tree.CreateProxy(s, nextId), s);
                    nextId++;
                }
                else if (op < 8)
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    var (proxy, s) = live[key];
                    int kind = rng.Next(10);
                    if (kind < 6) s = Shift(s, (rng.NextDouble() - 0.5) * 3e4);
                    else if (kind < 9) s = RandomShapes(1, rng.Next())[0];
                    else s = unmatchable[rng.Next(unmatchable.Length)];
                    tree.MoveProxy(proxy, s);
                    live[key] = (proxy, s);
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
                    var shapes = ids.Select(k => live[k].shape).ToArray();
                    var queries = Queries(shapes, 50, step);
                    checkpoints.Add((tree.Validate(), live.Count, shapes, ids, queries, PrimitiveHarness<Shape, ShapeOps>.Run(tree, queries)));
                }
            }

            // Assert
            foreach (var c in checkpoints)
            {
                c.validLeaves.Should().Be(c.liveCount);
                var expected = PrimitiveHarness<Shape, ShapeOps>.BruteForce(c.shapes, c.queries, ids: c.ids);
                c.actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            }
            checkpoints.SelectMany(c => c.shapes).Select(s => s.Type).Distinct().Should().HaveCountGreaterThan(6, "the scenes hold every type, none and an unknown tag");
            checkpoints.SelectMany(c => c.actual.PointHits).Should().Contain(h => h.Length > 0);
        }

        [Fact]
        public void ShapeOps_FollowsPrimitiveContract()
        {
            // Arrange: finite shapes only, because the harness rejects the NaN that a NaN sphere or capsule returns for a ray
            var shapes = RandomShapes(150, 21, side: 1e5).Concat(new[] { default, new Shape(new Sphere4(0, 0, 0, 5e4)) { Type = (ShapeType)99 } }).ToArray();
            var queries = Queries(shapes, 60, 22, minR: -2e4);
            var ops = new ShapeOps();
            var overlapping = new HashSet<string>();
            for (int i = 0; i < shapes.Length; i++)
                for (int j = i + 1; j < shapes.Length; j++)
                    if (ops.Overlaps(shapes[i], shapes[j])) overlapping.Add(Combination(shapes[i], shapes[j]));

            // Act
            var errors = PrimitiveHarness<Shape, ShapeOps>.CheckContract(shapes, queries, 1e-6, Scale, FatExempt);

            // Assert: without overlapping pairs of every combination the symmetry and MayOverlap checks would test nothing
            errors.Should().BeEmpty();
            overlapping.Should().BeEquivalentTo(PairCombinations);
        }

        [Fact]
        public void Shape_Is104BytesWithTheTagFirstAndDoesNotAllocate()
        {
            // Arrange: every type, plus slots without a type and with an unknown tag
            var shapes = RandomShapes(3000, 71);
            for (int i = 0; i < shapes.Length; i += 100) shapes[i] = default;
            for (int i = 50; i < shapes.Length; i += 100) shapes[i].Type = (ShapeType)99;
            var moved = shapes.Select(s => Shift(s, 1e5)).ToArray();
            var shape = new Shape();

            // Act
            long allocated = PrimitiveHarness<Shape, ShapeOps>.AllocatedBytes(shapes, moved);
            long tagOffset = Unsafe.ByteOffset(ref Unsafe.As<Shape, byte>(ref shape), ref Unsafe.As<ShapeType, byte>(ref shape.Type)).ToInt64();
            var payloadOffsets = new[]
            {
                Unsafe.ByteOffset(ref Unsafe.As<Shape, byte>(ref shape), ref Unsafe.As<Sphere4, byte>(ref shape.Sphere)).ToInt64(),
                Unsafe.ByteOffset(ref Unsafe.As<Shape, byte>(ref shape), ref Unsafe.As<Aabb, byte>(ref shape.Aabb)).ToInt64(),
                Unsafe.ByteOffset(ref Unsafe.As<Shape, byte>(ref shape), ref Unsafe.As<Capsule, byte>(ref shape.Capsule)).ToInt64(),
                Unsafe.ByteOffset(ref Unsafe.As<Shape, byte>(ref shape), ref Unsafe.As<Triangle, byte>(ref shape.Triangle)).ToInt64(),
                Unsafe.ByteOffset(ref Unsafe.As<Shape, byte>(ref shape), ref Unsafe.As<Obb, byte>(ref shape.Obb)).ToInt64(),
            };

            // Assert
            RuntimeHelpers.IsReferenceOrContainsReferences<Shape>().Should().BeFalse();
            RuntimeHelpers.IsReferenceOrContainsReferences<ShapeOps>().Should().BeFalse();
            Unsafe.SizeOf<Shape>().Should().Be(104);
            Unsafe.SizeOf<ShapeType>().Should().Be(4);
            tagOffset.Should().Be(0);
            payloadOffsets.Should().OnlyContain(o => o == 8);
            allocated.Should().Be(0);
        }

        [Fact]
        public void Shape_ConstructorsAndConversions_SetTheTagAndThePrimitive()
        {
            // Arrange
            var sphere = new Sphere4(1, 2, 3, 4);
            var box = new Aabb(1, 2, 3, 4, 5, 6);
            var capsule = new Capsule(1, 2, 3, 4, 5, 6, 7);
            var triangle = new Triangle(1, 2, 3, 4, 5, 6, 7, 8, 10);
            var turned = Obb.FromRotation(1, 2, 3, 0.1, 0.2, 0.3, 0.4, 5, 6, 7);

            // Act
            Shape fromSphere = sphere, fromBox = box, fromCapsule = capsule, fromTriangle = triangle, fromTurned = turned;
            var forgotten = new Shape { Sphere = sphere };

            // Assert
            (fromSphere.Type, fromSphere.Sphere).Should().Be((ShapeType.Sphere, sphere));
            (fromBox.Type, fromBox.Aabb).Should().Be((ShapeType.Aabb, box));
            (fromCapsule.Type, fromCapsule.Capsule).Should().Be((ShapeType.Capsule, capsule));
            (fromTriangle.Type, fromTriangle.Triangle).Should().Be((ShapeType.Triangle, triangle));
            (fromTurned.Type, fromTurned.Obb).Should().Be((ShapeType.Obb, turned));
            new Shape(sphere).Should().Be(fromSphere);
            new Shape(box).Should().Be(fromBox);
            new Shape(capsule).Should().Be(fromCapsule);
            new Shape(triangle).Should().Be(fromTriangle);
            new Shape(turned).Should().Be(fromTurned);
            default(Shape).Type.Should().Be(ShapeType.None);
            forgotten.Type.Should().Be(ShapeType.None, "assigning a primitive field does not set the tag");
        }

        [Fact]
        public void ShapeOps_ShapeWithoutTypeOrWithUnknownTag_MatchesNothing()
        {
            // Arrange
            var ops = new ShapeOps();
            var partner = new Shape(new Sphere4(0, 0, 0, 1e9));
            var everything = new Box3 { MinX = -1e12, MinY = -1e12, MinZ = -1e12, MaxX = 1e12, MaxY = 1e12, MaxZ = 1e12 };
            var ray = new RayQuery(-10, 0, 0, 1, 0, 0);
            var errors = new List<string>();

            // Act
            foreach (var s in new[] { default, new Shape(new Sphere4(0, 0, 0, 1e9)) { Type = (ShapeType)99 }, new Shape(new Aabb(-1, -1, -1, 1, 1, 1)) { Type = (ShapeType)(-1) } })
            {
                var grown = Box3.Empty;
                ops.Grow(s, ref grown);
                ops.Centroid(s, out double cx, out double cy, out double cz);
                if (!grown.Equals(Box3.Empty)) errors.Add($"{s.Type}: Grow");
                if (!ops.Bounds(s).Equals(Box3.Empty)) errors.Add($"{s.Type}: Bounds");
                if (!ops.FatBounds(s, 10, 0.5).Equals(Box3.Empty)) errors.Add($"{s.Type}: FatBounds");
                if (!double.IsNaN(cx) || !double.IsNaN(cy) || !double.IsNaN(cz)) errors.Add($"{s.Type}: Centroid");
                if (!double.IsNaN(ops.Center(s, 0)) || !double.IsNaN(ops.Center(s, 1)) || !double.IsNaN(ops.Center(s, 2))) errors.Add($"{s.Type}: Center");
                if (ops.OverlapsSphere(s, 0, 0, 0, 1e9)) errors.Add($"{s.Type}: OverlapsSphere");
                if (ops.ContainsPoint(s, 0, 0, 0)) errors.Add($"{s.Type}: ContainsPoint");
                if (ops.Ray(s, ray) != double.PositiveInfinity) errors.Add($"{s.Type}: Ray");
                if (ops.Distance(s, 0, 0, 0) != double.PositiveInfinity) errors.Add($"{s.Type}: Distance");
                if (ops.MayOverlap(s, everything)) errors.Add($"{s.Type}: MayOverlap");
                if (ops.Overlaps(s, partner) || ops.Overlaps(partner, s) || ops.Overlaps(s, s)) errors.Add($"{s.Type}: Overlaps");
            }

            // Assert
            errors.Should().BeEmpty();
        }

        [Fact]
        public void ShapeOps_OnOneShape_IsBitIdenticalToTheOpsOfItsPrimitive()
        {
            // Arrange: random primitives, plus NaN, infinite and invalid ones
            const double NaN = double.NaN, Inf = double.PositiveInfinity;
            var rng = new Random(31);
            var spheres = Enumerable.Range(0, 80).Select(i => MakeSphere(rng, i, DenseSide)).Concat(new[]
            {
                new Sphere4(NaN, 0, 0, 100), new Sphere4(0, NaN, 0, 100), new Sphere4(0, 0, NaN, 100), new Sphere4(0, 0, 0, NaN),
                new Sphere4(0, 0, 0, Inf), new Sphere4(Inf, 0, 0, 100), new Sphere4(Inf, 0, 0, Inf), new Sphere4(0, 0, 0, -Inf),
            }).ToArray();
            var boxes = Enumerable.Range(0, 80).Select(i => MakeBox(rng, i, DenseSide)).Concat(new[]
            {
                new Aabb(NaN, 0, 0, 1, 1, 1), new Aabb(0, 0, 0, 1, NaN, 1), new Aabb(1, 0, 0, 0, 1, 1), new Aabb(0, 0, 0, 0, 0, 0),
                new Aabb(-Inf, -Inf, -Inf, Inf, Inf, Inf), new Aabb(-Inf, 0, 0, 0, 1, 1),
            }).ToArray();
            var capsules = Enumerable.Range(0, 80).Select(i => MakeCapsule(rng, i, DenseSide)).Concat(new[]
            {
                new Capsule(NaN, 0, 0, 1, 1, 1, 100), new Capsule(0, 0, 0, 1, NaN, 1, 100), new Capsule(0, 0, 0, 1, 1, 1, NaN),
                new Capsule(0, 0, 0, 1, 1, 1, Inf), new Capsule(Inf, 0, 0, 1, 1, 1, 100), new Capsule(0, 0, 0, 1, 1, 1, -Inf),
            }).ToArray();
            var triangles = Enumerable.Range(0, 80).Select(i => MakeTriangle(rng, i, DenseSide)).Concat(new[]
            {
                new Triangle(NaN, 0, 0, 1, 0, 0, 0, 1, 0), new Triangle(0, 0, 0, 1, 1, 1, 2, 2, 2), new Triangle(0, 0, 0, 0, 0, 0, 0, 0, 0),
                new Triangle(0, 0, 0, Inf, 0, 0, 0, 1, 0),
            }).ToArray();
            var turned = Enumerable.Range(0, 80).Select(i => MakeObb(rng, i, DenseSide)).Concat(new[]
            {
                new Obb(NaN, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 1), new Obb(0, 0, 0, 1, 0, 0, 0, 1, 0, 1, -1, 1), new Obb(0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0),
                new Obb(0, 0, 0, 1, 0, 0, 0, 1, 0, Inf, 1, 1), new Obb(0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 1), default,
            }).ToArray();
            var queries = Queries(RandomShapes(200, 32), 40, 33, minR: -2e4)
                .Append(new TestQuery(NaN, 0, 0, 100, 0, NaN, 0, 1, 0, 0))
                .Append(new TestQuery(0, 0, 0, Inf, 0, 0, 0, 0, 0, 1))
                .Append(new TestQuery(0, 0, 0, 0, 0, 0, 0, 0, 1, 0)).ToArray();

            // Act
            var errors = DifferencesFromOwnOps<Sphere4, SphereOps>(spheres, s => s, queries)
                .Concat(DifferencesFromOwnOps<Aabb, AabbOps>(boxes, b => b, queries))
                .Concat(DifferencesFromOwnOps<Capsule, CapsuleOps>(capsules, c => c, queries))
                .Concat(DifferencesFromOwnOps<Obb, ObbOps>(turned, b => b, queries))
                .Concat(DifferencesFromOwnOps<Triangle, TriangleOps>(triangles, t => t, queries,
                    // TriangleOps skips every node; a shape's triangle pairs with solids, so its node test is its bounds
                    (t, node) => t.IsValid && Meet(new TriangleOps().Bounds(t), node))).ToList();

            // Assert
            errors.Should().BeEmpty();
        }

        /// <summary>Every op on every primitive, through its own ops and through <see cref="ShapeOps"/>; the results must have the same bits.</summary>
        private static List<string> DifferencesFromOwnOps<T, TOps>(T[] prims, Func<T, Shape> wrap, TestQuery[] queries, Func<T, Box3, bool> nodeTest = null)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var own = new TOps();
            nodeTest ??= (prim, node) => own.MayOverlap(prim, node);
            var ops = new ShapeOps();
            var errors = new List<string>();
            void Check(bool same, int i, string what) { if (!same && errors.Count < 20) errors.Add($"{typeof(T).Name} #{i}: {what}"); }
            var start = new Box3 { MinX = -5e4, MinY = -4e4, MinZ = -3e4, MaxX = 3e4, MaxY = 4e4, MaxZ = 5e4 };

            for (int i = 0; i < prims.Length; i++)
            {
                ref readonly var p = ref prims[i];
                var s = wrap(p);
                foreach (var from in new[] { Box3.Empty, start })
                {
                    Box3 a = from, b = from;
                    own.Grow(p, ref a);
                    ops.Grow(s, ref b);
                    Check(SameBits(a, b), i, "Grow");
                }
                Check(SameBits(own.Bounds(p), ops.Bounds(s)), i, "Bounds");
                own.Centroid(p, out double ax, out double ay, out double az);
                ops.Centroid(s, out double bx, out double by, out double bz);
                Check(SameBits(ax, bx) && SameBits(ay, by) && SameBits(az, bz), i, "Centroid");
                for (int axis = 0; axis < 3; axis++) Check(SameBits(own.Center(p, axis), ops.Center(s, axis)), i, "Center");
                foreach (var (ma, mr) in new[] { (0.0, 0.0), (10.0, 0.0), (0.0, 0.5), (3.0, 0.25), (double.PositiveInfinity, 0.0) })
                    Check(SameBits(own.FatBounds(p, ma, mr), ops.FatBounds(s, ma, mr)), i, $"FatBounds({ma}, {mr})");

                foreach (var q in queries)
                {
                    Check(own.OverlapsSphere(p, q.X, q.Y, q.Z, q.R) == ops.OverlapsSphere(s, q.X, q.Y, q.Z, q.R), i, "OverlapsSphere");
                    Check(own.ContainsPoint(p, q.PX, q.PY, q.PZ) == ops.ContainsPoint(s, q.PX, q.PY, q.PZ), i, "ContainsPoint");
                    var ray = new RayQuery(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);
                    Check(SameBits(own.Ray(p, ray), ops.Ray(s, ray)), i, "Ray");
                    Check(SameBits(own.Distance(p, q.X, q.Y, q.Z), ops.Distance(s, q.X, q.Y, q.Z)), i, "Distance");
                    var node = Box3.FromSphere(q.X, q.Y, q.Z, q.R);
                    Check(nodeTest(prims[i], node) == ops.MayOverlap(s, node), i, "MayOverlap");
                }
                for (int j = 0; j < prims.Length; j++)
                {
                    var o = wrap(prims[j]);
                    Check(own.Overlaps(p, prims[j]) == ops.Overlaps(s, o), i, $"Overlaps with #{j}");
                    Check(nodeTest(prims[i], own.Bounds(prims[j])) == ops.MayOverlap(s, ops.Bounds(o)), i, $"MayOverlap with the bounds of #{j}");
                }
            }
            return errors;
        }

        /// <summary>Equal bits, or both NaN: the payload of a NaN is not specified.</summary>
        private static bool SameBits(double a, double b) =>
            BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b) || (double.IsNaN(a) && double.IsNaN(b));

        private static bool SameBits(in Box3 a, in Box3 b) =>
            SameBits(a.MinX, b.MinX) && SameBits(a.MinY, b.MinY) && SameBits(a.MinZ, b.MinZ) &&
            SameBits(a.MaxX, b.MaxX) && SameBits(a.MaxY, b.MaxY) && SameBits(a.MaxZ, b.MaxZ);

        [Fact]
        public void TreesOfOneType_StoredAsShapes_HaveTheNodesOfTheTypedTrees()
        {
            // Arrange
            var rng = new Random(41);
            var spheres = Enumerable.Range(0, 600).Select(i => MakeSphere(rng, i, DenseSide)).ToArray();
            var boxes = Enumerable.Range(0, 600).Select(i => MakeBox(rng, i, DenseSide)).ToArray();
            var capsules = Enumerable.Range(0, 600).Select(i => MakeCapsule(rng, i, DenseSide)).ToArray();
            var triangles = Enumerable.Range(0, 600).Select(i => MakeTriangle(rng, i, DenseSide)).ToArray();
            var turned = Enumerable.Range(0, 600).Select(i => MakeObb(rng, i, DenseSide)).ToArray();
            spheres[17] = new Sphere4(double.NaN, 0, 0, 100);
            capsules[17] = new Capsule(0, 0, 0, 1, double.NaN, 1, 100);

            // Act: build, move everything and refit; create, move and destroy proxies
            bool sameSpheres = SameNodes<Sphere4, SphereOps>(spheres, s => s, s => new Sphere4(s.X + 3e3, s.Y, s.Z, s.R));
            bool sameBoxes = SameNodes<Aabb, AabbOps>(boxes, b => b, b => new Aabb(b.MinX + 3e3, b.MinY, b.MinZ, b.MaxX + 3e3, b.MaxY, b.MaxZ));
            bool sameCapsules = SameNodes<Capsule, CapsuleOps>(capsules, c => c, c => new Capsule(c.AX + 3e3, c.AY, c.AZ, c.BX + 3e3, c.BY, c.BZ, c.R));
            bool sameTriangles = SameNodes<Triangle, TriangleOps>(triangles, t => t,
                t => new Triangle(t.AX + 3e3, t.AY, t.AZ, t.BX + 3e3, t.BY, t.BZ, t.CX + 3e3, t.CY, t.CZ));

            // Assert
            bool sameTurned = SameNodes<Obb, ObbOps>(turned, b => b, b => { b.X += 3e3; return b; });
            (sameSpheres, sameBoxes, sameCapsules, sameTriangles, sameTurned).Should().Be((true, true, true, true, true));
        }

        private static bool SameNodes<T, TOps>(T[] prims, Func<T, Shape> wrap, Func<T, T> move)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var typed = new FlatPrimitiveBvh<T, TOps>();
            var mixed = new FlatPrimitiveBvh<Shape, ShapeOps>();
            typed.Build(prims);
            mixed.Build(prims.Select(wrap).ToArray());
            bool same = SameBytes(typed.Nodes, mixed.Nodes) && typed.LeafToInput.SequenceEqual(mixed.LeafToInput);
            for (int i = 0; i < prims.Length; i++) { typed.Set(i, move(prims[i])); mixed.Set(i, wrap(move(prims[i]))); }
            typed.Refit();
            mixed.Refit();
            same &= SameBytes(typed.Nodes, mixed.Nodes);

            var typedTree = new DynamicPrimitiveTree<T, TOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var mixedTree = new DynamicPrimitiveTree<Shape, ShapeOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var typedIds = new int[prims.Length];
            var mixedIds = new int[prims.Length];
            for (int i = 0; i < prims.Length; i++) { typedIds[i] = typedTree.CreateProxy(prims[i], i); mixedIds[i] = mixedTree.CreateProxy(wrap(prims[i]), i); }
            for (int i = 0; i < prims.Length; i += 2) same &= typedTree.MoveProxy(typedIds[i], move(move(prims[i]))) == mixedTree.MoveProxy(mixedIds[i], wrap(move(move(prims[i]))));
            for (int i = 0; i < prims.Length; i += 5) { typedTree.DestroyProxy(typedIds[i]); mixedTree.DestroyProxy(mixedIds[i]); }
            return same && typedIds.SequenceEqual(mixedIds) && SameBytes(typedTree.Nodes, mixedTree.Nodes) &&
                   typedTree.State.Root == mixedTree.State.Root && typedTree.Reinserts == mixedTree.Reinserts && typedTree.Validate() == mixedTree.Validate();
        }

        private static bool SameBytes<TNode>(ReadOnlySpan<TNode> a, ReadOnlySpan<TNode> b) where TNode : unmanaged =>
            MemoryMarshal.AsBytes(a).SequenceEqual(MemoryMarshal.AsBytes(b));

        [Fact]
        public void Overlaps_OfMixedTypes_UsesTheSameTestInEitherOrder()
        {
            // Arrange
            var shapes = RandomShapes(400, 51, side: 1e5);
            var ops = new ShapeOps();
            var sphereOps = new SphereOps();
            var capsuleOps = new CapsuleOps();
            var triangleOps = new TriangleOps();
            var obbOps = new ObbOps();
            var errors = new List<string>();
            int overlapping = 0, withTriangle = 0, withObb = 0;

            // Act
            for (int i = 0; i < shapes.Length; i++)
                for (int j = 0; j < shapes.Length; j++)
                {
                    Shape a = shapes[i], b = shapes[j];
                    if (a.Type >= b.Type) continue;
                    bool expected;
                    if (a.Type == ShapeType.Sphere && b.Type == ShapeType.Aabb)
                        expected = b.Aabb.OverlapsSphere(a.Sphere.X, a.Sphere.Y, a.Sphere.Z, a.Sphere.R);
                    else if (a.Type == ShapeType.Sphere && b.Type == ShapeType.Capsule)
                        expected = b.Capsule.OverlapsSphere(a.Sphere.X, a.Sphere.Y, a.Sphere.Z, a.Sphere.R) &&
                                   sphereOps.MayOverlap(a.Sphere, capsuleOps.Bounds(b.Capsule)) && capsuleOps.MayOverlap(b.Capsule, sphereOps.Bounds(a.Sphere));
                    else if (a.Type == ShapeType.Aabb && b.Type == ShapeType.Capsule)
                        expected = b.Capsule.Overlaps(a.Aabb);
                    else if (a.Type == ShapeType.Sphere && b.Type == ShapeType.Obb)
                        expected = b.Obb.OverlapsSphere(a.Sphere.X, a.Sphere.Y, a.Sphere.Z, a.Sphere.R) &&
                                   sphereOps.MayOverlap(a.Sphere, obbOps.Bounds(b.Obb)) && obbOps.MayOverlap(b.Obb, sphereOps.Bounds(a.Sphere));
                    else if (b.Type == ShapeType.Obb)
                        expected = a.Type == ShapeType.Aabb ? b.Obb.Overlaps(a.Aabb) : a.Type == ShapeType.Capsule ? b.Obb.Overlaps(a.Capsule) : b.Obb.Overlaps(a.Triangle);
                    else if (a.Type == ShapeType.Sphere)
                        expected = b.Triangle.OverlapsSphere(a.Sphere.X, a.Sphere.Y, a.Sphere.Z, a.Sphere.R) &&
                                   sphereOps.MayOverlap(a.Sphere, triangleOps.Bounds(b.Triangle)) && Meet(triangleOps.Bounds(b.Triangle), sphereOps.Bounds(a.Sphere));
                    else if (a.Type == ShapeType.Aabb) expected = b.Triangle.Overlaps(a.Aabb);
                    else expected = b.Triangle.Overlaps(a.Capsule);
                    if (expected) overlapping++;
                    if (expected && b.Type == ShapeType.Triangle) withTriangle++;
                    if (expected && b.Type == ShapeType.Obb) withObb++;
                    if (ops.Overlaps(a, b) != expected || ops.Overlaps(b, a) != expected) errors.Add($"#{i} {a.Type} with #{j} {b.Type}");
                }

            // Assert
            errors.Should().BeEmpty();
            overlapping.Should().BeGreaterThan(100);
            withTriangle.Should().BeGreaterThan(100);
            withObb.Should().BeGreaterThan(100);
        }

        /// <summary>The shape turned about the origin by a box's axes and moved. An <see cref="Aabb"/> becomes an <see cref="Obb"/>.</summary>
        private static Shape Turn(Shape s, Obb frame)
        {
            double wx = frame.UY * frame.VZ - frame.UZ * frame.VY, wy = frame.UZ * frame.VX - frame.UX * frame.VZ, wz = frame.UX * frame.VY - frame.UY * frame.VX;
            (double, double, double) At(double x, double y, double z) =>
                (frame.X + x * frame.UX + y * frame.VX + z * wx, frame.Y + x * frame.UY + y * frame.VY + z * wy, frame.Z + x * frame.UZ + y * frame.VZ + z * wz);
            switch (s.Type)
            {
                case ShapeType.Sphere:
                    var c = At(s.Sphere.X, s.Sphere.Y, s.Sphere.Z);
                    return new Sphere4(c.Item1, c.Item2, c.Item3, s.Sphere.R);
                case ShapeType.Aabb:
                    var m = At(0.5 * (s.Aabb.MinX + s.Aabb.MaxX), 0.5 * (s.Aabb.MinY + s.Aabb.MaxY), 0.5 * (s.Aabb.MinZ + s.Aabb.MaxZ));
                    return new Obb(m.Item1, m.Item2, m.Item3, frame.UX, frame.UY, frame.UZ, frame.VX, frame.VY, frame.VZ,
                        0.5 * (s.Aabb.MaxX - s.Aabb.MinX), 0.5 * (s.Aabb.MaxY - s.Aabb.MinY), 0.5 * (s.Aabb.MaxZ - s.Aabb.MinZ));
                case ShapeType.Capsule:
                    var (a, b) = (At(s.Capsule.AX, s.Capsule.AY, s.Capsule.AZ), At(s.Capsule.BX, s.Capsule.BY, s.Capsule.BZ));
                    return new Capsule(a.Item1, a.Item2, a.Item3, b.Item1, b.Item2, b.Item3, s.Capsule.R);
                default:
                    var (p, q, r) = (At(s.Triangle.AX, s.Triangle.AY, s.Triangle.AZ), At(s.Triangle.BX, s.Triangle.BY, s.Triangle.BZ), At(s.Triangle.CX, s.Triangle.CY, s.Triangle.CZ));
                    return new Triangle(p.Item1, p.Item2, p.Item3, q.Item1, q.Item2, q.Item3, r.Item1, r.Item2, r.Item3);
            }
        }

        [Fact]
        public void Overlaps_OfObb_IsThatOfTheAabbWhenTheSceneIsTurned()
        {
            // Arrange: an axis-aligned box and a partner; the same two turned together, where the box is an Obb
            var rng = new Random(54);
            var ops = new ShapeOps();
            var overlapping = new int[6];
            var errors = new List<string>();

            // Act
            for (int i = 0; i < 100_000; i++)
            {
                Shape box = MakeBox(rng, i, 6e4);
                Shape partner = (i % 4) switch { 0 => MakeSphere(rng, i, 6e4), 1 => MakeBox(rng, i + 1, 6e4), 2 => MakeCapsule(rng, i, 6e4), _ => MakeTriangle(rng, i, 6e4) };
                Shape turnedBox, turnedPartner;
                Obb frame = Obb.FromRotation(U(rng, 1e5), U(rng, 1e5), U(rng, 1e5), U(rng, 1), U(rng, 1), U(rng, 1), U(rng, 1), 0, 0, 0);
                turnedBox = Turn(box, frame);
                turnedPartner = Turn(partner, frame);
                bool expected = ops.Overlaps(box, partner);
                if (expected) overlapping[(int)partner.Type]++;
                if (ops.Overlaps(turnedBox, turnedPartner) != expected || ops.Overlaps(turnedPartner, turnedBox) != expected)
                    if (errors.Count < 10) errors.Add($"#{i} with a {partner.Type}: expected {expected}");
            }

            // Assert
            errors.Should().BeEmpty();
            new[] { ShapeType.Sphere, ShapeType.Aabb, ShapeType.Capsule, ShapeType.Triangle }.Select(t => overlapping[(int)t]).Should().OnlyContain(c => c > 1_000);
        }

        [Fact]
        public void Overlaps_OfObbWithAabb_IsThatOfTwoObbs_AndAllowsInfiniteBounds()
        {
            // Arrange
            const double Inf = double.PositiveInfinity, Far = 1e8;
            var rng = new Random(55);
            var ops = new ShapeOps();
            int wrong = 0, overlapping = 0, wrongInfinite = 0, overlappingInfinite = 0;

            // Act
            for (int i = 0; i < 50_000; i++)
            {
                Obb turned = MakeObb(rng, i, 6e4);
                Aabb box = MakeBox(rng, i + 1, 6e4), far = box, infinite = box;
                bool expected = turned.Overlaps(Obb.FromAabb(box));
                if (expected) overlapping++;
                if (turned.Overlaps(box) != expected) wrong++;
                if (i % 20 == 0) turned.HU = turned.HV = turned.HW = 0;
                int bounds = 1 + rng.Next(63);
                if ((bounds & 1) != 0) { far.MinX = -Far; infinite.MinX = -Inf; }
                if ((bounds & 2) != 0) { far.MinY = -Far; infinite.MinY = -Inf; }
                if ((bounds & 4) != 0) { far.MinZ = -Far; infinite.MinZ = -Inf; }
                if ((bounds & 8) != 0) { far.MaxX = Far; infinite.MaxX = Inf; }
                if ((bounds & 16) != 0) { far.MaxY = Far; infinite.MaxY = Inf; }
                if ((bounds & 32) != 0) { far.MaxZ = Far; infinite.MaxZ = Inf; }
                expected = turned.Overlaps(far);
                if (expected) overlappingInfinite++;
                if (ops.Overlaps(turned, infinite) != expected || ops.Overlaps(infinite, turned) != expected) wrongInfinite++;
            }

            // Assert
            (wrong, wrongInfinite).Should().Be((0, 0));
            overlapping.Should().BeInRange(5_000, 45_000);
            overlappingInfinite.Should().BeInRange(5_000, 48_000);
        }

        [Fact]
        public void Overlaps_OfObbTouchingItsPartner_PassesTheNodeTestInBothDirections()
        {
            // Arrange: partners that touch a face of a cube along X to within rounding. The cube is turned by a quarter turn
            // that is not exact, and about X, so the exact test and the bounds round differently.
            var rng = new Random(56);
            var ops = new ShapeOps();
            var overlapping = new int[6];
            var apart = new int[6];
            int lost = 0;
            double h = Math.Sqrt(0.5);

            // Act
            for (int i = 0; i < 200_000; i++)
            {
                double x = rng.NextDouble(), half = 0.1 + rng.NextDouble(), r = 0.1 + rng.NextDouble(), angle = rng.NextDouble() * Math.PI;
                double s = Math.Sin(angle), c = Math.Cos(angle);
                // a turn about X by any angle, after a quarter turn about Z
                Obb cube = i % 3 == 0 ? Obb.FromRotation(x, 0, 0, s, 0, 0, c, half, half, half) : Obb.FromRotation(x, 0, 0, s * h, -s * h, c * h, c * h, half, half, half);
                if (i % 5 == 0)
                {
                    // axes written to the fields, whose length is 1 only to within rounding of a longer computation
                    const double k = 1 - 1e-13;
                    cube.UX *= k; cube.UY *= k; cube.UZ *= k; cube.VX *= k; cube.VY *= k; cube.VZ *= k;
                }
                double face = x + half, py = (rng.NextDouble() - 0.5) * half, pz = (rng.NextDouble() - 0.5) * half;
                for (int ulps = rng.Next(3); ulps > 0; ulps--) face = Math.BitDecrement(face);
                Shape partner = (i % 4) switch
                {
                    0 => new Sphere4(face + r, 0.1, 0.1, r),
                    1 => new Aabb(face, -1, -1, face + r, 1, 1),
                    2 => new Capsule(face + r, -0.05, 0, face + r, 0.05, 0.02, r),
                    _ => new Triangle(face, py, pz, face + 1, py + 1, pz, face + 1, py, pz + 1),
                };
                bool actual = ops.Overlaps(cube, partner);
                if (actual) overlapping[(int)partner.Type]++; else apart[(int)partner.Type]++;
                if (actual && !(ops.MayOverlap(cube, ops.Bounds(partner)) && ops.MayOverlap(partner, ops.Bounds(cube)))) lost++;
            }

            // Assert
            lost.Should().Be(0);
            foreach (var t in new[] { ShapeType.Sphere, ShapeType.Aabb, ShapeType.Capsule, ShapeType.Triangle })
            {
                overlapping[(int)t].Should().BeGreaterThan(1_000);
                apart[(int)t].Should().BeGreaterThan(1_000);
            }
        }

        [Fact]
        public void Overlaps_SphereWithCapsule_AgreesWithTheCapsuleCollapsedToItsCentre()
        {
            // Arrange: off the boundary the pair test is the capsule pair test of the sphere as a capsule with A == B
            var rng = new Random(52);
            var ops = new ShapeOps();
            var capsuleOps = new CapsuleOps();
            int differences = 0, overlapping = 0;

            // Act
            for (int i = 0; i < 200_000; i++)
            {
                var c = MakeCapsule(rng, i, 1e5);
                var s = MakeSphere(rng, i + 3, 1e5);
                bool expected = capsuleOps.Overlaps(new Capsule(s.X, s.Y, s.Z, s.X, s.Y, s.Z, s.R), c);
                if (expected) overlapping++;
                if (ops.Overlaps(s, c) != expected) differences++;
            }

            // Assert
            differences.Should().Be(0);
            overlapping.Should().BeGreaterThan(5_000);
        }

        [Fact]
        public void Overlaps_OfMixedTypesOnIntegerCoordinates_MatchesExactArithmetic()
        {
            // Arrange: small integers, so the exact oracle needs no tolerance; exact touching is left out, where rounding decides
            var rng = new Random(53);
            var ops = new ShapeOps();
            int I(int lo, int hi) => rng.Next(lo, hi + 1);
            var errors = new List<string>();
            var counts = new Dictionary<string, int>();
            void Count(string key) => counts[key] = counts.TryGetValue(key, out int c) ? c + 1 : 1;

            // Act
            for (int i = 0; i < 60_000; i++)
            {
                int[] min = { I(-5, 4), I(-5, 4), I(-5, 4) };
                int[] max = { min[0] + I(0, 5), min[1] + I(0, 5), min[2] + I(0, 5) };
                int[] a = { I(-8, 8), I(-8, 8), I(-8, 8) };
                int[] b = { I(-8, 8), I(-8, 8), I(-8, 8) };
                if (i % 6 == 0) { b[1] = a[1]; b[2] = a[2]; }
                if (i % 10 == 0) b[0] = a[0];
                int r = I(-2, 5);
                int[] c = { I(-8, 8), I(-8, 8), I(-8, 8) };
                int sr = I(-2, 5);
                Shape box = new Aabb(min[0], min[1], min[2], max[0], max[1], max[2]);
                Shape capsule = new Capsule(a[0], a[1], a[2], b[0], b[1], b[2], r);
                Shape sphere = new Sphere4(c[0], c[1], c[2], sr);
                int[][] t = { new[] { I(-8, 8), I(-8, 8), I(-8, 8) }, new[] { I(-8, 8), I(-8, 8), I(-8, 8) }, new[] { I(-8, 8), I(-8, 8), I(-8, 8) } };
                if (i % 4 == 1) t[1][2] = t[2][2] = t[0][2];
                if (i % 9 == 2) for (int k = 0; k < 3; k++) t[2][k] = 2 * t[1][k] - t[0][k];
                Shape triangle = new Triangle(t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2]);
                Q[] ta = Vec(t[0]), tb = Vec(t[1]), tc = Vec(t[2]);

                foreach (var (name, first, second, exact) in new[]
                {
                    ("box-capsule", box, capsule, ExactBoxSegment(min, max, a, b, r)),
                    ("sphere-box", sphere, box, ExactBoxSegment(min, max, c, c, sr)),
                    ("sphere-capsule", sphere, capsule, ExactPointSegment(c, a, b, r + sr)),
                    ("sphere-triangle", sphere, triangle, Below(SegmentTriangleSq(Vec(c), Vec(c), ta, tb, tc), sr)),
                    ("capsule-triangle", capsule, triangle, Below(SegmentTriangleSq(Vec(a), Vec(b), ta, tb, tc), r)),
                })
                {
                    if (exact == null) { Count(name + " touching"); continue; }
                    Count(name + (exact.Value ? " overlapping" : " apart"));
                    if (ops.Overlaps(first, second) != exact.Value || ops.Overlaps(second, first) != exact.Value)
                        if (errors.Count < 10) errors.Add($"{name} #{i}: expected {exact.Value}");
                }

                // integer products are exact in double, so the box test has to be right when the two touch as well
                string contact = ExactBoxTriangle(min, max, ta, tb, tc);
                Count("box-triangle " + contact);
                if (ops.Overlaps(box, triangle) != (contact == "overlapping") || ops.Overlaps(triangle, box) != (contact == "overlapping"))
                    if (errors.Count < 10) errors.Add($"box-triangle #{i}: {contact}");
            }

            // Assert
            errors.Should().BeEmpty();
            counts.Should().OnlyContain(c => c.Value > 100, "every outcome of every pair type must be well covered");
            counts.Should().HaveCount(19);
        }

        private static Q[] Vec(int[] a) => new[] { Q.Of(a[0]), Q.Of(a[1]), Q.Of(a[2]) };
        private static Q[] Sub(Q[] a, Q[] b) => new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
        private static Q Dot(Q[] a, Q[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        private static Q[] Cross(Q[] a, Q[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        private static Q[] Along(Q[] a, Q[] b, Q t) => new[] { a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]) };
        private static Q Least(params Q[] values) => values.Aggregate((x, y) => y < x ? y : x);

        /// <summary>Exact comparison of a squared distance with r * r: null when equal, and when the triangle is degenerate (no distance) false.</summary>
        private static bool? Below(Q? distSq, int r)
        {
            if (distSq == null || r <= 0) return false;
            Q limit = Q.Of(r) * Q.Of(r);
            return distSq.Value < limit ? true : distSq.Value > limit ? false : (bool?)null;
        }

        private static Q PointSegmentSq(Q[] p, Q[] a, Q[] b)
        {
            Q[] d = Sub(b, a);
            Q dd = Dot(d, d);
            Q[] e = Sub(Along(a, b, dd.IsZero ? Q.Zero : Clamp(Dot(Sub(p, a), d) / dd, Q.Zero, Q.One)), p);
            return Dot(e, e);
        }

        /// <summary>
        /// The foot of p on the plane of the triangle abc, from the normal equations of p = a + s (b - a) + t (c - a);
        /// true when it is in the triangle. The implementation uses edge orientations instead.
        /// </summary>
        private static bool ProjectsInside(Q[] p, Q[] a, Q[] b, Q[] c, out Q distSq)
        {
            Q[] u = Sub(b, a), v = Sub(c, a), w = Sub(p, a);
            Q uu = Dot(u, u), uv = Dot(u, v), vv = Dot(v, v), wu = Dot(w, u), wv = Dot(w, v);
            Q det = uu * vv - uv * uv;
            Q s = (wu * vv - wv * uv) / det, t = (wv * uu - wu * uv) / det;
            Q[] e = { w[0] - s * u[0] - t * v[0], w[1] - s * u[1] - t * v[1], w[2] - s * u[2] - t * v[2] };
            distSq = Dot(e, e);
            return s >= Q.Zero && t >= Q.Zero && s + t <= Q.One;
        }

        private static Q PointTriangleSq(Q[] p, Q[] a, Q[] b, Q[] c) =>
            ProjectsInside(p, a, b, c, out Q d) ? d : Least(PointSegmentSq(p, a, b), PointSegmentSq(p, b, c), PointSegmentSq(p, c, a));

        /// <summary>The convex |p + s (q - p) - a - t (b - a)|^2 on the unit square: at its stationary point if that is inside, else on a side.</summary>
        private static Q SegmentSegmentSq(Q[] p, Q[] q, Q[] a, Q[] b)
        {
            Q best = Least(PointSegmentSq(p, a, b), PointSegmentSq(q, a, b), PointSegmentSq(a, p, q), PointSegmentSq(b, p, q));
            Q[] d1 = Sub(q, p), d2 = Sub(b, a), r = Sub(p, a);
            Q aa = Dot(d1, d1), bb = Dot(d1, d2), ee = Dot(d2, d2), c = Dot(d1, r), f = Dot(d2, r);
            Q det = aa * ee - bb * bb;
            if (!(det > Q.Zero)) return best;
            Q s = (bb * f - c * ee) / det, t = (aa * f - bb * c) / det;
            if (!(s >= Q.Zero && s <= Q.One && t >= Q.Zero && t <= Q.One)) return best;
            Q[] e = Sub(Along(p, q, s), Along(a, b, t));
            return Least(best, Dot(e, e));
        }

        /// <summary>
        /// Exact squared distance from the segment pq (a point when p == q) to the triangle abc: 0 where the segment
        /// goes through, else at an end of the segment or between the segment and an edge. Null for a degenerate triangle.
        /// </summary>
        private static Q? SegmentTriangleSq(Q[] p, Q[] q, Q[] a, Q[] b, Q[] c)
        {
            Q[] n = Cross(Sub(b, a), Sub(c, a));
            if (Dot(n, n).IsZero) return null;
            Q dp = Dot(n, Sub(p, a)), dq = Dot(n, Sub(q, a));
            if (((dp > Q.Zero && dq < Q.Zero) || (dp < Q.Zero && dq > Q.Zero)) && ProjectsInside(Along(p, q, dp / (dp - dq)), a, b, c, out _))
                return Q.Zero;
            return Least(PointTriangleSq(p, a, b, c), PointTriangleSq(q, a, b, c),
                         SegmentSegmentSq(p, q, a, b), SegmentSegmentSq(p, q, b, c), SegmentSegmentSq(p, q, c, a));
        }

        /// <summary>
        /// Exact box-triangle test by clipping instead of separating axes: the triangle is cut to the closed box, and
        /// the mean of the corners left is strictly inside the box unless every one of them is on the same face.
        /// "overlapping", "touching" (the cut is not empty but on the surface), "apart" or "degenerate".
        /// </summary>
        private static string ExactBoxTriangle(int[] min, int[] max, Q[] a, Q[] b, Q[] c)
        {
            Q[] n = Cross(Sub(b, a), Sub(c, a));
            if (Dot(n, n).IsZero) return "degenerate";
            var corners = new List<Q[]> { a, b, c };
            for (int k = 0; k < 3; k++)
                foreach (bool lower in new[] { true, false })
                {
                    int axis = k;
                    Q Inside(Q[] x) => lower ? x[axis] - Q.Of(min[axis]) : Q.Of(max[axis]) - x[axis];
                    var kept = new List<Q[]>();
                    for (int i = 0; i < corners.Count; i++)
                    {
                        Q[] from = corners[i], to = corners[(i + 1) % corners.Count];
                        Q g = Inside(from), h = Inside(to);
                        if (g >= Q.Zero) kept.Add(from);
                        if ((g > Q.Zero && h < Q.Zero) || (g < Q.Zero && h > Q.Zero)) kept.Add(Along(from, to, g / (g - h)));
                    }
                    corners = kept;
                }
            if (corners.Count == 0) return "apart";
            Q count = Q.Of(corners.Count);
            for (int k = 0; k < 3; k++)
            {
                Q mean = corners.Aggregate(Q.Zero, (sum, x) => sum + x[k]) / count;
                if (!(mean > Q.Of(min[k]) && mean < Q.Of(max[k]))) return "touching";
            }
            return "overlapping";
        }

        /// <summary>
        /// Exact box-capsule and (with a == b) sphere-box test: the least signed distance from the segment to the box
        /// is below r. Null when it equals r.
        /// </summary>
        private static bool? ExactBoxSegment(int[] min, int[] max, int[] a, int[] b, int r)
        {
            Q[] at(Q t) => new[] { Q.Of(a[0]) + t * Q.Of(b[0] - a[0]), Q.Of(a[1]) + t * Q.Of(b[1] - a[1]), Q.Of(a[2]) + t * Q.Of(b[2] - a[2]) };
            if (r > 0)
            {
                // squared distance outside the box: convex, and quadratic between the parameters where the segment crosses a face plane
                Q f(Q t)
                {
                    var p = at(t);
                    Q s = Q.Zero;
                    for (int k = 0; k < 3; k++)
                    {
                        Q e = p[k] > Q.Of(max[k]) ? p[k] - Q.Of(max[k]) : p[k] < Q.Of(min[k]) ? p[k] - Q.Of(min[k]) : Q.Zero;
                        s += e * e;
                    }
                    return s;
                }
                var cuts = new List<Q> { Q.Zero, Q.One };
                for (int k = 0; k < 3; k++)
                    if (b[k] != a[k])
                        foreach (int plane in new[] { min[k], max[k] })
                        {
                            Q t = Q.Of(plane - a[k]) / Q.Of(b[k] - a[k]);
                            if (t > Q.Zero && t < Q.One) cuts.Add(t);
                        }
                cuts.Sort((x, y) => x < y ? -1 : x > y ? 1 : 0);
                Q best = f(Q.Zero);
                for (int k = 0; k + 1 < cuts.Count; k++)
                {
                    Q lo = cuts[k], hi = cuts[k + 1], mid = (lo + hi) / Q.Of(2);
                    // f(t) = c0 + 2 c1 t + c2 t^2 on this piece, from the faces the midpoint is outside of
                    var pm = at(mid);
                    Q c1 = Q.Zero, c2 = Q.Zero;
                    for (int j = 0; j < 3; j++)
                    {
                        Q d = Q.Of(b[j] - a[j]);
                        if (pm[j] > Q.Of(max[j])) { c1 += (Q.Of(a[j]) - Q.Of(max[j])) * d; c2 += d * d; }
                        else if (pm[j] < Q.Of(min[j])) { c1 += (Q.Of(a[j]) - Q.Of(min[j])) * d; c2 += d * d; }
                    }
                    foreach (Q t in c2 > Q.Zero ? new[] { hi, Clamp(Q.Zero - c1 / c2, lo, hi) } : new[] { hi })
                    {
                        Q value = f(t);
                        if (value < best) best = value;
                    }
                }
                Q rr = Q.Of(r) * Q.Of(r);
                return best < rr ? true : best > rr ? false : (bool?)null;
            }

            // r <= 0: the largest gap, a convex piecewise linear function of t, has its minimum at an end or where two of its six lines cross
            Q g(Q t)
            {
                var p = at(t);
                Q m = Q.Of(min[0]) - p[0];
                for (int k = 0; k < 3; k++)
                {
                    Q lo = Q.Of(min[k]) - p[k], hi = p[k] - Q.Of(max[k]);
                    if (lo > m) m = lo;
                    if (hi > m) m = hi;
                }
                return m;
            }
            // line k: u + v t
            var u = new Q[6];
            var v = new Q[6];
            for (int k = 0; k < 3; k++)
            {
                u[2 * k] = Q.Of(min[k] - a[k]); v[2 * k] = Q.Of(a[k] - b[k]);
                u[2 * k + 1] = Q.Of(a[k] - max[k]); v[2 * k + 1] = Q.Of(b[k] - a[k]);
            }
            Q least = g(Q.Zero), end = g(Q.One);
            if (end < least) least = end;
            for (int i = 0; i < 6; i++)
                for (int j = i + 1; j < 6; j++)
                {
                    Q dv = v[i] - v[j];
                    if (dv.IsZero) continue;
                    Q t = (u[j] - u[i]) / dv;
                    if (!(t > Q.Zero && t < Q.One)) continue;
                    Q crossing = g(t);
                    if (crossing < least) least = crossing;
                }
            return least < Q.Of(r) ? true : least > Q.Of(r) ? false : (bool?)null;
        }

        /// <summary>Exact sphere-capsule test: the distance from p to the segment ab is below rr. Null when it equals rr.</summary>
        private static bool? ExactPointSegment(int[] p, int[] a, int[] b, int rr)
        {
            Q dd = Q.Zero, dot = Q.Zero;
            for (int k = 0; k < 3; k++) { Q d = Q.Of(b[k] - a[k]); dd += d * d; dot += Q.Of(p[k] - a[k]) * d; }
            Q t = dd.IsZero ? Q.Zero : Clamp(dot / dd, Q.Zero, Q.One);
            Q dist = Q.Zero;
            for (int k = 0; k < 3; k++) { Q e = Q.Of(a[k]) + t * Q.Of(b[k] - a[k]) - Q.Of(p[k]); dist += e * e; }
            if (rr <= 0) return false;
            Q limit = Q.Of(rr) * Q.Of(rr);
            return dist < limit ? true : dist > limit ? false : (bool?)null;
        }

        private static Q Clamp(Q t, Q lo, Q hi) => t < lo ? lo : t > hi ? hi : t;

        [Theory]
        // the box is [0, 2]^3 unless the case says otherwise
        [InlineData(3, 1, 1, 5, 1, 1, 1, false)]         // touches a face with its end
        [InlineData(3, 1, 1, 5, 1, 1, 1.5, true)]
        [InlineData(-1, 3, 1, 3, 3, 1, 1, false)]        // parallel to a face, touching along the body
        [InlineData(-1, 3, 1, 3, 3, 1, 1.25, true)]      // only the body is within R: both ends are 1.41 away
        [InlineData(-1, 1, 1, 3, 1, 1, 0, true)]         // R = 0 through the interior
        [InlineData(-1, 2, 1, 3, 2, 1, 0, false)]        // R = 0 in a face plane
        [InlineData(-1, 1, 1, 0, 1, 1, 0, false)]        // R = 0 ending on the surface
        [InlineData(-1, 1, 1, 3, 1, 1, -0.5, true)]      // 1 deep on every axis
        [InlineData(-1, 1, 1, 3, 1, 1, -1, false)]       // exactly |R| deep
        [InlineData(-1, 1, 1, 3, 1, 1, -1.5, false)]
        [InlineData(-1, 0.5, 1, 3, 0.5, 1, -0.25, true)] // off centre: 0.5 deep in y
        [InlineData(-1, 0.5, 1, 3, 0.5, 1, -0.5, false)]
        [InlineData(-5, 1, 1, 5, 1, 1, 1e-170, true)]    // R * R underflows to 0
        [InlineData(1, 1, 1, 1, 1, 1, 0.1, true)]        // A == B inside
        [InlineData(1, 1, 1, 1, 1, 1, 0, true)]
        [InlineData(1, 1, 1, 1, 1, 1, -1, false)]
        [InlineData(5, 5, 5, 6, 6, 6, double.PositiveInfinity, true)]
        [InlineData(5, 5, 5, 6, 6, 6, double.NegativeInfinity, false)]
        [InlineData(5, 5, 5, 6, 6, 6, double.NaN, false)]
        public void Capsule_Overlaps_UnitCases(double ax, double ay, double az, double bx, double by, double bz, double r, bool expected)
        {
            // Arrange
            var box = new Aabb(0, 0, 0, 2, 2, 2);
            var capsule = new Capsule(ax, ay, az, bx, by, bz, r);
            var reversed = new Capsule(bx, by, bz, ax, ay, az, r);
            var ops = new ShapeOps();

            // Act
            var results = new[] { capsule.Overlaps(box), reversed.Overlaps(box), ops.Overlaps(capsule, box), ops.Overlaps(box, capsule) };

            // Assert
            results.Should().OnlyContain(x => x == expected);
        }

        [Fact]
        public void Capsule_Overlaps_FlatThinAndTinyBoxes()
        {
            // Arrange
            var flat = new Aabb(0, 1, 0, 2, 1, 2);
            var thin = new Aabb(0, 0, 0, 2, 0.5, 2);
            var tiny = new Aabb(5e-201, -1, -1, 6e-201, 1, 1);
            var lineLikeBox = new Aabb(1, 0, 1, 1, 2, 1);

            // Act
            bool throughFlatR0 = new Capsule(1, 0, 1, 1, 2, 1, 0).Overlaps(flat);
            bool throughFlatTinyR = new Capsule(1, 0, 1, 1, 2, 1, 1e-170).Overlaps(flat);
            bool lineLikeBoxThroughFlat = lineLikeBox.Overlaps(flat);
            bool thinShallow = new Capsule(-1, 0.25, 1, 3, 0.25, 1, -0.2).Overlaps(thin);
            bool thinTooDeep = new Capsule(-1, 0.25, 1, 3, 0.25, 1, -0.3).Overlaps(thin);
            bool tinySegment = new Capsule(0, 0, 0, 1e-200, 0, 0, 0).Overlaps(tiny);

            // Assert
            throughFlatR0.Should().BeFalse("a flat box has no interior for a segment to enter");
            throughFlatTinyR.Should().BeTrue();
            lineLikeBoxThroughFlat.Should().BeTrue("Aabb pairs compare extents per axis, which a flat box still has on two axes");
            thinShallow.Should().BeTrue();
            thinTooDeep.Should().BeFalse("the box is thinner than 2 |R|");
            tinySegment.Should().BeTrue("the squared length underflows, the segment is still not a point");
        }

        [Fact]
        public void Capsule_Overlaps_NonFiniteOrInvalidOperand_IsFalse()
        {
            // Arrange: the other end is inside the box, so a test that skipped the bad end would report an overlap
            var box = new Aabb(-1, -1, -1, 1, 1, 1);
            var inside = new Capsule(0.5, 0.5, 0.5, 0.25, 0.25, 0.25, 1);
            var bad = new List<(string what, Capsule capsule, Aabb box)>();
            foreach (double v in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
            {
                foreach (int field in Enumerable.Range(0, 6))
                {
                    var c = inside;
                    switch (field) { case 0: c.AX = v; break; case 1: c.AY = v; break; case 2: c.AZ = v; break; case 3: c.BX = v; break; case 4: c.BY = v; break; default: c.BZ = v; break; }
                    bad.Add(($"capsule field {field} = {v}", c, box));
                }
            }
            bad.Add(("R = NaN", new Capsule(0.5, 0.5, 0.5, 0.25, 0.25, 0.25, double.NaN), box));
            foreach (int field in Enumerable.Range(0, 6))
            {
                var b = box;
                switch (field) { case 0: b.MinX = double.NaN; break; case 1: b.MinY = double.NaN; break; case 2: b.MinZ = double.NaN; break; case 3: b.MaxX = double.NaN; break; case 4: b.MaxY = double.NaN; break; default: b.MaxZ = double.NaN; break; }
                bad.Add(($"box field {field} = NaN", inside, b));
            }
            bad.Add(("inverted box", inside, new Aabb(1, -1, -1, -1, 1, 1)));
            var ops = new ShapeOps();

            // Act
            var matched = bad.Where(x => x.capsule.Overlaps(x.box) || ops.Overlaps(x.capsule, x.box) || ops.Overlaps(x.box, x.capsule)).Select(x => x.what).ToList();
            bool control = inside.Overlaps(box);

            // Assert
            matched.Should().BeEmpty();
            control.Should().BeTrue();
        }

        [Fact]
        public void Capsule_Overlaps_ContainsItsEndSpheresAndCollapsesToTheSphereTest()
        {
            // Arrange
            var rng = new Random(54);
            int endSphereMissed = 0, collapsedDiffers = 0, overlapping = 0, scaledDiffers = 0;

            // Act
            for (int i = 0; i < 300_000; i++)
            {
                var box = MakeBox(rng, i, 1e5);
                var c = MakeCapsule(rng, i + 2, 1e5);
                bool got = c.Overlaps(box);
                if (got) overlapping++;
                if (!got && (box.OverlapsSphere(c.AX, c.AY, c.AZ, c.R) || box.OverlapsSphere(c.BX, c.BY, c.BZ, c.R))) endSphereMissed++;
                if (new Capsule(c.AX, c.AY, c.AZ, c.AX, c.AY, c.AZ, c.R).Overlaps(box) != box.OverlapsSphere(c.AX, c.AY, c.AZ, c.R)) collapsedDiffers++;
                if (Scale(c, 1024).Capsule.Overlaps(Scale(box, 1024).Aabb) != got) scaledDiffers++;
            }

            // Assert
            (endSphereMissed, collapsedDiffers, scaledDiffers).Should().Be((0, 0, 0));
            overlapping.Should().BeGreaterThan(10_000);
        }

        /// <summary>The triangle with its corners in every order.</summary>
        private static Triangle[] Orders(Triangle t) => new[]
        {
            t, new Triangle(t.BX, t.BY, t.BZ, t.CX, t.CY, t.CZ, t.AX, t.AY, t.AZ), new Triangle(t.CX, t.CY, t.CZ, t.AX, t.AY, t.AZ, t.BX, t.BY, t.BZ),
            new Triangle(t.AX, t.AY, t.AZ, t.CX, t.CY, t.CZ, t.BX, t.BY, t.BZ), new Triangle(t.CX, t.CY, t.CZ, t.BX, t.BY, t.BZ, t.AX, t.AY, t.AZ),
            new Triangle(t.BX, t.BY, t.BZ, t.AX, t.AY, t.AZ, t.CX, t.CY, t.CZ),
        };

        [Theory]
        // the box is [0, 2]^3
        [InlineData(0.5, 0.5, 0.5, 1.5, 0.5, 0.5, 0.5, 1.5, 0.5, true)]    // inside
        [InlineData(-1, -1, 2, 5, -1, 2, -1, 5, 2, false)]                 // in a face plane, covering the face
        [InlineData(-1, -1, 1.99, 5, -1, 1.99, -1, 5, 1.99, true)]         // just below that face: no corner or edge is in the box
        [InlineData(2, 1, 1, 3, 0, 1, 3, 2, 1, false)]                     // a corner on a face
        [InlineData(1.9, 1, 1, 3, 0, 1, 3, 2, 1, true)]
        [InlineData(2, 2, 0, 2, 2, 2, 4, 4, 1, false)]                     // an edge on an edge of the box
        [InlineData(9, -3, -3, -3, 9, -3, -3, -3, 9, true)]                // the plane x + y + z = 3 cuts the box in half
        [InlineData(12, -3, -3, -3, 12, -3, -3, -3, 12, false)]            // x + y + z = 6 only touches the corner (2, 2, 2)
        [InlineData(11.7, -3, -3, -3, 11.7, -3, -3, -3, 11.7, true)]       // x + y + z = 5.7 cuts that corner off
        [InlineData(1, 3.5, 1, 3.5, 1, 1, 4, 4, 1, false)]                 // the bounds overlap; an edge passes outside the box edge x = y = 2
        [InlineData(1, 3, 1, 3, 1, 1, 4, 4, 1, false)]                     // that edge touches the box edge
        [InlineData(1, 2.5, 1, 2.5, 1, 1, 4, 4, 1, true)]                  // and cuts across it
        [InlineData(5, 5, 5, 6, 5, 5, 5, 6, 5, false)]                     // far away
        [InlineData(0.5, 0.5, 0.5, 1, 1, 1, 1.5, 1.5, 1.5, false)]         // three points on a line, inside
        [InlineData(0.5, 0.5, 0.5, 1.5, 0.5, 0.5, 0.5, double.NaN, 0.5, false)]
        public void Triangle_OverlapsBox_UnitCases(double ax, double ay, double az, double bx, double by, double bz, double cx, double cy, double cz, bool expected)
        {
            // Arrange
            var box = new Aabb(0, 0, 0, 2, 2, 2);
            var ops = new ShapeOps();

            // Act
            var results = Orders(new Triangle(ax, ay, az, bx, by, bz, cx, cy, cz))
                .SelectMany(t => new[] { t.Overlaps(box), ops.Overlaps(t, box), ops.Overlaps(box, t) });

            // Assert
            results.Should().OnlyContain(x => x == expected);
        }

        [Fact]
        public void Triangle_OverlapsBox_FlatInvalidAndInfiniteBoxes()
        {
            // Arrange: the triangle crosses the plane y = 1 inside the square of the flat box
            const double Inf = double.PositiveInfinity;
            var t = new Triangle(1, 0, 0.5, 1, 2, 0.5, 1.5, 1, 1.5);

            // Act
            bool flat = t.Overlaps(new Aabb(0, 1, 0, 2, 1, 2));
            bool thin = t.Overlaps(new Aabb(0, 0.999, 0, 2, 1.001, 2));
            bool inverted = t.Overlaps(new Aabb(2, 0, 0, 0, 2, 2));
            bool nan = t.Overlaps(new Aabb(0, 0, 0, 2, double.NaN, 2));
            bool everything = t.Overlaps(new Aabb(-Inf, -Inf, -Inf, Inf, Inf, Inf));
            bool halfSpaceReached = t.Overlaps(new Aabb(-Inf, -Inf, -Inf, 1.25, Inf, Inf));
            bool halfSpaceTouched = t.Overlaps(new Aabb(-Inf, -Inf, -Inf, 1, Inf, Inf));
            bool tiny = new Triangle(0, 0, 0, 1e-80, 0, 0, 0, 1e-80, 1e-80).Overlaps(new Aabb(-1, -1, -1, 1, 1, 1));
            // a column without ends: only an axis with a zero along the column tells the first triangle from it
            var column = new Aabb(0, 0, -Inf, 2, 2, Inf);
            bool pastTheColumn = new Triangle(1, 3.5, 1, 3.5, 1, 1, 4, 4, 1).Overlaps(column);
            bool acrossTheColumn = new Triangle(1, 2.5, 1, 2.5, 1, 1, 4, 4, 1).Overlaps(column);
            // the axis from the edge (1e-80, 1e-300, 0) is so short that the box and the triangle both project to 0 on it
            bool underflowingAxis = new Triangle(0, 0, 0, 1e-80, 1e-300, 0, 0, 1e-80, 1e-80).Overlaps(new Aabb(-1e-80, -1e-80, -1e-80, 1e-80, 1e-80, 1e-80));

            // Assert
            flat.Should().BeFalse("a flat box has no inside for the triangle to enter");
            thin.Should().BeTrue();
            (inverted, nan).Should().Be((false, false));
            (everything, halfSpaceReached).Should().Be((true, true));
            halfSpaceTouched.Should().BeFalse("an edge of the triangle lies in the plane x = 1");
            tiny.Should().BeTrue("its normal is tiny, not zero");
            (pastTheColumn, acrossTheColumn).Should().Be((false, true));
            underflowingAxis.Should().BeTrue("an axis on which the box has no extent separates nothing");
        }

        [Fact]
        public void MayOverlap_OfATriangle_IsItsBoundsAgainstTheNodeAndTouchingCounts()
        {
            // Arrange: the bounds are [1, 3] x [2, 5] x [0, 4]
            Shape t = new Triangle(1, 2, 0, 3, 2, 4, 1, 5, 0);
            Shape line = new Triangle(1, 2, 0, 2, 3, 1, 3, 4, 2);
            var ops = new ShapeOps();
            var touching = new[]
            {
                new Box3 { MinX = 3, MinY = 2, MinZ = 0, MaxX = 9, MaxY = 5, MaxZ = 4 }, new Box3 { MinX = -9, MinY = 2, MinZ = 0, MaxX = 1, MaxY = 5, MaxZ = 4 },
                new Box3 { MinX = 1, MinY = 5, MinZ = 0, MaxX = 3, MaxY = 9, MaxZ = 4 }, new Box3 { MinX = 1, MinY = -9, MinZ = 0, MaxX = 3, MaxY = 2, MaxZ = 4 },
                new Box3 { MinX = 1, MinY = 2, MinZ = 4, MaxX = 3, MaxY = 5, MaxZ = 9 }, new Box3 { MinX = 1, MinY = 2, MinZ = -9, MaxX = 3, MaxY = 5, MaxZ = 0 },
            };
            var apart = new[]
            {
                new Box3 { MinX = 3.01, MinY = 2, MinZ = 0, MaxX = 9, MaxY = 5, MaxZ = 4 }, new Box3 { MinX = -9, MinY = 2, MinZ = 0, MaxX = 0.99, MaxY = 5, MaxZ = 4 },
                new Box3 { MinX = 1, MinY = 5.01, MinZ = 0, MaxX = 3, MaxY = 9, MaxZ = 4 }, new Box3 { MinX = 1, MinY = -9, MinZ = 0, MaxX = 3, MaxY = 1.99, MaxZ = 4 },
                new Box3 { MinX = 1, MinY = 2, MinZ = 4.01, MaxX = 3, MaxY = 5, MaxZ = 9 }, new Box3 { MinX = 1, MinY = 2, MinZ = -9, MaxX = 3, MaxY = 5, MaxZ = -0.01 },
                Box3.Empty,
            };

            // Act
            var onTouching = touching.Select(b => ops.MayOverlap(t, b));
            var onApart = apart.Select(b => ops.MayOverlap(t, b));
            var ofALine = touching.Select(b => ops.MayOverlap(line, b));

            // Assert
            onTouching.Should().OnlyContain(x => x);
            onApart.Should().OnlyContain(x => !x);
            ofALine.Should().OnlyContain(x => !x, "an invalid triangle overlaps nothing");
        }

        [Theory]
        // the triangle is (0, 0, 0), (4, 0, 0), (0, 4, 0)
        [InlineData(1, 1, 1, 2, 1, 1, 1, false)]            // parallel, 1 above: touching
        [InlineData(1, 1, 1, 2, 1, 1, 1.25, true)]
        [InlineData(1, 1, -1, 1, 1, 1, 1e-3, true)]         // through the triangle
        [InlineData(1, 1, -1, 1, 1, 1, 0, false)]           // R = 0
        [InlineData(1, 1, -1, 1, 1, 1, -1, false)]
        [InlineData(1, 1, 0, 1, 1, 5, 1e-3, true)]          // ends on the triangle
        [InlineData(1, 1, 2, 1, 1, 5, 1.99, false)]         // an end 2 above
        [InlineData(1, 1, 2, 1, 1, 5, 2.01, true)]
        [InlineData(3, 3, -1, 3, 3, 1, 1.41, false)]        // crosses the plane sqrt(2) outside the long edge
        [InlineData(3, 3, -1, 3, 3, 1, 1.42, true)]
        [InlineData(5, -1, 0, 5, 5, 0, 1, false)]           // in the plane, 1 from the corner (4, 0, 0)
        [InlineData(5, -1, 0, 5, 5, 0, 1.01, true)]
        [InlineData(-1, 1, 0, 5, 1, 0, 0.01, true)]         // in the plane, across the triangle
        [InlineData(1, 1, 0, 1.5, 1, 0, 0.01, true)]        // in the plane, inside the triangle
        [InlineData(2, -1, -1, 2, -1, 1, 1, false)]         // 1 from the middle of an edge, nearest at the middle of the segment
        [InlineData(2, -1, -1, 2, -1, 1, 1.01, true)]
        [InlineData(2, 0, -1, 2, 0, 1, 1e-3, true)]         // through an edge
        [InlineData(0, 0, -1, 0, 0, 1, 1e-3, true)]         // through a corner
        [InlineData(20, 20, 20, 21, 21, 21, 1, false)]
        [InlineData(1, 1, -1, 1, 1, 1, double.NaN, false)]
        [InlineData(1, 1, -1, 1, 1, double.PositiveInfinity, 1, false)]
        [InlineData(1, double.NaN, -1, 1, 1, 1, 1, false)]
        public void Triangle_OverlapsCapsule_UnitCases(double ax, double ay, double az, double bx, double by, double bz, double r, bool expected)
        {
            // Arrange
            var capsules = new[] { new Capsule(ax, ay, az, bx, by, bz, r), new Capsule(bx, by, bz, ax, ay, az, r) };
            var ops = new ShapeOps();

            // Act
            var results = Orders(new Triangle(0, 0, 0, 4, 0, 0, 0, 4, 0))
                .SelectMany(t => capsules.SelectMany(c => new[] { t.Overlaps(c), ops.Overlaps(t, c), ops.Overlaps(c, t) }));

            // Assert
            results.Should().OnlyContain(x => x == expected);
        }

        [Fact]
        public void Triangle_OverlapsCapsule_InvalidTriangleOrTinyRadius_IsFalse()
        {
            // Arrange
            var through = new Capsule(1, 1, -1, 1, 1, 1, 1);
            var t = new Triangle(0, 0, 0, 4, 0, 0, 0, 4, 0);

            // Act
            bool line = new Triangle(0, 0, 0, 1, 1, 0, 2, 2, 0).Overlaps(through);
            bool nan = new Triangle(0, 0, 0, 4, 0, double.NaN, 0, 4, 0).Overlaps(through);
            bool squareUnderflows = t.Overlaps(new Capsule(1, 1, -1, 1, 1, 1, 1e-170));
            bool sphereSquareUnderflows = t.OverlapsSphere(1, 1, 0, 1e-170);
            bool control = t.Overlaps(through);

            // Assert
            (line, nan).Should().Be((false, false));
            squareUnderflows.Should().Be(sphereSquareUnderflows, "the sphere test compares with R * R as well");
            control.Should().BeTrue();
        }

        [Fact]
        public void Triangle_OverlapsCapsule_ContainsItsEndSpheresAndCollapsesToTheSphereTest()
        {
            // Arrange
            var rng = new Random(55);
            int endSphereMissed = 0, collapsedDiffers = 0, scaledDiffers = 0, lostWhenGrown = 0, overlapping = 0, byTheBodyOnly = 0;

            // Act
            for (int i = 0; i < 300_000; i++)
            {
                var t = MakeTriangle(rng, i, 1e5);
                var c = MakeCapsule(rng, i + 2, 1e5);
                bool got = t.Overlaps(c);
                bool ends = t.OverlapsSphere(c.AX, c.AY, c.AZ, c.R) || t.OverlapsSphere(c.BX, c.BY, c.BZ, c.R);
                if (got) overlapping++;
                if (got && !ends) byTheBodyOnly++;
                if (!got && ends) endSphereMissed++;
                if (t.Overlaps(new Capsule(c.AX, c.AY, c.AZ, c.AX, c.AY, c.AZ, c.R)) != t.OverlapsSphere(c.AX, c.AY, c.AZ, c.R)) collapsedDiffers++;
                if (Scale(t, 1024).Triangle.Overlaps(Scale(c, 1024).Capsule) != got) scaledDiffers++;
                if (got && !t.Overlaps(new Capsule(c.AX, c.AY, c.AZ, c.BX, c.BY, c.BZ, c.R * 1.5))) lostWhenGrown++;
            }

            // Assert
            (endSphereMissed, collapsedDiffers, scaledDiffers, lostWhenGrown).Should().Be((0, 0, 0, 0));
            overlapping.Should().BeGreaterThan(5_000);
            byTheBodyOnly.Should().BeGreaterThan(500);
        }

        [Fact]
        public void Triangle_OverlapsBox_ContainsItsCornersAndFollowsTheBoxAsItGrows()
        {
            // Arrange
            var rng = new Random(56);
            int cornerMissed = 0, scaledDiffers = 0, lostWhenGrown = 0, foundWhenFlat = 0, overlapping = 0, withoutCornerInside = 0;

            // Act
            for (int i = 0; i < 300_000; i++)
            {
                var t = MakeTriangle(rng, i, 1e5);
                var box = MakeBox(rng, i + 1, 1e5);
                bool got = t.Overlaps(box);
                bool corner = t.IsValid && (box.ContainsPoint(t.AX, t.AY, t.AZ) || box.ContainsPoint(t.BX, t.BY, t.BZ) || box.ContainsPoint(t.CX, t.CY, t.CZ));
                if (got) overlapping++;
                if (got && !corner) withoutCornerInside++;
                if (!got && corner) cornerMissed++;
                if (Scale(t, 1024).Triangle.Overlaps(Scale(box, 1024).Aabb) != got) scaledDiffers++;
                if (got && !t.Overlaps(new Aabb(box.MinX - 50, box.MinY - 50, box.MinZ - 50, box.MaxX + 50, box.MaxY + 50, box.MaxZ + 50))) lostWhenGrown++;
                if (got && box.MinY == box.MaxY) foundWhenFlat++;
            }

            // Assert
            (cornerMissed, scaledDiffers, lostWhenGrown, foundWhenFlat).Should().Be((0, 0, 0, 0));
            overlapping.Should().BeGreaterThan(5_000);
            withoutCornerInside.Should().BeGreaterThan(1_000);
        }

        [Fact]
        public void Overlaps_OfATriangleWithASphereOrCapsuleRestingOnIt_NeverPassesWhereANodeTestFails()
        {
            // Arrange: a sphere resting on a triangle in a plane z = const, and a capsule that ends there. Rounding lets
            // about 1 in 100 of these through the distance test although the bounds are apart; without the bounds in
            // the pair test, a tree would report such a pair or not depending on its nodes.
            var rng = new Random(58);
            var ops = new ShapeOps();
            int lost = 0, rejectedByBounds = 0, capsulePairs = 0;
            double U() => (rng.NextDouble() - 0.5) * 2000;

            // Act
            for (int i = 0; i < 200_000; i++)
            {
                double h = U();
                var t = new Triangle(U(), U(), h, U(), U(), h, U(), U(), h);
                double u = rng.NextDouble(), v = rng.NextDouble();
                if (u + v > 1) { u = 1 - u; v = 1 - v; }
                double x = t.AX + u * (t.BX - t.AX) + v * (t.CX - t.AX), y = t.AY + u * (t.BY - t.AY) + v * (t.CY - t.AY);
                double r = 1 + rng.NextDouble() * 500, up = rng.Next(2) == 0 ? 1 : -1;
                var sphere = new Sphere4(x, y, h + up * r, r);
                var capsule = new Capsule(x, y, h + up * r, x + U(), y + U(), h + up * (r + rng.NextDouble() * 1000), r);
                if (i % 2 == 0) capsule = new Capsule(capsule.BX, capsule.BY, capsule.BZ, capsule.AX, capsule.AY, capsule.AZ, r);
                Shape triangle = t;
                foreach (Shape other in new Shape[] { sphere, capsule })
                {
                    if (!ops.Overlaps(triangle, other) && !ops.Overlaps(other, triangle)) continue;
                    if (other.Type == ShapeType.Capsule) capsulePairs++;
                    if (!ops.MayOverlap(triangle, ops.Bounds(other)) || !ops.MayOverlap(other, ops.Bounds(triangle))) lost++;
                }
                if (t.OverlapsSphere(sphere.X, sphere.Y, sphere.Z, sphere.R) && !ops.Overlaps(triangle, sphere)) rejectedByBounds++;
            }

            // Assert
            lost.Should().Be(0);
            rejectedByBounds.Should().BeGreaterThan(100);
            capsulePairs.Should().BeGreaterThan(10_000);
        }

        [Fact]
        public void FlatBvh_TrianglesAndSolids_ReportsEveryTriangleASphereQueryFindsAndNoTrianglePair()
        {
            // Arrange
            var shapes = RandomShapes(3750, 57);
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps>();
            bvh.Build(shapes);

            // Act
            var spheres = Enumerable.Range(0, shapes.Length).Where(i => shapes[i].Type == ShapeType.Sphere).ToArray();
            var atEachSphere = spheres.Select(i => shapes[i].Sphere).Select(s => new TestQuery(s.X, s.Y, s.Z, s.R, 0, 0, 0, 1, 0, 0)).ToArray();
            var result = PrimitiveHarness<Shape, ShapeOps>.Run(bvh, atEachSphere);
            var pairs = result.Pairs;
            var sphereTrianglePairs = pairs.Where(p => Combination(shapes[p.Item1], shapes[p.Item2]) == "Sphere-Triangle").ToHashSet();
            var found = new HashSet<(int, int)>();
            for (int k = 0; k < spheres.Length; k++)
                foreach (int j in result.SphereHits[k])
                    if (shapes[j].Type == ShapeType.Triangle) found.Add(spheres[k] < j ? (spheres[k], j) : (j, spheres[k]));

            // Assert
            sphereTrianglePairs.Should().BeEquivalentTo(found);
            sphereTrianglePairs.Count.Should().BeGreaterThan(500);
            pairs.Should().NotContain(p => shapes[p.Item1].Type == ShapeType.Triangle && shapes[p.Item2].Type == ShapeType.Triangle);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void FlatBvh_ShapesTouchingOnADecimalGrid_ReportsTheMixedPairsOfBruteForce(int leafSize)
        {
            // Arrange: coordinates and sizes in tenths, so many pairs touch and rounding decides; a pair test that passes
            // where the node test fails would lose the pair in the tree. Pairs of one type are left to their own ops.
            var missing = new List<string>();
            int mixedPairs = 0;

            // Act
            for (int scene = 0; scene < 120; scene++)
            {
                var rng = new Random(1000 + scene);
                double T(int lo, int hi) => rng.Next(lo, hi + 1) / 10.0;
                var shapes = new Shape[400];
                for (int i = 0; i < shapes.Length; i++)
                {
                    double x = T(-40, 40), y = T(-40, 40), z = T(-40, 40);
                    switch (rng.Next(4))
                    {
                        case 0: shapes[i] = new Sphere4(x, y, z, T(1, 12)); break;
                        case 1: shapes[i] = new Aabb(x, y, z, x + T(0, 12), y + T(0, 12), z + T(0, 12)); break;
                        case 2:
                            // half of the triangles lie in a plane z = const, where boxes and spheres touch them
                            shapes[i] = new Triangle(x, y, z, x + T(1, 12), y, z, x, y + T(1, 12), z + (rng.Next(2) == 0 ? 0 : T(-12, 12)));
                            break;
                        default:
                            int axis = rng.Next(4);
                            double l = T(0, 20);
                            shapes[i] = new Capsule(x, y, z, x + (axis == 0 ? l : 0), y + (axis == 1 ? l : 0), z + (axis == 2 ? l : axis == 3 ? T(-20, 20) : 0), T(0, 10));
                            break;
                    }
                }
                var bvh = new FlatPrimitiveBvh<Shape, ShapeOps> { LeafSize = leafSize };
                bvh.Build(shapes);
                bool Mixed((int, int) p) => shapes[p.Item1].Type != shapes[p.Item2].Type;
                var actual = PrimitiveHarness<Shape, ShapeOps>.Run(bvh, Array.Empty<TestQuery>()).Pairs.Where(Mixed).ToHashSet();
                var expected = PrimitiveHarness<Shape, ShapeOps>.BruteForce(shapes, Array.Empty<TestQuery>()).Pairs.Where(Mixed).ToList();
                mixedPairs += expected.Count;
                missing.AddRange(expected.Where(p => !actual.Contains(p)).Take(3).Select(p => $"scene {scene}: {shapes[p.Item1].Type} #{p.Item1} with {shapes[p.Item2].Type} #{p.Item2}"));
                if (actual.Count > expected.Count) missing.Add($"scene {scene}: the tree reports pairs brute force does not");
            }

            // Assert
            missing.Should().BeEmpty();
            mixedPairs.Should().BeGreaterThan(50_000);
        }
    }
}
