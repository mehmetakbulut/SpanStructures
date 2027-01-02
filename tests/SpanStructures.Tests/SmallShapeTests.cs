using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using FluentAssertions;
using SpanStructures;
using Xunit;
using ShapeOps = SpanStructures.ShapeOps<SpanStructures.Shape, SpanStructures.ShapeLayout>;

namespace SpanStructures.Tests
{
    /// <summary>
    /// Shape56, Shape72 and Shape80 answer exactly as <see cref="Shape"/> does for the types they have room for, and match
    /// nothing for the others. ShapeTests checks Shape itself.
    /// </summary>
    public class SmallShapeTests
    {
        // A type without room becomes an empty shape that still carries its tag, as if someone had set Type by hand.
        internal static Shape56 To56(Shape s) =>
            s.Type == ShapeType.Sphere ? s.Sphere : s.Type == ShapeType.Aabb ? s.Aabb : new Shape56(new Sphere4(0, 0, 0, 1e9)) { Type = s.Type };

        internal static Shape72 To72(Shape s) =>
            s.Type == ShapeType.Sphere ? s.Sphere : s.Type == ShapeType.Aabb ? s.Aabb : s.Type == ShapeType.Capsule ? s.Capsule
            : new Shape72(new Sphere4(0, 0, 0, 1e9)) { Type = s.Type };

        internal static Shape80 To80(Shape s) =>
            s.Type == ShapeType.Sphere ? s.Sphere : s.Type == ShapeType.Aabb ? s.Aabb : s.Type == ShapeType.Capsule ? s.Capsule
            : s.Type == ShapeType.Triangle ? s.Triangle : new Shape80(new Sphere4(0, 0, 0, 1e9)) { Type = s.Type };

        /// <summary>A shape for a set of types the library has no struct for, with an id next to the tag.</summary>
        [StructLayout(LayoutKind.Explicit, Size = 104)]
        private struct SphereOrObb
        {
            [FieldOffset(0)] public ShapeType Type;
            [FieldOffset(4)] public int Id;
            [FieldOffset(8)] public Sphere4 Sphere;
            [FieldOffset(8)] public Obb Obb;
        }

        private struct SphereOrObbLayout : IShapeLayout<SphereOrObb>
        {
            public bool Has(ShapeType type) => type == ShapeType.Sphere || type == ShapeType.Obb;
            public ShapeType Type(in SphereOrObb shape) => shape.Type;
            public ref readonly Sphere4 Sphere(in SphereOrObb shape) => ref shape.Sphere;
            public ref readonly Aabb Aabb(in SphereOrObb shape) => ref AbsentPrimitive.Aabb;
            public ref readonly Capsule Capsule(in SphereOrObb shape) => ref AbsentPrimitive.Capsule;
            public ref readonly Triangle Triangle(in SphereOrObb shape) => ref AbsentPrimitive.Triangle;
            public ref readonly Obb Obb(in SphereOrObb shape) => ref shape.Obb;
        }

        private static SphereOrObb ToSphereOrObb(Shape s)
        {
            var r = new SphereOrObb { Type = s.Type, Id = 7 };
            if (s.Type == ShapeType.Obb) r.Obb = s.Obb;
            else r.Sphere = s.Type == ShapeType.Sphere ? s.Sphere : new Sphere4(0, 0, 0, 1e9);
            return r;
        }

        [Fact]
        public void Shape56_AnswersAsShape() =>
            AssertAnswersAsShape<Shape56, Shape56Layout>(To56, ShapeType.Sphere, ShapeType.Aabb);

        [Fact]
        public void Shape72_AnswersAsShape() =>
            AssertAnswersAsShape<Shape72, Shape72Layout>(To72, ShapeType.Sphere, ShapeType.Aabb, ShapeType.Capsule);

        [Fact]
        public void Shape80_AnswersAsShape() =>
            AssertAnswersAsShape<Shape80, Shape80Layout>(To80, ShapeType.Sphere, ShapeType.Aabb, ShapeType.Capsule, ShapeType.Triangle);

        [Fact]
        public void LayoutOfACaller_AnswersAsShape() =>
            AssertAnswersAsShape<SphereOrObb, SphereOrObbLayout>(ToSphereOrObb, ShapeType.Sphere, ShapeType.Obb);

        private static void AssertAnswersAsShape<TShape, TLayout>(Func<Shape, TShape> convert, params ShapeType[] types)
            where TShape : unmanaged where TLayout : struct, IShapeLayout<TShape>
        {
            // Arrange: all five types and the special cases; Shape itself is empty where the smaller one has no room
            var all = ShapeTests.RandomShapes(900, 301).Concat(ShapeTests.Unmatchable()).Concat(new Shape[]
            {
                new Sphere4(0, 0, 0, double.PositiveInfinity),
                new Aabb(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity),
            }).ToArray();
            var reference = all.Select(s => types.Contains(s.Type) ? s : default).ToArray();
            var shapes = all.Select(convert).ToArray();
            var queries = ShapeTests.Queries(reference, 60, 302);

            // Act and assert: each op, bit for bit
            AssertSameOps(shapes, reference, queries, new ShapeOps<TShape, TLayout>(), types);

            // and both trees, node for node
            foreach (int leafSize in new[] { 1, 4 })
            {
                var flat = new FlatPrimitiveBvh<TShape, ShapeOps<TShape, TLayout>> { LeafSize = leafSize };
                var expected = new FlatPrimitiveBvh<Shape, ShapeOps> { LeafSize = leafSize };
                flat.Build(shapes);
                expected.Build(reference);
                SameBytes(flat.Nodes, expected.Nodes).Should().BeTrue();
                flat.LeafToInput.SequenceEqual(expected.LeafToInput).Should().BeTrue();
                PrimitiveHarness<TShape, ShapeOps<TShape, TLayout>>.Run(flat, queries).Should()
                    .BeEquivalentTo(PrimitiveHarness<Shape, ShapeOps>.Run(expected, queries), o => o.WithStrictOrdering());
            }
            var dynamic = new DynamicPrimitiveTree<TShape, ShapeOps<TShape, TLayout>>(marginAbsolute: 1000, marginRelative: 0.1);
            var expectedDynamic = new DynamicPrimitiveTree<Shape, ShapeOps>(marginAbsolute: 1000, marginRelative: 0.1);
            for (int i = 0; i < shapes.Length; i++) dynamic.CreateProxy(shapes[i], i).Should().Be(expectedDynamic.CreateProxy(reference[i], i));
            SameBytes(dynamic.Nodes, expectedDynamic.Nodes).Should().BeTrue();
            PrimitiveHarness<TShape, ShapeOps<TShape, TLayout>>.Run(dynamic, queries).Should()
                .BeEquivalentTo(PrimitiveHarness<Shape, ShapeOps>.Run(expectedDynamic, queries), o => o.WithStrictOrdering());
        }

        private static void AssertSameOps<TShape, TShapeOps>(TShape[] shapes, Shape[] reference, TestQuery[] queries, TShapeOps ops, ShapeType[] types)
            where TShape : unmanaged where TShapeOps : struct, IPrimitiveOps<TShape>
        {
            var own = new ShapeOps();
            var errors = new List<string>();
            var overlapping = new HashSet<(ShapeType, ShapeType)>();
            void Check(bool ok, int i, string what) { if (!ok && errors.Count < 20) errors.Add($"#{i} ({reference[i].Type}): {what}"); }
            for (int i = 0; i < shapes.Length; i++)
            {
                Shape r = reference[i];
                TShape s = shapes[i];
                Box3 grown = Box3.Empty, grownOwn = Box3.Empty;
                ops.Grow(s, ref grown);
                own.Grow(r, ref grownOwn);
                ops.Centroid(s, out double x, out double y, out double z);
                own.Centroid(r, out double ox, out double oy, out double oz);
                Check(Same(grown, grownOwn), i, "Grow");
                Check(Same((x, y, z), (ox, oy, oz)), i, "Centroid");
                Check(Same(ops.Bounds(s), own.Bounds(r)), i, "Bounds");
                Check(Same(ops.FatBounds(s, 10, 0.5), own.FatBounds(r, 10, 0.5)), i, "FatBounds");
                foreach (TestQuery q in queries)
                {
                    var ray = new RayQuery(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);
                    Check(ops.OverlapsSphere(s, q.X, q.Y, q.Z, q.R) == own.OverlapsSphere(r, q.X, q.Y, q.Z, q.R), i, "OverlapsSphere");
                    Check(ops.ContainsPoint(s, q.PX, q.PY, q.PZ) == own.ContainsPoint(r, q.PX, q.PY, q.PZ), i, "ContainsPoint");
                    Check(Same(ops.Ray(s, ray), own.Ray(r, ray)), i, "Ray");
                    Check(Same(ops.Distance(s, q.X, q.Y, q.Z), own.Distance(r, q.X, q.Y, q.Z)), i, "Distance");
                }
                for (int j = 0; j < shapes.Length; j++)
                {
                    bool overlap = own.Overlaps(r, reference[j]);
                    if (overlap) overlapping.Add((r.Type, reference[j].Type));
                    Check(ops.Overlaps(s, shapes[j]) == overlap, i, $"Overlaps #{j} ({reference[j].Type})");
                    Check(ops.MayOverlap(s, own.Bounds(reference[j])) == own.MayOverlap(r, own.Bounds(reference[j])), i, $"MayOverlap #{j}");
                }
            }
            errors.Should().BeEmpty();
            foreach (ShapeType a in types)
                foreach (ShapeType b in types)
                    overlapping.Contains((a, b)).Should().Be(a != ShapeType.Triangle || b != ShapeType.Triangle, $"{a} and {b} should be compared on a pair that overlaps");
        }

        private static bool Same<TValue>(TValue a, TValue b) where TValue : unmanaged => SameBytes<TValue>(new[] { a }, new[] { b });

        private static bool SameBytes<TValue>(ReadOnlySpan<TValue> a, ReadOnlySpan<TValue> b) where TValue : unmanaged =>
            MemoryMarshal.AsBytes(a).SequenceEqual(MemoryMarshal.AsBytes(b));

        [Fact]
        public void SmallShapes_HaveTheSizeInTheirNameAndDoNotAllocate()
        {
            // Arrange
            var shapes = ShapeTests.RandomShapes(1500, 303);
            var moved = ShapeTests.RandomShapes(1500, 304);

            // Act
            long allocated = PrimitiveHarness<Shape56, ShapeOps<Shape56, Shape56Layout>>.AllocatedBytes(shapes.Select(To56).ToArray(), moved.Select(To56).ToArray()) +
                             PrimitiveHarness<Shape72, ShapeOps<Shape72, Shape72Layout>>.AllocatedBytes(shapes.Select(To72).ToArray(), moved.Select(To72).ToArray()) +
                             PrimitiveHarness<Shape80, ShapeOps<Shape80, Shape80Layout>>.AllocatedBytes(shapes.Select(To80).ToArray(), moved.Select(To80).ToArray());

            // Assert
            (Unsafe.SizeOf<Shape56>(), Unsafe.SizeOf<Shape72>(), Unsafe.SizeOf<Shape80>()).Should().Be((56, 72, 80));
            Unsafe.SizeOf<FlatBvhBuildItem>().Should().Be(80);
            allocated.Should().Be(0);
        }

        [Fact]
        public void SmallShapes_ConstructorsAndConversions_SetTheTagAndThePrimitive()
        {
            // Arrange
            var sphere = new Sphere4(1, 2, 3, 4);
            var box = new Aabb(1, 2, 3, 4, 5, 6);
            var capsule = new Capsule(1, 2, 3, 4, 5, 6, 7);
            var triangle = new Triangle(1, 2, 3, 4, 5, 6, 7, 8, 10);

            // Act
            Shape56 sphere56 = sphere, box56 = box;
            Shape72 sphere72 = sphere, box72 = box, capsule72 = capsule;
            Shape80 sphere80 = sphere, box80 = box, capsule80 = capsule, triangle80 = triangle;

            // Assert
            (sphere56.Type, sphere56.Sphere, box56.Type, box56.Aabb).Should().Be((ShapeType.Sphere, sphere, ShapeType.Aabb, box));
            (sphere72.Type, sphere72.Sphere, box72.Type, box72.Aabb).Should().Be((ShapeType.Sphere, sphere, ShapeType.Aabb, box));
            (sphere80.Type, sphere80.Sphere, box80.Type, box80.Aabb).Should().Be((ShapeType.Sphere, sphere, ShapeType.Aabb, box));
            (capsule72.Type, capsule72.Capsule, capsule80.Type, capsule80.Capsule).Should().Be((ShapeType.Capsule, capsule, ShapeType.Capsule, capsule));
            (triangle80.Type, triangle80.Triangle).Should().Be((ShapeType.Triangle, triangle));
            (default(Shape56).Type, default(Shape72).Type, default(Shape80).Type).Should().Be((ShapeType.None, ShapeType.None, ShapeType.None));
        }
    }
}
