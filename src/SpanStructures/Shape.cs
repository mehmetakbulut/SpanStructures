using System.Runtime.InteropServices;

namespace SpanStructures
{
    /// <summary>Which primitive a <see cref="Shape"/> holds.</summary>
    public enum ShapeType
    {
        /// <summary>No primitive: matches nothing. The tag of <c>default(Shape)</c>.</summary>
        None = 0,
        /// <summary><see cref="Shape.Sphere"/> is set.</summary>
        Sphere = 1,
        /// <summary><see cref="Shape.Aabb"/> is set.</summary>
        Aabb = 2,
        /// <summary><see cref="Shape.Capsule"/> is set.</summary>
        Capsule = 3,
        /// <summary><see cref="Shape.Triangle"/> is set.</summary>
        Triangle = 4,
        /// <summary><see cref="Shape.Obb"/> is set.</summary>
        Obb = 5,
    }

    /// <summary>
    /// A sphere, axis-aligned box, oriented box, capsule or triangle, so that one tree can hold all five. Only the
    /// primitive specified by <see cref="Type"/> is valid. Creating a shape from a primitive, with a constructor or a conversion, sets
    /// <see cref="Type"/>; setting a primitive field directly does not. A shape whose <see cref="Type"/> is
    /// <see cref="ShapeType.None"/>, or no <see cref="ShapeType"/> value, is empty: no query or pair reports it.
    /// 104 bytes: <see cref="Type"/>, then the primitives in the same 96 bytes.
    /// </summary>
    [StructLayout(LayoutKind.Explicit, Size = 104)]
    public struct Shape
    {
        /// <summary>The primitive this shape holds.</summary>
        [FieldOffset(0)] public ShapeType Type;
        /// <summary>The sphere, when <see cref="Type"/> is <see cref="ShapeType.Sphere"/>.</summary>
        [FieldOffset(8)] public Sphere4 Sphere;
        /// <summary>The box, when <see cref="Type"/> is <see cref="ShapeType.Aabb"/>.</summary>
        [FieldOffset(8)] public Aabb Aabb;
        /// <summary>The capsule, when <see cref="Type"/> is <see cref="ShapeType.Capsule"/>.</summary>
        [FieldOffset(8)] public Capsule Capsule;
        /// <summary>The triangle, when <see cref="Type"/> is <see cref="ShapeType.Triangle"/>.</summary>
        [FieldOffset(8)] public Triangle Triangle;
        /// <summary>The oriented box, when <see cref="Type"/> is <see cref="ShapeType.Obb"/>.</summary>
        [FieldOffset(8)] public Obb Obb;

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public Shape(in Sphere4 sphere) { this = default; Type = ShapeType.Sphere; Sphere = sphere; }

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public Shape(in Aabb box) { this = default; Type = ShapeType.Aabb; Aabb = box; }

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public Shape(in Capsule capsule) { this = default; Type = ShapeType.Capsule; Capsule = capsule; }

        /// <summary>A shape holding <paramref name="triangle"/>.</summary>
        public Shape(in Triangle triangle) { this = default; Type = ShapeType.Triangle; Triangle = triangle; }

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public Shape(in Obb box) { this = default; Type = ShapeType.Obb; Obb = box; }

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public static implicit operator Shape(in Sphere4 sphere) => new Shape(sphere);

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public static implicit operator Shape(in Aabb box) => new Shape(box);

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public static implicit operator Shape(in Capsule capsule) => new Shape(capsule);

        /// <summary>A shape holding <paramref name="triangle"/>.</summary>
        public static implicit operator Shape(in Triangle triangle) => new Shape(triangle);

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public static implicit operator Shape(in Obb box) => new Shape(box);
    }

    /// <summary>
    /// Ops for <see cref="Shape"/>. Every method on one shape calls the ops of the primitive it holds
    /// (<see cref="SphereOps"/>, <see cref="AabbOps"/>, <see cref="CapsuleOps"/>, <see cref="TriangleOps"/> or
    /// <see cref="ObbOps"/>), and <see cref="Overlaps"/> does the same for two shapes of one type. Pairs of different types:
    /// <list type="bullet">
    /// <item>Sphere and box: the box's signed distance at the center is below R, <see cref="Aabb.OverlapsSphere"/>;
    /// the pair a sphere query at the sphere would report.</item>
    /// <item>Sphere and capsule: <see cref="Capsule.OverlapsSphere"/>, and the bounds of the two meet. The bounds only
    /// matter when the two touch to within rounding; they keep the pair set independent of the tree.</item>
    /// <item>Box and capsule: <see cref="Capsule.Overlaps(in Aabb)"/>.</item>
    /// <item>Triangle and sphere: <see cref="Triangle.OverlapsSphere"/>, and the bounds of the two meet, as for
    /// sphere and capsule.</item>
    /// <item>Triangle and box: <see cref="Triangle.Overlaps(in Aabb)"/>.</item>
    /// <item>Triangle and capsule: <see cref="Triangle.Overlaps(in Capsule)"/>.</item>
    /// <item>Oriented box and sphere: <see cref="Obb.OverlapsSphere"/>, and the bounds of the two meet, as for sphere
    /// and capsule.</item>
    /// <item>Oriented box and axis-aligned box, capsule or triangle: <see cref="Obb.Overlaps(in Aabb)"/>,
    /// <see cref="Obb.Overlaps(in Capsule)"/> and <see cref="Obb.Overlaps(in Triangle)"/>.</item>
    /// <item>Two triangles never overlap, as in <see cref="TriangleOps"/>.</item>
    /// </list>
    /// A shape with <see cref="ShapeType.None"/> or an unknown tag matches nothing: empty bounds, a NaN centroid
    /// (which the SAH build leaves out of its binning range), and +inf for rays and distances.
    /// </summary>
    public struct ShapeOps : IPrimitiveOps<Shape>
    {
        /// <inheritdoc/>
        public void Grow(in Shape p, ref Box3 box)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: new SphereOps().Grow(p.Sphere, ref box); break;
                case ShapeType.Aabb: new AabbOps().Grow(p.Aabb, ref box); break;
                case ShapeType.Capsule: new CapsuleOps().Grow(p.Capsule, ref box); break;
                case ShapeType.Triangle: new TriangleOps().Grow(p.Triangle, ref box); break;
                case ShapeType.Obb: new ObbOps().Grow(p.Obb, ref box); break;
            }
        }

        /// <inheritdoc/>
        public Box3 Bounds(in Shape p)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().Bounds(p.Sphere);
                case ShapeType.Aabb: return new AabbOps().Bounds(p.Aabb);
                case ShapeType.Capsule: return new CapsuleOps().Bounds(p.Capsule);
                case ShapeType.Triangle: return new TriangleOps().Bounds(p.Triangle);
                case ShapeType.Obb: return new ObbOps().Bounds(p.Obb);
                default: return Box3.Empty;
            }
        }

        /// <summary>The centroid of the primitive the shape holds; NaN for <see cref="ShapeType.None"/> or an unknown tag.</summary>
        public void Centroid(in Shape p, out double x, out double y, out double z)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: new SphereOps().Centroid(p.Sphere, out x, out y, out z); break;
                case ShapeType.Aabb: new AabbOps().Centroid(p.Aabb, out x, out y, out z); break;
                case ShapeType.Capsule: new CapsuleOps().Centroid(p.Capsule, out x, out y, out z); break;
                case ShapeType.Triangle: new TriangleOps().Centroid(p.Triangle, out x, out y, out z); break;
                case ShapeType.Obb: new ObbOps().Centroid(p.Obb, out x, out y, out z); break;
                default: x = double.NaN; y = double.NaN; z = double.NaN; break;
            }
        }

        /// <inheritdoc/>
        public double Center(in Shape p, int axis)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().Center(p.Sphere, axis);
                case ShapeType.Aabb: return new AabbOps().Center(p.Aabb, axis);
                case ShapeType.Capsule: return new CapsuleOps().Center(p.Capsule, axis);
                case ShapeType.Triangle: return new TriangleOps().Center(p.Triangle, axis);
                case ShapeType.Obb: return new ObbOps().Center(p.Obb, axis);
                default: return double.NaN;
            }
        }

        /// <summary>The fat bounds of the primitive the shape holds, so the margin follows that primitive's rule.</summary>
        public Box3 FatBounds(in Shape p, double marginAbsolute, double marginRelative)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().FatBounds(p.Sphere, marginAbsolute, marginRelative);
                case ShapeType.Aabb: return new AabbOps().FatBounds(p.Aabb, marginAbsolute, marginRelative);
                case ShapeType.Capsule: return new CapsuleOps().FatBounds(p.Capsule, marginAbsolute, marginRelative);
                case ShapeType.Triangle: return new TriangleOps().FatBounds(p.Triangle, marginAbsolute, marginRelative);
                case ShapeType.Obb: return new ObbOps().FatBounds(p.Obb, marginAbsolute, marginRelative);
                default: return Box3.Empty;
            }
        }

        /// <inheritdoc/>
        public bool OverlapsSphere(in Shape p, double x, double y, double z, double r)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().OverlapsSphere(p.Sphere, x, y, z, r);
                case ShapeType.Aabb: return new AabbOps().OverlapsSphere(p.Aabb, x, y, z, r);
                case ShapeType.Capsule: return new CapsuleOps().OverlapsSphere(p.Capsule, x, y, z, r);
                case ShapeType.Triangle: return new TriangleOps().OverlapsSphere(p.Triangle, x, y, z, r);
                case ShapeType.Obb: return new ObbOps().OverlapsSphere(p.Obb, x, y, z, r);
                default: return false;
            }
        }

        /// <inheritdoc/>
        public bool ContainsPoint(in Shape p, double x, double y, double z)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().ContainsPoint(p.Sphere, x, y, z);
                case ShapeType.Aabb: return new AabbOps().ContainsPoint(p.Aabb, x, y, z);
                case ShapeType.Capsule: return new CapsuleOps().ContainsPoint(p.Capsule, x, y, z);
                case ShapeType.Triangle: return new TriangleOps().ContainsPoint(p.Triangle, x, y, z);
                case ShapeType.Obb: return new ObbOps().ContainsPoint(p.Obb, x, y, z);
                default: return false;
            }
        }

        /// <inheritdoc/>
        public double Ray(in Shape p, in RayQuery ray)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().Ray(p.Sphere, ray);
                case ShapeType.Aabb: return new AabbOps().Ray(p.Aabb, ray);
                case ShapeType.Capsule: return new CapsuleOps().Ray(p.Capsule, ray);
                case ShapeType.Triangle: return new TriangleOps().Ray(p.Triangle, ray);
                case ShapeType.Obb: return new ObbOps().Ray(p.Obb, ray);
                default: return double.PositiveInfinity;
            }
        }

        /// <inheritdoc/>
        public double Distance(in Shape p, double x, double y, double z)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().Distance(p.Sphere, x, y, z);
                case ShapeType.Aabb: return new AabbOps().Distance(p.Aabb, x, y, z);
                case ShapeType.Capsule: return new CapsuleOps().Distance(p.Capsule, x, y, z);
                case ShapeType.Triangle: return new TriangleOps().Distance(p.Triangle, x, y, z);
                case ShapeType.Obb: return new ObbOps().Distance(p.Obb, x, y, z);
                default: return double.PositiveInfinity;
            }
        }

        /// <summary>
        /// The node test of the primitive the shape holds. It also covers the other types in the node: each mixed
        /// test of <see cref="Overlaps"/> is false unless the bounds of the two meet. A triangle's node test is its
        /// bounds against the node, where <see cref="TriangleOps"/> skips every node.
        /// </summary>
        public bool MayOverlap(in Shape p, in Box3 box)
        {
            switch (p.Type)
            {
                case ShapeType.Sphere: return new SphereOps().MayOverlap(p.Sphere, box);
                case ShapeType.Aabb: return new AabbOps().MayOverlap(p.Aabb, box);
                case ShapeType.Capsule: return new CapsuleOps().MayOverlap(p.Capsule, box);
                case ShapeType.Triangle: return p.Triangle.BoundsMeet(box);
                case ShapeType.Obb: return new ObbOps().MayOverlap(p.Obb, box);
                default: return false;
            }
        }

        /// <summary>
        /// Two shapes of one type: that type's pair test. Different types: see <see cref="ShapeOps"/>. The
        /// order of the arguments does not matter: the tags decide which shape is which operand of a mixed test.
        /// </summary>
        public bool Overlaps(in Shape a, in Shape b)
        {
            switch (a.Type)
            {
                case ShapeType.Sphere:
                    switch (b.Type)
                    {
                        case ShapeType.Sphere: return new SphereOps().Overlaps(a.Sphere, b.Sphere);
                        case ShapeType.Aabb: return SphereBox(a.Sphere, b.Aabb);
                        case ShapeType.Capsule: return SphereCapsule(a.Sphere, b.Capsule);
                        case ShapeType.Triangle: return SphereTriangle(a.Sphere, b.Triangle);
                        case ShapeType.Obb: return SphereObb(a.Sphere, b.Obb);
                        default: return false;
                    }
                case ShapeType.Aabb:
                    switch (b.Type)
                    {
                        case ShapeType.Sphere: return SphereBox(b.Sphere, a.Aabb);
                        case ShapeType.Aabb: return new AabbOps().Overlaps(a.Aabb, b.Aabb);
                        case ShapeType.Capsule: return b.Capsule.Overlaps(a.Aabb);
                        case ShapeType.Triangle: return b.Triangle.Overlaps(a.Aabb);
                        case ShapeType.Obb: return b.Obb.Overlaps(a.Aabb);
                        default: return false;
                    }
                case ShapeType.Capsule:
                    switch (b.Type)
                    {
                        case ShapeType.Sphere: return SphereCapsule(b.Sphere, a.Capsule);
                        case ShapeType.Aabb: return a.Capsule.Overlaps(b.Aabb);
                        case ShapeType.Capsule: return new CapsuleOps().Overlaps(a.Capsule, b.Capsule);
                        case ShapeType.Triangle: return b.Triangle.Overlaps(a.Capsule);
                        case ShapeType.Obb: return b.Obb.Overlaps(a.Capsule);
                        default: return false;
                    }
                case ShapeType.Triangle:
                    switch (b.Type)
                    {
                        case ShapeType.Sphere: return SphereTriangle(b.Sphere, a.Triangle);
                        case ShapeType.Aabb: return a.Triangle.Overlaps(b.Aabb);
                        case ShapeType.Capsule: return a.Triangle.Overlaps(b.Capsule);
                        case ShapeType.Triangle: return new TriangleOps().Overlaps(a.Triangle, b.Triangle);
                        case ShapeType.Obb: return b.Obb.Overlaps(a.Triangle);
                        default: return false;
                    }
                case ShapeType.Obb:
                    switch (b.Type)
                    {
                        case ShapeType.Sphere: return SphereObb(b.Sphere, a.Obb);
                        case ShapeType.Aabb: return a.Obb.Overlaps(b.Aabb);
                        case ShapeType.Capsule: return a.Obb.Overlaps(b.Capsule);
                        case ShapeType.Triangle: return a.Obb.Overlaps(b.Triangle);
                        case ShapeType.Obb: return new ObbOps().Overlaps(a.Obb, b.Obb);
                        default: return false;
                    }
                default:
                    return false;
            }
        }

        private static bool SphereBox(in Sphere4 s, in Aabb box) => box.OverlapsSphere(s.X, s.Y, s.Z, s.R);

        /// <summary>
        /// The exact test alone can pass by rounding where the sphere's node test fails, and the pair would then
        /// depend on the tree. Requiring both node tests against the other's bounds removes those cases.
        /// </summary>
        private static bool SphereCapsule(in Sphere4 s, in Capsule c) =>
            c.OverlapsSphere(s.X, s.Y, s.Z, s.R) &&
            new SphereOps().MayOverlap(s, new CapsuleOps().Bounds(c)) && new CapsuleOps().MayOverlap(c, new SphereOps().Bounds(s));

        /// <summary>As <see cref="SphereCapsule"/>: the exact test, and both node tests against the other's bounds.</summary>
        private static bool SphereTriangle(in Sphere4 s, in Triangle t) =>
            t.OverlapsSphere(s.X, s.Y, s.Z, s.R) &&
            new SphereOps().MayOverlap(s, new TriangleOps().Bounds(t)) && t.BoundsMeet(new SphereOps().Bounds(s));

        /// <summary>As <see cref="SphereCapsule"/>: the exact test, and both node tests against the other's bounds.</summary>
        private static bool SphereObb(in Sphere4 s, in Obb b) =>
            b.BoundsMeet(new SphereOps().Bounds(s)) && b.OverlapsSphere(s.X, s.Y, s.Z, s.R) &&
            new SphereOps().MayOverlap(s, new ObbOps().Bounds(b));
    }
}
