using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// Ops for a shape, which holds one of several primitive types: <see cref="Shape"/>, <see cref="Shape56"/>,
    /// <see cref="Shape72"/> or <see cref="Shape80"/>, each with the layout named after it. Every method on one shape
    /// calls the ops of the primitive it holds (<see cref="SphereOps"/>, <see cref="AabbOps"/>, <see cref="CapsuleOps"/>, <see cref="TriangleOps"/> or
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
    /// A shape with <see cref="ShapeType.None"/>, an unknown tag or a type it has no room for matches nothing: empty
    /// bounds, a NaN centroid (which the SAH build leaves out of its binning range), and +inf for rays and distances.
    /// </summary>
    public struct ShapeOps<TShape, TLayout> : IPrimitiveOps<TShape> where TShape : unmanaged where TLayout : struct, IShapeLayout<TShape>
    {
        // Ifs instead of a switch: Has is a constant in each instantiation, so the branches of the types the shape cannot hold go away.

        /// <inheritdoc/>
        public void Grow(in TShape p, ref Box3 box)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) new SphereOps().Grow(layout.Sphere(p), ref box);
            else if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) new AabbOps().Grow(layout.Aabb(p), ref box);
            else if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) new CapsuleOps().Grow(layout.Capsule(p), ref box);
            else if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) new TriangleOps().Grow(layout.Triangle(p), ref box);
            else if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) new ObbOps().Grow(layout.Obb(p), ref box);
        }

        /// <inheritdoc/>
        public Box3 Bounds(in TShape p)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return new SphereOps().Bounds(layout.Sphere(p));
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return new AabbOps().Bounds(layout.Aabb(p));
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return new CapsuleOps().Bounds(layout.Capsule(p));
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return new TriangleOps().Bounds(layout.Triangle(p));
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return new ObbOps().Bounds(layout.Obb(p));
            return Box3.Empty;
        }

        /// <summary>The centroid of the primitive the shape holds; NaN for a shape that matches nothing.</summary>
        public void Centroid(in TShape p, out double x, out double y, out double z)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) new SphereOps().Centroid(layout.Sphere(p), out x, out y, out z);
            else if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) new AabbOps().Centroid(layout.Aabb(p), out x, out y, out z);
            else if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) new CapsuleOps().Centroid(layout.Capsule(p), out x, out y, out z);
            else if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) new TriangleOps().Centroid(layout.Triangle(p), out x, out y, out z);
            else if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) new ObbOps().Centroid(layout.Obb(p), out x, out y, out z);
            else x = y = z = double.NaN;
        }

        /// <summary>The fat bounds of the primitive the shape holds, so the margin follows that primitive's rule.</summary>
        public Box3 FatBounds(in TShape p, double marginAbsolute, double marginRelative)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return new SphereOps().FatBounds(layout.Sphere(p), marginAbsolute, marginRelative);
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return new AabbOps().FatBounds(layout.Aabb(p), marginAbsolute, marginRelative);
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return new CapsuleOps().FatBounds(layout.Capsule(p), marginAbsolute, marginRelative);
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return new TriangleOps().FatBounds(layout.Triangle(p), marginAbsolute, marginRelative);
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return new ObbOps().FatBounds(layout.Obb(p), marginAbsolute, marginRelative);
            return Box3.Empty;
        }

        /// <inheritdoc/>
        public bool OverlapsSphere(in TShape p, double x, double y, double z, double r)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return new SphereOps().OverlapsSphere(layout.Sphere(p), x, y, z, r);
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return new AabbOps().OverlapsSphere(layout.Aabb(p), x, y, z, r);
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return new CapsuleOps().OverlapsSphere(layout.Capsule(p), x, y, z, r);
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return new TriangleOps().OverlapsSphere(layout.Triangle(p), x, y, z, r);
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return new ObbOps().OverlapsSphere(layout.Obb(p), x, y, z, r);
            return false;
        }

        /// <inheritdoc/>
        public bool ContainsPoint(in TShape p, double x, double y, double z)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return new SphereOps().ContainsPoint(layout.Sphere(p), x, y, z);
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return new AabbOps().ContainsPoint(layout.Aabb(p), x, y, z);
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return new CapsuleOps().ContainsPoint(layout.Capsule(p), x, y, z);
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return new TriangleOps().ContainsPoint(layout.Triangle(p), x, y, z);
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return new ObbOps().ContainsPoint(layout.Obb(p), x, y, z);
            return false;
        }

        /// <inheritdoc/>
        public double Ray(in TShape p, in RayQuery ray)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return new SphereOps().Ray(layout.Sphere(p), ray);
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return new AabbOps().Ray(layout.Aabb(p), ray);
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return new CapsuleOps().Ray(layout.Capsule(p), ray);
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return new TriangleOps().Ray(layout.Triangle(p), ray);
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return new ObbOps().Ray(layout.Obb(p), ray);
            return double.PositiveInfinity;
        }

        /// <inheritdoc/>
        public double Distance(in TShape p, double x, double y, double z)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return new SphereOps().Distance(layout.Sphere(p), x, y, z);
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return new AabbOps().Distance(layout.Aabb(p), x, y, z);
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return new CapsuleOps().Distance(layout.Capsule(p), x, y, z);
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return new TriangleOps().Distance(layout.Triangle(p), x, y, z);
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return new ObbOps().Distance(layout.Obb(p), x, y, z);
            return double.PositiveInfinity;
        }

        /// <summary>
        /// The node test of the primitive the shape holds. It also covers the other types in the node: each mixed
        /// test of <see cref="Overlaps"/> is false unless the bounds of the two meet. A triangle's node test is its
        /// bounds against the node, where <see cref="TriangleOps"/> skips every node.
        /// </summary>
        public bool MayOverlap(in TShape p, in Box3 box)
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(p);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return new SphereOps().MayOverlap(layout.Sphere(p), box);
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return new AabbOps().MayOverlap(layout.Aabb(p), box);
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return new CapsuleOps().MayOverlap(layout.Capsule(p), box);
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return layout.Triangle(p).BoundsMeet(box);
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return new ObbOps().MayOverlap(layout.Obb(p), box);
            return false;
        }

        /// <summary>
        /// Two shapes of one type: that type's pair test. Different types: see <see cref="ShapeOps{TShape, TLayout}"/>. The
        /// order of the arguments does not matter: the tags decide which shape is which operand of a mixed test.
        /// </summary>
        public bool Overlaps(in TShape a, in TShape b)
        {
            var layout = new TLayout();
            return layout.Type(a) <= layout.Type(b) ? OverlapsOrdered(a, b) : OverlapsOrdered(b, a);
        }

        /// <summary><see cref="Overlaps"/> where the type of <paramref name="a"/> does not come after that of <paramref name="b"/>.</summary>
        private static bool OverlapsOrdered(in TShape a, in TShape b)
        {
            var layout = new TLayout();
            ShapeType ta = layout.Type(a), tb = layout.Type(b);
            bool aabb = layout.Has(ShapeType.Aabb), capsule = layout.Has(ShapeType.Capsule), triangle = layout.Has(ShapeType.Triangle), obb = layout.Has(ShapeType.Obb);
            if (layout.Has(ShapeType.Sphere) && ta == ShapeType.Sphere)
            {
                if (tb == ShapeType.Sphere) return new SphereOps().Overlaps(layout.Sphere(a), layout.Sphere(b));
                if (aabb && tb == ShapeType.Aabb) return ShapePairs.Overlaps(layout.Sphere(a), layout.Aabb(b));
                if (capsule && tb == ShapeType.Capsule) return ShapePairs.Overlaps(layout.Sphere(a), layout.Capsule(b));
                if (triangle && tb == ShapeType.Triangle) return ShapePairs.Overlaps(layout.Sphere(a), layout.Triangle(b));
                if (obb && tb == ShapeType.Obb) return ShapePairs.Overlaps(layout.Sphere(a), layout.Obb(b));
                return false;
            }
            if (aabb && ta == ShapeType.Aabb)
            {
                if (tb == ShapeType.Aabb) return new AabbOps().Overlaps(layout.Aabb(a), layout.Aabb(b));
                if (capsule && tb == ShapeType.Capsule) return layout.Capsule(b).Overlaps(layout.Aabb(a));
                if (triangle && tb == ShapeType.Triangle) return layout.Triangle(b).Overlaps(layout.Aabb(a));
                if (obb && tb == ShapeType.Obb) return layout.Obb(b).Overlaps(layout.Aabb(a));
                return false;
            }
            if (capsule && ta == ShapeType.Capsule)
            {
                if (tb == ShapeType.Capsule) return new CapsuleOps().Overlaps(layout.Capsule(a), layout.Capsule(b));
                if (triangle && tb == ShapeType.Triangle) return layout.Triangle(b).Overlaps(layout.Capsule(a));
                if (obb && tb == ShapeType.Obb) return layout.Obb(b).Overlaps(layout.Capsule(a));
                return false;
            }
            if (triangle && ta == ShapeType.Triangle) return obb && tb == ShapeType.Obb && layout.Obb(b).Overlaps(layout.Triangle(a)); // two triangles never overlap
            return obb && ta == ShapeType.Obb && tb == ShapeType.Obb && new ObbOps().Overlaps(layout.Obb(a), layout.Obb(b));
        }
    }

    /// <summary>The pair tests of a sphere with another type.</summary>
    internal static class ShapePairs
    {
        internal static bool Overlaps(in Sphere4 s, in Aabb box) => box.OverlapsSphere(s.X, s.Y, s.Z, s.R);

        /// <summary>
        /// The exact test alone can pass by rounding where the sphere's node test fails, and the pair would then
        /// depend on the tree. Requiring both node tests against the other's bounds removes those cases.
        /// </summary>
        internal static bool Overlaps(in Sphere4 s, in Capsule c) =>
            c.OverlapsSphere(s.X, s.Y, s.Z, s.R) &&
            new SphereOps().MayOverlap(s, new CapsuleOps().Bounds(c)) && new CapsuleOps().MayOverlap(c, new SphereOps().Bounds(s));

        /// <summary>As for a capsule: the exact test, and both node tests against the other's bounds.</summary>
        internal static bool Overlaps(in Sphere4 s, in Triangle t) =>
            t.OverlapsSphere(s.X, s.Y, s.Z, s.R) &&
            new SphereOps().MayOverlap(s, new TriangleOps().Bounds(t)) && t.BoundsMeet(new SphereOps().Bounds(s));

        /// <summary>As for a capsule: the exact test, and both node tests against the other's bounds.</summary>
        internal static bool Overlaps(in Sphere4 s, in Obb b) =>
            b.BoundsMeet(new SphereOps().Bounds(s)) && b.OverlapsSphere(s.X, s.Y, s.Z, s.R) &&
            new SphereOps().MayOverlap(s, new ObbOps().Bounds(b));
    }
    /// <summary>How a ready-made volume, which has an exact test for every primitive, tests a shape.</summary>
    internal static class ShapeVolumes
    {
        /// <summary>The test of the primitive the shape holds; false for an empty shape.</summary>
        internal static bool Overlaps<TShape, TLayout, TVolume>(ref TVolume volume, in TShape item)
            where TShape : unmanaged where TLayout : struct, IShapeLayout<TShape>
            where TVolume : struct, IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>, IVolumeQuery<Obb>
        {
            var layout = new TLayout();
            ShapeType type = layout.Type(item);
            if (layout.Has(ShapeType.Sphere) && type == ShapeType.Sphere) return volume.Overlaps(layout.Sphere(item));
            if (layout.Has(ShapeType.Aabb) && type == ShapeType.Aabb) return volume.Overlaps(layout.Aabb(item));
            if (layout.Has(ShapeType.Capsule) && type == ShapeType.Capsule) return volume.Overlaps(layout.Capsule(item));
            if (layout.Has(ShapeType.Triangle) && type == ShapeType.Triangle) return volume.Overlaps(layout.Triangle(item));
            if (layout.Has(ShapeType.Obb) && type == ShapeType.Obb) return volume.Overlaps(layout.Obb(item));
            return false;
        }
    }
}
