using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// A ready-made <see cref="IVolumeQuery{T}"/>: the space inside six planes, such as a camera frustum. It works
    /// on trees of <see cref="Sphere4"/>, <see cref="Aabb"/>, <see cref="Obb"/>, <see cref="Capsule"/>,
    /// <see cref="Triangle"/> and <see cref="Shape"/>.
    /// <para>
    /// The tests are those of frustum culling: a primitive is reported unless it lies outside one of the planes,
    /// touching included. So everything that enters the frustum is reported, and so can be a primitive that passes
    /// an edge or a corner on the outside, where no single plane has all of it outside. The result is the same on
    /// every tree.
    /// </para>
    /// <para>
    /// Every normal must have length 1 and point inside, as <see cref="HalfSpace.Through"/> makes it. A sphere or
    /// capsule with a negative radius must be deeper inside each plane than |R|. An invalid primitive is not
    /// reported, nor is anything if a plane has a NaN. An <see cref="Aabb"/> can have infinite bounds.
    /// </para>
    /// </summary>
    public struct FrustumVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Obb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>,
        IVolumeQuery<Shape>, IVolumeQuery<Shape56>, IVolumeQuery<Shape72>, IVolumeQuery<Shape80>
    {
        /// <summary>The six planes. The names are those of a camera frustum; the tests treat all six alike.</summary>
        public HalfSpace Left, Right, Bottom, Top, Near, Far;

        /// <summary>The space inside all six half spaces.</summary>
        public FrustumVolume(in HalfSpace left, in HalfSpace right, in HalfSpace bottom, in HalfSpace top, in HalfSpace near, in HalfSpace far)
        {
            Left = left; Right = right; Bottom = bottom; Top = top; Near = near; Far = far;
        }

        /// <summary>
        /// The frustum of a perspective camera at the eye that looks along <c>forward</c>. <c>up</c> is any direction
        /// that is not parallel to it; neither needs a particular length. <paramref name="fovY"/> is the full vertical
        /// angle in radians, <paramref name="aspect"/> is width / height, and the frustum reaches from
        /// <paramref name="near"/> to <paramref name="far"/> along <c>forward</c>.
        /// </summary>
        public static FrustumVolume Perspective(double eyeX, double eyeY, double eyeZ, double forwardX, double forwardY, double forwardZ,
                                                double upX, double upY, double upZ, double fovY, double aspect, double near, double far)
        {
            double l = System.Math.Sqrt(forwardX * forwardX + forwardY * forwardY + forwardZ * forwardZ);
            double fx = forwardX / l, fy = forwardY / l, fz = forwardZ / l;
            // right = forward x up, up = right x forward
            double rx = fy * upZ - fz * upY, ry = fz * upX - fx * upZ, rz = fx * upY - fy * upX;
            l = System.Math.Sqrt(rx * rx + ry * ry + rz * rz);
            rx /= l; ry /= l; rz /= l;
            double ux = ry * fz - rz * fy, uy = rz * fx - rx * fz, uz = rx * fy - ry * fx;
            double tanV = System.Math.Tan(0.5 * fovY), tanH = tanV * aspect;
            return new FrustumVolume(
                HalfSpace.Through(eyeX, eyeY, eyeZ, fx * tanH + rx, fy * tanH + ry, fz * tanH + rz),
                HalfSpace.Through(eyeX, eyeY, eyeZ, fx * tanH - rx, fy * tanH - ry, fz * tanH - rz),
                HalfSpace.Through(eyeX, eyeY, eyeZ, fx * tanV + ux, fy * tanV + uy, fz * tanV + uz),
                HalfSpace.Through(eyeX, eyeY, eyeZ, fx * tanV - ux, fy * tanV - uy, fz * tanV - uz),
                HalfSpace.Through(eyeX + fx * near, eyeY + fy * near, eyeZ + fz * near, fx, fy, fz),
                HalfSpace.Through(eyeX + fx * far, eyeY + fy * far, eyeZ + fz * far, -fx, -fy, -fz));
        }

        /// <summary>False only for a box that is outside one of the planes. A NaN, from 0 * infinity for an unbounded box, keeps the node.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Box3 nodeBox) =>
            !(Left.Deepest(nodeBox) < 0 || Right.Deepest(nodeBox) < 0 || Bottom.Deepest(nodeBox) < 0 ||
              Top.Deepest(nodeBox) < 0 || Near.Deepest(nodeBox) < 0 || Far.Deepest(nodeBox) < 0);

        // Each exact test accepts only what it proves, so a NaN fails. Where it can round differently from the node
        // test, it also requires the node test of the item's bounds.

        /// <summary>The center is less than R outside every plane.</summary>
        public bool Overlaps(in Sphere4 item) =>
            Within(Left, item) && Within(Right, item) && Within(Bottom, item) && Within(Top, item) && Within(Near, item) && Within(Far, item) &&
            MayOverlap(new SphereOps().Bounds(item));

        /// <summary>A corner of the box is inside every plane, not always the same corner.</summary>
        public bool Overlaps(in Aabb item)
        {
            if (!item.IsValid) return false;
            Box3 b = item.ToBox3();
            double sum = item.MinX + item.MinY + item.MinZ + item.MaxX + item.MaxY + item.MaxZ;
            if (!(sum - sum == 0))
                return DeepestUnbounded(Left, b) > 0 && DeepestUnbounded(Right, b) > 0 && DeepestUnbounded(Bottom, b) > 0 &&
                       DeepestUnbounded(Top, b) > 0 && DeepestUnbounded(Near, b) > 0 && DeepestUnbounded(Far, b) > 0;
            return Left.Deepest(b) > 0 && Right.Deepest(b) > 0 && Bottom.Deepest(b) > 0 && Top.Deepest(b) > 0 && Near.Deepest(b) > 0 && Far.Deepest(b) > 0;
        }

        /// <summary>As for <see cref="Aabb"/>.</summary>
        public bool Overlaps(in Obb item)
        {
            if (!item.IsValid) return false;
            item.AxisW(out double wx, out double wy, out double wz);
            return Within(Left, item, wx, wy, wz) && Within(Right, item, wx, wy, wz) && Within(Bottom, item, wx, wy, wz) &&
                   Within(Top, item, wx, wy, wz) && Within(Near, item, wx, wy, wz) && Within(Far, item, wx, wy, wz) &&
                   MayOverlap(item.WorldBounds(wx, wy, wz));
        }

        /// <summary>An end of the segment is less than R outside every plane, not always the same end.</summary>
        public bool Overlaps(in Capsule item)
        {
            // an end with a NaN or an infinity matches nothing; the comparisons below would pick the other end instead
            double sum = item.AX + item.AY + item.AZ + item.BX + item.BY + item.BZ;
            if (!(sum - sum == 0)) return false;
            return Within(Left, item) && Within(Right, item) && Within(Bottom, item) && Within(Top, item) && Within(Near, item) && Within(Far, item) &&
                   MayOverlap(new CapsuleOps().Bounds(item));
        }

        /// <summary>A vertex is inside every plane, not always the same vertex.</summary>
        public bool Overlaps(in Triangle item) =>
            item.IsValid && Within(Left, item) && Within(Right, item) && Within(Bottom, item) && Within(Top, item) && Within(Near, item) && Within(Far, item) &&
            MayOverlap(new TriangleOps().Bounds(item));

        /// <summary>The test of the primitive the shape holds; false for an empty shape.</summary>
        public bool Overlaps(in Shape item) => ShapeVolumes.Overlaps<Shape, ShapeLayout, FrustumVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape56 item) => ShapeVolumes.Overlaps<Shape56, Shape56Layout, FrustumVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape72 item) => ShapeVolumes.Overlaps<Shape72, Shape72Layout, FrustumVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape80 item) => ShapeVolumes.Overlaps<Shape80, Shape80Layout, FrustumVolume>(ref this, item);

        /// <summary>
        /// <see cref="HalfSpace.Deepest"/> for a box with an infinite bound: an axis the plane runs along adds 0, where
        /// 0 * infinity would be NaN, so the box is inside a plane it reaches to infinity in.
        /// </summary>
        private static double DeepestUnbounded(in HalfSpace p, in Box3 b) =>
            (p.NX > 0 ? p.NX * b.MaxX : p.NX < 0 ? p.NX * b.MinX : 0) + (p.NY > 0 ? p.NY * b.MaxY : p.NY < 0 ? p.NY * b.MinY : 0) +
            (p.NZ > 0 ? p.NZ * b.MaxZ : p.NZ < 0 ? p.NZ * b.MinZ : 0) + p.D;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Within(in HalfSpace p, in Sphere4 s) => p.Distance(s.X, s.Y, s.Z) > -s.R;

        /// <summary>The corner deepest inside the plane is inside it. (wx, wy, wz) is the third axis of the box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Within(in HalfSpace p, in Obb b, double wx, double wy, double wz) =>
            p.Distance(b.X, b.Y, b.Z) + b.HU * System.Math.Abs(p.NX * b.UX + p.NY * b.UY + p.NZ * b.UZ) +
            b.HV * System.Math.Abs(p.NX * b.VX + p.NY * b.VY + p.NZ * b.VZ) + b.HW * System.Math.Abs(p.NX * wx + p.NY * wy + p.NZ * wz) > 0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Within(in HalfSpace p, in Capsule c)
        {
            double a = p.Distance(c.AX, c.AY, c.AZ), b = p.Distance(c.BX, c.BY, c.BZ);
            return (a > b ? a : b) > -c.R;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Within(in HalfSpace p, in Triangle t) =>
            p.Distance(t.AX, t.AY, t.AZ) > 0 || p.Distance(t.BX, t.BY, t.BZ) > 0 || p.Distance(t.CX, t.CY, t.CZ) > 0;
    }
}
