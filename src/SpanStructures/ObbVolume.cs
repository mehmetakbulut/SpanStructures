using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// A ready-made <see cref="IVolumeQuery{T}"/>: a box in specified orientation. It works on trees of
    /// <see cref="Sphere4"/>, <see cref="Aabb"/>, <see cref="Obb"/>, <see cref="Capsule"/>, <see cref="Triangle"/> and
    /// <see cref="Shape"/>.
    /// <para>
    /// The tests are exact up to rounding and follow the rules of <see cref="Aabb"/> as a volume: a primitive
    /// overlaps when it enters the box, and touching is not enough. Spheres, capsules and triangles are moved into the
    /// frame of the box and tested as <see cref="Aabb.OverlapsSphere"/>, <see cref="Capsule.Overlaps(in Aabb)"/> and
    /// <see cref="Triangle.Overlaps(in Aabb)"/> test them, so a box with no thickness reports no triangle. Boxes use
    /// the separating axis test.
    /// </para>
    /// <para>
    /// An invalid primitive is not reported. An <see cref="Aabb"/> can have infinite bounds. A volume with a negative or NaN
    /// half extent, a NaN center or axes that cannot be normalized reports nothing, and so does <c>default</c>.
    /// </para>
    /// </summary>
    public struct ObbVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Obb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>,
        IVolumeQuery<Shape>, IVolumeQuery<Shape56>, IVolumeQuery<Shape72>, IVolumeQuery<Shape80>
    {
        /// <summary>The box, and its third axis.</summary>
        private Obb _box;
        private double _wx, _wy, _wz;
        /// <summary>1 if the box has axes and no half extent is negative or NaN; otherwise 0, and the volume reports nothing.</summary>
        private double _set;
        /// <summary>The box in its own frame, and its bounds in the world.</summary>
        private Aabb _local, _bounds;
        /// <summary>The six faces, for the node test.</summary>
        private HalfSpace _u0, _u1, _v0, _v1, _w0, _w1;

        /// <summary>The volume of <paramref name="box"/>.</summary>
        public ObbVolume(in Obb box)
        {
            this = default;
            _box = box;
            box.AxisW(out _wx, out _wy, out _wz);
            _local = box.Local;
            _set = box.HasAxes && _local.IsValid ? 1 : 0;
            Box3 b = box.WorldBounds(_wx, _wy, _wz);
            _bounds = new Aabb(b.MinX, b.MinY, b.MinZ, b.MaxX, b.MaxY, b.MaxZ);
            double cu = box.X * box.UX + box.Y * box.UY + box.Z * box.UZ, cv = box.X * box.VX + box.Y * box.VY + box.Z * box.VZ, cw = box.X * _wx + box.Y * _wy + box.Z * _wz;
            _u0 = new HalfSpace(box.UX, box.UY, box.UZ, box.HU - cu);
            _u1 = new HalfSpace(-box.UX, -box.UY, -box.UZ, box.HU + cu);
            _v0 = new HalfSpace(box.VX, box.VY, box.VZ, box.HV - cv);
            _v1 = new HalfSpace(-box.VX, -box.VY, -box.VZ, box.HV + cv);
            _w0 = new HalfSpace(_wx, _wy, _wz, box.HW - cw);
            _w1 = new HalfSpace(-_wx, -_wy, -_wz, box.HW + cw);
        }

        /// <summary>
        /// The box around the center (cx, cy, cz) with half extents <paramref name="halfU"/>, <paramref name="halfV"/>
        /// and <paramref name="halfW"/> along its axes U, V and W. U is the direction (ux, uy, uz), V is (vx, vy, vz)
        /// made perpendicular to U, and W is U x V. The directions need no particular length.
        /// </summary>
        public ObbVolume(double cx, double cy, double cz, double ux, double uy, double uz, double vx, double vy, double vz,
                         double halfU, double halfV, double halfW)
            : this(new Obb(cx, cy, cz, ux, uy, uz, vx, vy, vz, halfU, halfV, halfW)) { }

        /// <summary>
        /// The box around the center (cx, cy, cz) with half extents (halfX, halfY, halfZ), turned about its center by
        /// the quaternion (qx, qy, qz, qw), which needs no particular length.
        /// </summary>
        public static ObbVolume FromRotation(double cx, double cy, double cz, double qx, double qy, double qz, double qw,
                                             double halfX, double halfY, double halfZ) =>
            new ObbVolume(Obb.FromRotation(cx, cy, cz, qx, qy, qz, qw, halfX, halfY, halfZ));

        /// <summary>The same box as <paramref name="box"/>, with the axes of the world.</summary>
        public static ObbVolume FromAabb(in Aabb box) => new ObbVolume(Obb.FromAabb(box));

        /// <summary>The bounds of the box in the world. Invalid if the volume is.</summary>
        public readonly Aabb Bounds => _bounds;

        /// <summary>False only for a node box that misses the bounds of the box or lies outside one of its faces.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Box3 nodeBox) =>
            _set > 0 && new AabbOps().MayOverlap(_bounds, nodeBox) &&
            !(_u0.Deepest(nodeBox) < 0 || _u1.Deepest(nodeBox) < 0 || _v0.Deepest(nodeBox) < 0 ||
              _v1.Deepest(nodeBox) < 0 || _w0.Deepest(nodeBox) < 0 || _w1.Deepest(nodeBox) < 0);

        // The exact tests round differently from the node test, so each also requires the node test of the item's bounds.

        /// <summary>The signed distance from the center of the sphere to the box is below R.</summary>
        public bool Overlaps(in Sphere4 item)
        {
            ToLocal(item.X, item.Y, item.Z, out double x, out double y, out double z);
            return _local.OverlapsSphere(x, y, z, item.R) && MayOverlap(new SphereOps().Bounds(item));
        }

        /// <summary>The two boxes enter each other: no axis of the separating axis test has them apart or touching.</summary>
        public bool Overlaps(in Aabb item) => _box.Enters(_wx, _wy, _wz, _bounds, item) && MayOverlap(item.ToBox3());

        /// <summary>As for <see cref="Aabb"/>.</summary>
        public bool Overlaps(in Obb item) => item.IsValid && MayOverlap(new ObbOps().Bounds(item)) && Obb.EnterEachOther(_box, item);

        /// <summary><see cref="Capsule.Overlaps(in Aabb)"/> in the frame of the box.</summary>
        public bool Overlaps(in Capsule item) =>
            _box.ToLocal(_wx, _wy, _wz, item).Overlaps(_local) && MayOverlap(new CapsuleOps().Bounds(item));

        /// <summary><see cref="Triangle.Overlaps(in Aabb)"/> in the frame of the box.</summary>
        public bool Overlaps(in Triangle item) =>
            item.IsValid && _box.ToLocal(_wx, _wy, _wz, item).Overlaps(_local) && MayOverlap(new TriangleOps().Bounds(item));

        /// <summary>The test of the primitive the shape holds; false for an empty shape.</summary>
        public bool Overlaps(in Shape item) => ShapeVolumes.Overlaps<Shape, ShapeLayout, ObbVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape56 item) => ShapeVolumes.Overlaps<Shape56, Shape56Layout, ObbVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape72 item) => ShapeVolumes.Overlaps<Shape72, Shape72Layout, ObbVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape80 item) => ShapeVolumes.Overlaps<Shape80, Shape80Layout, ObbVolume>(ref this, item);

        /// <summary>The point in the frame of the box: its center is the origin and U, V and W are the axes.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private readonly void ToLocal(double px, double py, double pz, out double x, out double y, out double z) =>
            _box.ToLocal(_wx, _wy, _wz, px, py, pz, out x, out y, out z);
    }
}
