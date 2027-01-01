using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// A ready-made <see cref="IVolumeQuery{T}"/>: a box in specified orientation. It works on trees of
    /// <see cref="Sphere4"/>, <see cref="Aabb"/>, <see cref="Capsule"/>, <see cref="Triangle"/> and <see cref="Shape"/>.
    /// <para>
    /// The tests are exact up to rounding and follow the rules of <see cref="Aabb"/> as a volume: a primitive
    /// overlaps when it enters the box, and touching is not enough. Spheres, capsules and triangles are moved into the
    /// frame of the box and tested as <see cref="Aabb.OverlapsSphere"/>, <see cref="Capsule.Overlaps(in Aabb)"/> and
    /// <see cref="Triangle.Overlaps(in Aabb)"/> test them, so a box with no thickness reports no triangle. Boxes use
    /// the separating axis test.
    /// </para>
    /// <para>
    /// An invalid primitive is not reported. A box can have infinite bounds. A volume with a negative or NaN
    /// half extent, a NaN center or axes that cannot be normalized reports nothing, and so does <c>default</c>.
    /// </para>
    /// </summary>
    public struct ObbVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>, IVolumeQuery<Shape>
    {
        /// <summary>The box, and its third axis.</summary>
        private Obb _box;
        private double _wx, _wy, _wz;
        /// <summary>1 once the box is set, so that <c>default</c>, which has no axes, reports nothing.</summary>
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
            _set = box.HasAxes ? 1 : 0;
            box.AxisW(out _wx, out _wy, out _wz);
            _local = box.Local;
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
        public bool Overlaps(in Aabb item)
        {
            // the axes of the world, and false for an invalid item or volume
            if (!(_set > 0 && item.Overlaps(_bounds))) return false;
            double sum = item.MinX + item.MinY + item.MinZ + item.MaxX + item.MaxY + item.MaxZ;
            // only the part of the item inside the bounds of the volume can enter it, and that part is finite
            return OverlapsFinite(sum - sum == 0 ? item : item.Clip(_bounds));
        }

        private bool OverlapsFinite(in Aabb item)
        {
            double ax = 0.5 * (item.MaxX - item.MinX), ay = 0.5 * (item.MaxY - item.MinY), az = 0.5 * (item.MaxZ - item.MinZ);
            double tx = _box.X - (0.5 * item.MinX + 0.5 * item.MaxX), ty = _box.Y - (0.5 * item.MinY + 0.5 * item.MaxY), tz = _box.Z - (0.5 * item.MinZ + 0.5 * item.MaxZ);
            // the axes of the box
            if (!(Abs(tx * _box.UX + ty * _box.UY + tz * _box.UZ) < ax * Abs(_box.UX) + ay * Abs(_box.UY) + az * Abs(_box.UZ) + _box.HU)) return false;
            if (!(Abs(tx * _box.VX + ty * _box.VY + tz * _box.VZ) < ax * Abs(_box.VX) + ay * Abs(_box.VY) + az * Abs(_box.VZ) + _box.HV)) return false;
            if (!(Abs(tx * _wx + ty * _wy + tz * _wz) < ax * Abs(_wx) + ay * Abs(_wy) + az * Abs(_wz) + _box.HW)) return false;
            // an axis of the world crossed with an axis of the box
            double aux = Abs(_box.UX) + Obb.Eps, auy = Abs(_box.UY) + Obb.Eps, auz = Abs(_box.UZ) + Obb.Eps;
            double avx = Abs(_box.VX) + Obb.Eps, avy = Abs(_box.VY) + Obb.Eps, avz = Abs(_box.VZ) + Obb.Eps;
            double awx = Abs(_wx) + Obb.Eps, awy = Abs(_wy) + Obb.Eps, awz = Abs(_wz) + Obb.Eps;
            return Abs(tz * _box.UY - ty * _box.UZ) < ay * auz + az * auy + _box.HV * awx + _box.HW * avx &&
                   Abs(tz * _box.VY - ty * _box.VZ) < ay * avz + az * avy + _box.HU * awx + _box.HW * aux &&
                   Abs(tz * _wy - ty * _wz) < ay * awz + az * awy + _box.HU * avx + _box.HV * aux &&
                   Abs(tx * _box.UZ - tz * _box.UX) < ax * auz + az * aux + _box.HV * awy + _box.HW * avy &&
                   Abs(tx * _box.VZ - tz * _box.VX) < ax * avz + az * avx + _box.HU * awy + _box.HW * auy &&
                   Abs(tx * _wz - tz * _wx) < ax * awz + az * awx + _box.HU * avy + _box.HV * auy &&
                   Abs(ty * _box.UX - tx * _box.UY) < ax * auy + ay * aux + _box.HV * awz + _box.HW * avz &&
                   Abs(ty * _box.VX - tx * _box.VY) < ax * avy + ay * avx + _box.HU * awz + _box.HW * auz &&
                   Abs(ty * _wx - tx * _wy) < ax * awy + ay * awx + _box.HU * avz + _box.HV * auz &&
                   MayOverlap(item.ToBox3());
        }

        /// <summary><see cref="Capsule.Overlaps(in Aabb)"/> in the frame of the box.</summary>
        public bool Overlaps(in Capsule item)
        {
            ToLocal(item.AX, item.AY, item.AZ, out double ax, out double ay, out double az);
            ToLocal(item.BX, item.BY, item.BZ, out double bx, out double by, out double bz);
            return new Capsule(ax, ay, az, bx, by, bz, item.R).Overlaps(_local) && MayOverlap(new CapsuleOps().Bounds(item));
        }

        /// <summary><see cref="Triangle.Overlaps(in Aabb)"/> in the frame of the box.</summary>
        public bool Overlaps(in Triangle item)
        {
            if (!item.IsValid) return false;
            ToLocal(item.AX, item.AY, item.AZ, out double ax, out double ay, out double az);
            ToLocal(item.BX, item.BY, item.BZ, out double bx, out double by, out double bz);
            ToLocal(item.CX, item.CY, item.CZ, out double cx, out double cy, out double cz);
            return new Triangle(ax, ay, az, bx, by, bz, cx, cy, cz).Overlaps(_local) && MayOverlap(new TriangleOps().Bounds(item));
        }

        /// <summary>The test of the primitive the shape holds; false for an empty shape.</summary>
        public bool Overlaps(in Shape item)
        {
            switch (item.Type)
            {
                case ShapeType.Sphere: return Overlaps(item.Sphere);
                case ShapeType.Aabb: return Overlaps(item.Aabb);
                case ShapeType.Capsule: return Overlaps(item.Capsule);
                case ShapeType.Triangle: return Overlaps(item.Triangle);
                default: return false;
            }
        }

        /// <summary>The point in the frame of the box: its center is the origin and U, V and W are the axes.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private readonly void ToLocal(double px, double py, double pz, out double x, out double y, out double z) =>
            _box.ToLocal(_wx, _wy, _wz, px, py, pz, out x, out y, out z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Abs(double v) => v < 0 ? -v : v;
    }
}
