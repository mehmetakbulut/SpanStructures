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
        /// <summary>Widens the edge-edge axes, so that rounding in a nearly parallel pair of edges cannot separate two boxes.</summary>
        private const double Eps = 1e-12;

        private double _cx, _cy, _cz;
        private double _ux, _uy, _uz, _vx, _vy, _vz, _wx, _wy, _wz;
        private double _hu, _hv, _hw;
        /// <summary>1 once the box is set, so that <c>default</c>, which has no axes, reports nothing.</summary>
        private double _set;
        /// <summary>The box in its own frame, and its bounds in the world.</summary>
        private Aabb _local, _bounds;
        /// <summary>The six faces, for the node test.</summary>
        private HalfSpace _u0, _u1, _v0, _v1, _w0, _w1;

        /// <summary>
        /// The box around the center (cx, cy, cz) with half extents <paramref name="halfU"/>, <paramref name="halfV"/>
        /// and <paramref name="halfW"/> along its axes U, V and W. U is the direction (ux, uy, uz), V is (vx, vy, vz)
        /// made perpendicular to U, and W is U x V. The directions need no particular length.
        /// </summary>
        public ObbVolume(double cx, double cy, double cz, double ux, double uy, double uz, double vx, double vy, double vz,
                         double halfU, double halfV, double halfW)
        {
            double l = System.Math.Sqrt(ux * ux + uy * uy + uz * uz);
            ux /= l; uy /= l; uz /= l;
            double d = vx * ux + vy * uy + vz * uz;
            vx -= d * ux; vy -= d * uy; vz -= d * uz;
            l = System.Math.Sqrt(vx * vx + vy * vy + vz * vz);
            vx /= l; vy /= l; vz /= l;
            this = default;
            Set(cx, cy, cz, ux, uy, uz, vx, vy, vz, uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx, halfU, halfV, halfW);
        }

        /// <summary>
        /// The box around the center (cx, cy, cz) with half extents (halfX, halfY, halfZ), turned about its center by
        /// the quaternion (qx, qy, qz, qw), which needs no particular length.
        /// </summary>
        public static ObbVolume FromRotation(double cx, double cy, double cz, double qx, double qy, double qz, double qw,
                                             double halfX, double halfY, double halfZ)
        {
            double l = System.Math.Sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
            double x = qx / l, y = qy / l, z = qz / l, w = qw / l;
            var obb = default(ObbVolume);
            obb.Set(cx, cy, cz,
                    1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y),
                    2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x),
                    2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y),
                    halfX, halfY, halfZ);
            return obb;
        }

        /// <summary>The same box as <paramref name="box"/>, with the axes of the world.</summary>
        public static ObbVolume FromAabb(in Aabb box)
        {
            var obb = default(ObbVolume);
            obb.Set(0.5 * box.MinX + 0.5 * box.MaxX, 0.5 * box.MinY + 0.5 * box.MaxY, 0.5 * box.MinZ + 0.5 * box.MaxZ, 1, 0, 0, 0, 1, 0, 0, 0, 1,
                    0.5 * (box.MaxX - box.MinX), 0.5 * (box.MaxY - box.MinY), 0.5 * (box.MaxZ - box.MinZ));
            return obb;
        }

        /// <summary>The bounds of the box in the world. Invalid if the volume is.</summary>
        public readonly Aabb Bounds => _bounds;

        private void Set(double cx, double cy, double cz, double ux, double uy, double uz, double vx, double vy, double vz,
                         double wx, double wy, double wz, double hu, double hv, double hw)
        {
            _cx = cx; _cy = cy; _cz = cz;
            _ux = ux; _uy = uy; _uz = uz; _vx = vx; _vy = vy; _vz = vz; _wx = wx; _wy = wy; _wz = wz;
            _hu = hu; _hv = hv; _hw = hw;
            _set = 1;
            _local = new Aabb(-hu, -hv, -hw, hu, hv, hw);
            double ex = hu * Abs(ux) + hv * Abs(vx) + hw * Abs(wx);
            double ey = hu * Abs(uy) + hv * Abs(vy) + hw * Abs(wy);
            double ez = hu * Abs(uz) + hv * Abs(vz) + hw * Abs(wz);
            _bounds = new Aabb(cx - ex, cy - ey, cz - ez, cx + ex, cy + ey, cz + ez);
            double cu = cx * ux + cy * uy + cz * uz, cv = cx * vx + cy * vy + cz * vz, cw = cx * wx + cy * wy + cz * wz;
            _u0 = new HalfSpace(ux, uy, uz, hu - cu);
            _u1 = new HalfSpace(-ux, -uy, -uz, hu + cu);
            _v0 = new HalfSpace(vx, vy, vz, hv - cv);
            _v1 = new HalfSpace(-vx, -vy, -vz, hv + cv);
            _w0 = new HalfSpace(wx, wy, wz, hw - cw);
            _w1 = new HalfSpace(-wx, -wy, -wz, hw + cw);
        }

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
            double tx = _cx - (0.5 * item.MinX + 0.5 * item.MaxX), ty = _cy - (0.5 * item.MinY + 0.5 * item.MaxY), tz = _cz - (0.5 * item.MinZ + 0.5 * item.MaxZ);
            // the axes of the box
            if (!(Abs(tx * _ux + ty * _uy + tz * _uz) < ax * Abs(_ux) + ay * Abs(_uy) + az * Abs(_uz) + _hu)) return false;
            if (!(Abs(tx * _vx + ty * _vy + tz * _vz) < ax * Abs(_vx) + ay * Abs(_vy) + az * Abs(_vz) + _hv)) return false;
            if (!(Abs(tx * _wx + ty * _wy + tz * _wz) < ax * Abs(_wx) + ay * Abs(_wy) + az * Abs(_wz) + _hw)) return false;
            // an axis of the world crossed with an axis of the box
            double aux = Abs(_ux) + Eps, auy = Abs(_uy) + Eps, auz = Abs(_uz) + Eps;
            double avx = Abs(_vx) + Eps, avy = Abs(_vy) + Eps, avz = Abs(_vz) + Eps;
            double awx = Abs(_wx) + Eps, awy = Abs(_wy) + Eps, awz = Abs(_wz) + Eps;
            return Abs(tz * _uy - ty * _uz) < ay * auz + az * auy + _hv * awx + _hw * avx &&
                   Abs(tz * _vy - ty * _vz) < ay * avz + az * avy + _hu * awx + _hw * aux &&
                   Abs(tz * _wy - ty * _wz) < ay * awz + az * awy + _hu * avx + _hv * aux &&
                   Abs(tx * _uz - tz * _ux) < ax * auz + az * aux + _hv * awy + _hw * avy &&
                   Abs(tx * _vz - tz * _vx) < ax * avz + az * avx + _hu * awy + _hw * auy &&
                   Abs(tx * _wz - tz * _wx) < ax * awz + az * awx + _hu * avy + _hv * auy &&
                   Abs(ty * _ux - tx * _uy) < ax * auy + ay * aux + _hv * awz + _hw * avz &&
                   Abs(ty * _vx - tx * _vy) < ax * avy + ay * avx + _hu * awz + _hw * auz &&
                   Abs(ty * _wx - tx * _wy) < ax * awy + ay * awx + _hu * avz + _hv * auz &&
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
        private readonly void ToLocal(double px, double py, double pz, out double x, out double y, out double z)
        {
            double dx = px - _cx, dy = py - _cy, dz = pz - _cz;
            x = dx * _ux + dy * _uy + dz * _uz;
            y = dx * _vx + dy * _vy + dz * _vz;
            z = dx * _wx + dy * _wy + dz * _wz;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Abs(double v) => v < 0 ? -v : v;
    }
}
