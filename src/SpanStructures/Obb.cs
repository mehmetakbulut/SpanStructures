using System.Runtime.CompilerServices;
#if NET7_0_OR_GREATER
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
#endif

namespace SpanStructures
{
    /// <summary>
    /// Oriented box primitive (96 bytes): a center, two axes U and V, and half extents along U, V and W = U x V. Same
    /// rules as <see cref="Aabb"/>: its predicates are open, and a flat box (a half extent of 0) has no interior, so it
    /// contains no point, but rays hit it and it overlaps query spheres and boxes that it penetrates. A box with a
    /// negative half extent, an axis of length 0 or a field that is not finite is invalid and matches nothing, and so
    /// is <c>default</c>.
    /// <para>
    /// U and V must have length 1 and be perpendicular. The constructor, <see cref="FromRotation"/> and
    /// <see cref="SetRotation"/> make them so; axes written to the fields are used as they are.
    /// </para>
    /// </summary>
    public struct Obb
    {
        /// <summary>Widens the edge-edge axes, so that rounding in a nearly parallel pair of edges cannot separate two boxes.</summary>
        internal const double Eps = 1e-12;

        /// <summary>Center.</summary>
        public double X, Y, Z;
        /// <summary>Axis U, of length 1.</summary>
        public double UX, UY, UZ;
        /// <summary>Axis V, of length 1 and perpendicular to U.</summary>
        public double VX, VY, VZ;
        /// <summary>Half extents along U, V and W = U x V.</summary>
        public double HU, HV, HW;

        /// <summary>
        /// The box around the center (cx, cy, cz) with half extents <paramref name="halfU"/>, <paramref name="halfV"/>
        /// and <paramref name="halfW"/> along its axes U, V and W. U is the direction (ux, uy, uz), V is (vx, vy, vz)
        /// made perpendicular to U, and W is U x V. The directions need no particular length. Invalid if one is zero or
        /// the two are parallel.
        /// </summary>
        public Obb(double cx, double cy, double cz, double ux, double uy, double uz, double vx, double vy, double vz,
                   double halfU, double halfV, double halfW)
        {
            double l = System.Math.Sqrt(ux * ux + uy * uy + uz * uz);
            ux /= l; uy /= l; uz /= l;
            double d = vx * ux + vy * uy + vz * uz;
            vx -= d * ux; vy -= d * uy; vz -= d * uz;
            l = System.Math.Sqrt(vx * vx + vy * vy + vz * vz);
            X = cx; Y = cy; Z = cz;
            UX = ux; UY = uy; UZ = uz;
            VX = vx / l; VY = vy / l; VZ = vz / l;
            HU = halfU; HV = halfV; HW = halfW;
        }

        /// <summary>
        /// The box around the center (cx, cy, cz) with half extents (halfX, halfY, halfZ), turned about its center by
        /// the quaternion (qx, qy, qz, qw), which needs no particular length. Invalid if the quaternion is zero or not
        /// finite.
        /// </summary>
        public static Obb FromRotation(double cx, double cy, double cz, double qx, double qy, double qz, double qw,
                                       double halfX, double halfY, double halfZ)
        {
            var box = default(Obb);
            box.X = cx; box.Y = cy; box.Z = cz;
            box.HU = halfX; box.HV = halfY; box.HW = halfZ;
            box.SetRotation(qx, qy, qz, qw);
            return box;
        }

        /// <summary>The same box as <paramref name="box"/>, with the axes of the world. Invalid if a bound is not finite.</summary>
        public static Obb FromAabb(in Aabb box)
        {
            Obb b;
            b.X = 0.5 * box.MinX + 0.5 * box.MaxX; b.Y = 0.5 * box.MinY + 0.5 * box.MaxY; b.Z = 0.5 * box.MinZ + 0.5 * box.MaxZ;
            b.UX = 1; b.UY = 0; b.UZ = 0; b.VX = 0; b.VY = 1; b.VZ = 0;
            b.HU = 0.5 * (box.MaxX - box.MinX); b.HV = 0.5 * (box.MaxY - box.MinY); b.HW = 0.5 * (box.MaxZ - box.MinZ);
            return b;
        }

        /// <summary>
        /// Replaces the axes: U, V and W become the X, Y and Z axes of the world turned by the quaternion
        /// (qx, qy, qz, qw), which needs no particular length. The center and the half extents stay. A quaternion that
        /// is zero or not finite makes the box invalid.
        /// </summary>
        public void SetRotation(double qx, double qy, double qz, double qw)
        {
            double n = qx * qx + qy * qy + qz * qz + qw * qw;
            // an n of infinity would give s = 0, which is no rotation instead of an invalid box
            double s = n > 0 && n < double.PositiveInfinity ? 2 / n : double.NaN;
            UX = 1 - s * (qy * qy + qz * qz); UY = s * (qx * qy + qw * qz); UZ = s * (qx * qz - qw * qy);
            VX = s * (qx * qy - qw * qz); VY = 1 - s * (qx * qx + qz * qz); VZ = s * (qy * qz + qw * qx);
        }

        /// <summary>No half extent is negative, no axis has length 0, and every field is finite. That U and V are perpendicular is not checked.</summary>
        public readonly bool IsValid
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                double sum = X + Y + Z + HU + HV + HW;
                return HU >= 0 && HV >= 0 && HW >= 0 && sum - sum == 0 && HasAxes;
            }
        }

        /// <summary>Neither U nor V has length 0 or a field that is not finite.</summary>
        internal readonly bool HasAxes
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                double u = UX * UX + UY * UY + UZ * UZ, v = VX * VX + VY * VY + VZ * VZ;
                return u > 0 && u < double.PositiveInfinity && v > 0 && v < double.PositiveInfinity;
            }
        }

        /// <summary>
        /// Signed distance from the point to the surface: Euclidean outside, minus the distance to the nearest face
        /// inside. +inf for an invalid box, NaN for a NaN point.
        /// </summary>
        public readonly double Distance(double x, double y, double z)
        {
            if (!IsValid) return double.PositiveInfinity;
            AxisW(out double wx, out double wy, out double wz);
            ToLocal(wx, wy, wz, x, y, z, out double u, out double v, out double w);
            return Local.Distance(u, v, w);
        }

        /// <summary>Signed distance &lt; r.</summary>
        public readonly bool OverlapsSphere(double x, double y, double z, double r)
        {
            if (!IsValid) return false;
            AxisW(out double wx, out double wy, out double wz);
            ToLocal(wx, wy, wz, x, y, z, out double u, out double v, out double w);
            return Local.OverlapsSphere(u, v, w, r);
        }

        /// <summary>
        /// Strictly inside on every axis. Also requires the point to be in the bounds, which only matters for a point on
        /// the surface to within rounding; it keeps point queries independent of the tree.
        /// </summary>
        public readonly bool ContainsPoint(double x, double y, double z)
        {
            if (!IsValid) return false;
            AxisW(out double wx, out double wy, out double wz);
            ToLocal(wx, wy, wz, x, y, z, out double u, out double v, out double w);
            return Local.ContainsPoint(u, v, w) && WorldBounds(wx, wy, wz).ContainsPoint(x, y, z);
        }

        /// <summary>
        /// Entry distance along the ray, 0 if the origin is on or inside the box, +inf on a miss. A hit also has to hit
        /// the bounds and is never before the entry into them. That only matters for a ray that grazes the surface to
        /// within rounding; it keeps ray casts independent of the tree.
        /// </summary>
        public readonly double Ray(in RayQuery q)
        {
            if (!IsValid) return double.PositiveInfinity;
            AxisW(out double wx, out double wy, out double wz);
            ToLocal(wx, wy, wz, q.OX, q.OY, q.OZ, out double ou, out double ov, out double ow);
            var local = new RayQuery(ou, ov, ow, q.DX * UX + q.DY * UY + q.DZ * UZ, q.DX * VX + q.DY * VY + q.DZ * VZ,
                                     q.DX * wx + q.DY * wy + q.DZ * wz);
            double t = Local.Ray(local);
            if (!(t < double.PositiveInfinity)) return double.PositiveInfinity;
            double enter = WorldBounds(wx, wy, wz).RayEnter(q.OX, q.OY, q.OZ, q.IX, q.IY, q.IZ, double.PositiveInfinity);
            return enter > t ? enter : t;
        }

        /// <summary>
        /// The two boxes enter each other: no axis of the separating axis test has them apart or touching. Symmetric:
        /// the operands are put in a canonical order first. False if the bounds of the two do not meet, so pair queries
        /// cannot lose a pair to rounding.
        /// </summary>
        public readonly bool Overlaps(in Obb o)
        {
            // rejects most pairs of a pair query; without vectors, EnterEachOther does the same as its first step
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported && !Box3Avx.BoundsMeet(this, o)) return false;
            if (AdvSimd.Arm64.IsSupported && !Box3Neon.BoundsMeet(this, o)) return false;
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported && !Box3Burst.BoundsMeet(this, o)) return false;
#endif
            return IsValid && o.IsValid && EnterEachOther(this, o);
        }

        /// <summary>
        /// Overlap with an axis-aligned box: the two enter each other, as in
        /// <see cref="Overlaps(in Obb)"/>. <paramref name="box"/> can have infinite bounds.
        /// </summary>
        public readonly bool Overlaps(in Aabb box)
        {
            if (!IsValid) return false;
            AxisW(out double wx, out double wy, out double wz);
            Box3 b = WorldBounds(wx, wy, wz);
            return Enters(wx, wy, wz, new Aabb(b.MinX, b.MinY, b.MinZ, b.MaxX, b.MaxY, b.MaxZ), box) && ReachMeets(box.ToBox3());
        }

        /// <summary>
        /// Overlap with a capsule: <see cref="Capsule.Overlaps(in Aabb)"/> in the frame of this box. False if the bounds
        /// of the two do not meet, so pair queries cannot lose a pair to rounding.
        /// </summary>
        public readonly bool Overlaps(in Capsule capsule)
        {
            if (!IsValid) return false;
            Box3 other = new CapsuleOps().Bounds(capsule);
            if (!ReachMeets(other)) return false;
            AxisW(out double wx, out double wy, out double wz);
            Box3 bounds = WorldBounds(wx, wy, wz);
            return Meet(bounds, other) && new CapsuleOps().MayOverlap(capsule, bounds) && ToLocal(wx, wy, wz, capsule).Overlaps(Local);
        }

        /// <summary>
        /// Overlap with a triangle: <see cref="Triangle.Overlaps(in Aabb)"/> in the frame of this box, so no triangle
        /// overlaps a flat box. False if the bounds of the two do not meet, so pair queries cannot lose a pair to rounding.
        /// </summary>
        public readonly bool Overlaps(in Triangle triangle)
        {
            if (!IsValid) return false;
            Box3 other = new TriangleOps().Bounds(triangle);
            if (!ReachMeets(other)) return false;
            AxisW(out double wx, out double wy, out double wz);
            Box3 bounds = WorldBounds(wx, wy, wz);
            // BoundsMeet is false for an invalid triangle
            return Meet(bounds, other) && triangle.BoundsMeet(bounds) && ToLocal(wx, wy, wz, triangle).Overlaps(Local);
        }

        /// <summary>The separating axis test for two boxes that are valid, in an order that does not depend on the arguments.</summary>
        internal static bool EnterEachOther(in Obb a, in Obb b) => Precedes(b, a) ? Enter(b, a) : Enter(a, b);

        /// <summary>
        /// The separating axis test with an axis-aligned box. (wx, wy, wz) is <see cref="AxisW"/> and
        /// <paramref name="bounds"/> is <see cref="WorldBounds"/>. False if either box is invalid.
        /// </summary>
        internal readonly bool Enters(double wx, double wy, double wz, in Aabb bounds, in Aabb box)
        {
            // the axes of the world
            if (!box.Overlaps(bounds)) return false;
            double sum = box.MinX + box.MinY + box.MinZ + box.MaxX + box.MaxY + box.MaxZ;
            if (sum - sum == 0) return EntersFinite(wx, wy, wz, box);
            // only the part of the box inside the bounds of this one can enter it, so any bound past them can replace an
            // infinite one. One on them cannot: where this box is flat, both would be flat and only touch.
            return EntersFinite(wx, wy, wz, new Aabb(
                Below(box.MinX, box.MaxX, bounds.MinX, bounds.MaxX), Below(box.MinY, box.MaxY, bounds.MinY, bounds.MaxY),
                Below(box.MinZ, box.MaxZ, bounds.MinZ, bounds.MaxZ),
                -Below(-box.MaxX, -box.MinX, -bounds.MaxX, -bounds.MinX), -Below(-box.MaxY, -box.MinY, -bounds.MaxY, -bounds.MinY),
                -Below(-box.MaxZ, -box.MinZ, -bounds.MaxZ, -bounds.MinZ)));
        }

        /// <summary>
        /// min, or a finite value below lo if min is -inf. It is lower by the extent of [lo, hi] and the magnitudes of lo
        /// and max, so that rounding cannot put it back on lo.
        /// </summary>
        private static double Below(double min, double max, double lo, double hi) =>
            min > double.NegativeInfinity ? min : lo - (hi - lo) - Abs(lo) - (max < double.PositiveInfinity ? Abs(max) : 0) - 1e-300;

        private readonly bool EntersFinite(double wx, double wy, double wz, in Aabb item)
        {
            double ax = 0.5 * (item.MaxX - item.MinX), ay = 0.5 * (item.MaxY - item.MinY), az = 0.5 * (item.MaxZ - item.MinZ);
            double tx = X - (0.5 * item.MinX + 0.5 * item.MaxX), ty = Y - (0.5 * item.MinY + 0.5 * item.MaxY), tz = Z - (0.5 * item.MinZ + 0.5 * item.MaxZ);
            // the axes of the box
            if (!(Abs(tx * UX + ty * UY + tz * UZ) < ax * Abs(UX) + ay * Abs(UY) + az * Abs(UZ) + HU)) return false;
            if (!(Abs(tx * VX + ty * VY + tz * VZ) < ax * Abs(VX) + ay * Abs(VY) + az * Abs(VZ) + HV)) return false;
            if (!(Abs(tx * wx + ty * wy + tz * wz) < ax * Abs(wx) + ay * Abs(wy) + az * Abs(wz) + HW)) return false;
            // an axis of the world crossed with an axis of the box
            double aux = Abs(UX) + Eps, auy = Abs(UY) + Eps, auz = Abs(UZ) + Eps;
            double avx = Abs(VX) + Eps, avy = Abs(VY) + Eps, avz = Abs(VZ) + Eps;
            double awx = Abs(wx) + Eps, awy = Abs(wy) + Eps, awz = Abs(wz) + Eps;
            return Abs(tz * UY - ty * UZ) < ay * auz + az * auy + HV * awx + HW * avx &&
                   Abs(tz * VY - ty * VZ) < ay * avz + az * avy + HU * awx + HW * aux &&
                   Abs(tz * wy - ty * wz) < ay * awz + az * awy + HU * avx + HV * aux &&
                   Abs(tx * UZ - tz * UX) < ax * auz + az * aux + HV * awy + HW * avy &&
                   Abs(tx * VZ - tz * VX) < ax * avz + az * avx + HU * awy + HW * auy &&
                   Abs(tx * wz - tz * wx) < ax * awz + az * awx + HU * avy + HV * auy &&
                   Abs(ty * UX - tx * UY) < ax * auy + ay * aux + HV * awz + HW * avz &&
                   Abs(ty * VX - tx * VY) < ax * avy + ay * avx + HU * awz + HW * auz &&
                   Abs(ty * wx - tx * wy) < ax * awy + ay * awx + HU * avz + HV * auz;
        }

        /// <summary>The separating axis test for two valid boxes (Ericson, Real-Time Collision Detection 4.4.1), in the frame of a.</summary>
        private static bool Enter(in Obb a, in Obb b)
        {
            a.AxisW(out double awx, out double awy, out double awz);
            b.AxisW(out double bwx, out double bwy, out double bwz);
            Box3 ba = a.WorldBounds(awx, awy, awz), bb = b.WorldBounds(bwx, bwy, bwz);
            if (!Meet(ba, bb)) return false;
            a.ToLocal(awx, awy, awz, b.X, b.Y, b.Z, out double tu, out double tv, out double tw);

            // the axes of a; rij is axis i of a dotted with axis j of b
            double ruu = a.UX * b.UX + a.UY * b.UY + a.UZ * b.UZ, ruv = a.UX * b.VX + a.UY * b.VY + a.UZ * b.VZ, ruw = a.UX * bwx + a.UY * bwy + a.UZ * bwz;
            double uu = Abs(ruu), uv = Abs(ruv), uw = Abs(ruw);
            if (!(Abs(tu) < a.HU + b.HU * uu + b.HV * uv + b.HW * uw)) return false;
            double rvu = a.VX * b.UX + a.VY * b.UY + a.VZ * b.UZ, rvv = a.VX * b.VX + a.VY * b.VY + a.VZ * b.VZ, rvw = a.VX * bwx + a.VY * bwy + a.VZ * bwz;
            double vu = Abs(rvu), vv = Abs(rvv), vw = Abs(rvw);
            if (!(Abs(tv) < a.HV + b.HU * vu + b.HV * vv + b.HW * vw)) return false;
            double rwu = awx * b.UX + awy * b.UY + awz * b.UZ, rwv = awx * b.VX + awy * b.VY + awz * b.VZ, rww = awx * bwx + awy * bwy + awz * bwz;
            double wu = Abs(rwu), wv = Abs(rwv), ww = Abs(rww);
            if (!(Abs(tw) < a.HW + b.HU * wu + b.HV * wv + b.HW * ww)) return false;

            // the axes of b
            if (!(Abs(tu * ruu + tv * rvu + tw * rwu) < b.HU + a.HU * uu + a.HV * vu + a.HW * wu)) return false;
            if (!(Abs(tu * ruv + tv * rvv + tw * rwv) < b.HV + a.HU * uv + a.HV * vv + a.HW * wv)) return false;
            if (!(Abs(tu * ruw + tv * rvw + tw * rww) < b.HW + a.HU * uw + a.HV * vw + a.HW * ww)) return false;

            // an axis of a crossed with an axis of b
            uu += Eps; uv += Eps; uw += Eps; vu += Eps; vv += Eps; vw += Eps; wu += Eps; wv += Eps; ww += Eps;
            return Abs(tw * rvu - tv * rwu) < a.HV * wu + a.HW * vu + b.HV * uw + b.HW * uv &&
                   Abs(tw * rvv - tv * rwv) < a.HV * wv + a.HW * vv + b.HU * uw + b.HW * uu &&
                   Abs(tw * rvw - tv * rww) < a.HV * ww + a.HW * vw + b.HU * uv + b.HV * uu &&
                   Abs(tu * rwu - tw * ruu) < a.HU * wu + a.HW * uu + b.HV * vw + b.HW * vv &&
                   Abs(tu * rwv - tw * ruv) < a.HU * wv + a.HW * uv + b.HU * vw + b.HW * vu &&
                   Abs(tu * rww - tw * ruw) < a.HU * ww + a.HW * uw + b.HU * vv + b.HV * vu &&
                   Abs(tv * ruu - tu * rvu) < a.HU * vu + a.HV * uu + b.HV * ww + b.HW * wv &&
                   Abs(tv * ruv - tu * rvv) < a.HU * vv + a.HV * uv + b.HU * ww + b.HW * wu &&
                   Abs(tv * ruw - tu * rvw) < a.HU * vw + a.HV * uw + b.HU * wv + b.HV * wu &&
                   // the other half of the node test, in both directions
                   a.ReachMeets(bb) && b.ReachMeets(ba);
        }

        /// <summary>
        /// The bounds meet the box; touching counts. For use as a node test: an invalid box can pass.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal readonly bool BoundsMeet(in Box3 box)
        {
            // the cheap test first, which rejects most nodes without the bounds
            if (!ReachMeets(box)) return false;
            AxisW(out double wx, out double wy, out double wz);
            return Meet(WorldBounds(wx, wy, wz), box);
        }

        /// <summary>The cube around the center that holds the box in every orientation meets <paramref name="box"/>.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private readonly bool ReachMeets(in Box3 box)
        {
            double h = HU + HV + HW;
            return X - h <= box.MaxX && box.MinX <= X + h && Y - h <= box.MaxY && box.MinY <= Y + h && Z - h <= box.MaxZ && box.MinZ <= Z + h;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Meet(in Box3 a, in Box3 b) =>
            a.MinX <= b.MaxX && b.MinX <= a.MaxX && a.MinY <= b.MaxY && b.MinY <= a.MaxY && a.MinZ <= b.MaxZ && b.MinZ <= a.MaxZ;

        /// <summary>The box in its own frame: its center is the origin and U, V and W are the axes.</summary>
        internal readonly Aabb Local
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => new Aabb(-HU, -HV, -HW, HU, HV, HW);
        }

        /// <summary>W = U x V.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal readonly void AxisW(out double wx, out double wy, out double wz)
        {
            wx = UY * VZ - UZ * VY;
            wy = UZ * VX - UX * VZ;
            wz = UX * VY - UY * VX;
        }

        /// <summary>The point in the frame of <see cref="Local"/>. (wx, wy, wz) is <see cref="AxisW"/>.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal readonly void ToLocal(double wx, double wy, double wz, double px, double py, double pz, out double u, out double v, out double w)
        {
            double dx = px - X, dy = py - Y, dz = pz - Z;
            u = dx * UX + dy * UY + dz * UZ;
            v = dx * VX + dy * VY + dz * VZ;
            w = dx * wx + dy * wy + dz * wz;
        }

        /// <summary>The capsule in the frame of <see cref="Local"/>. (wx, wy, wz) is <see cref="AxisW"/>.</summary>
        internal readonly Capsule ToLocal(double wx, double wy, double wz, in Capsule c)
        {
            ToLocal(wx, wy, wz, c.AX, c.AY, c.AZ, out double ax, out double ay, out double az);
            ToLocal(wx, wy, wz, c.BX, c.BY, c.BZ, out double bx, out double by, out double bz);
            return new Capsule(ax, ay, az, bx, by, bz, c.R);
        }

        /// <summary>The triangle in the frame of <see cref="Local"/>. (wx, wy, wz) is <see cref="AxisW"/>.</summary>
        internal readonly Triangle ToLocal(double wx, double wy, double wz, in Triangle t)
        {
            ToLocal(wx, wy, wz, t.AX, t.AY, t.AZ, out double ax, out double ay, out double az);
            ToLocal(wx, wy, wz, t.BX, t.BY, t.BZ, out double bx, out double by, out double bz);
            ToLocal(wx, wy, wz, t.CX, t.CY, t.CZ, out double cx, out double cy, out double cz);
            return new Triangle(ax, ay, az, bx, by, bz, cx, cy, cz);
        }

        /// <summary>The bounds in the world, also of an invalid box. (wx, wy, wz) is <see cref="AxisW"/>.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal readonly Box3 WorldBounds(double wx, double wy, double wz)
        {
            double ex = HU * Abs(UX) + HV * Abs(VX) + HW * Abs(wx);
            double ey = HU * Abs(UY) + HV * Abs(VY) + HW * Abs(wy);
            double ez = HU * Abs(UZ) + HV * Abs(VZ) + HW * Abs(wz);
            Box3 b;
            b.MinX = X - ex; b.MinY = Y - ey; b.MinZ = Z - ez;
            b.MaxX = X + ex; b.MaxY = Y + ey; b.MaxZ = Z + ez;
            return b;
        }

        /// <summary>Lexicographic order on the fields; used to make the pair test independent of argument order.</summary>
        private static bool Precedes(in Obb a, in Obb b)
        {
            if (a.X != b.X) return a.X < b.X;
            if (a.Y != b.Y) return a.Y < b.Y;
            if (a.Z != b.Z) return a.Z < b.Z;
            if (a.UX != b.UX) return a.UX < b.UX;
            if (a.UY != b.UY) return a.UY < b.UY;
            if (a.UZ != b.UZ) return a.UZ < b.UZ;
            if (a.VX != b.VX) return a.VX < b.VX;
            if (a.VY != b.VY) return a.VY < b.VY;
            if (a.VZ != b.VZ) return a.VZ < b.VZ;
            if (a.HU != b.HU) return a.HU < b.HU;
            if (a.HV != b.HV) return a.HV < b.HV;
            return a.HW < b.HW;
        }

        // the signs are random, so a branch would mispredict; Math.Abs compiles to a mask
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Abs(double v) => System.Math.Abs(v);
    }

    /// <summary>
    /// Ops for <see cref="Obb"/>. Bounds are those of the turned box; the DynamicTree margin is
    /// marginAbsolute + marginRelative * (the largest half extent), which does not change as the box turns. An invalid
    /// box gets <see cref="Box3.Empty"/> as bounds and fat bounds, which unions ignore, so it cannot hide other proxies
    /// in a DynamicTree.
    /// </summary>
    public struct ObbOps : IPrimitiveOps<Obb>
    {
        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Grow(in Obb p, ref Box3 box)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) { Box3Avx.Grow(p, ref box); return; }
            if (AdvSimd.Arm64.IsSupported) { Box3Neon.Grow(p, ref box); return; }
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) { Box3Burst.Grow(p, ref box); return; }
#endif
            box.Encapsulate(Bounds(p));
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Box3 Bounds(in Obb p)
        {
            if (!p.IsValid) return Box3.Empty;
            p.AxisW(out double wx, out double wy, out double wz);
            return p.WorldBounds(wx, wy, wz);
        }

        /// <summary>The center of the box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Centroid(in Obb p, out double x, out double y, out double z) { x = p.X; y = p.Y; z = p.Z; }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Center(in Obb p, int axis) => axis == 0 ? p.X : axis == 1 ? p.Y : p.Z;

        /// <summary>The bounds grown by marginAbsolute plus marginRelative times the largest half extent.</summary>
        public Box3 FatBounds(in Obb p, double marginAbsolute, double marginRelative)
        {
            if (!p.IsValid) return Box3.Empty;
            double m = marginAbsolute;
            if (marginRelative != 0) m += marginRelative * (p.HU > p.HV ? (p.HU > p.HW ? p.HU : p.HW) : (p.HV > p.HW ? p.HV : p.HW));
            return Box3.Fatten(Bounds(p), m);
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool OverlapsSphere(in Obb p, double x, double y, double z, double r) => p.OverlapsSphere(x, y, z, r);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool ContainsPoint(in Obb p, double x, double y, double z) => p.ContainsPoint(x, y, z);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Ray(in Obb p, in RayQuery ray) => p.Ray(ray);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Distance(in Obb p, double x, double y, double z) => p.Distance(x, y, z);

        /// <summary>Closed overlap of the bounds of the box with the node box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Obb p, in Box3 box)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) return Box3Avx.MayOverlap(p, box);
            if (AdvSimd.Arm64.IsSupported) return Box3Neon.MayOverlap(p, box);
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) return Box3Burst.MayOverlap(p, box);
#endif
            return p.BoundsMeet(box);
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Overlaps(in Obb a, in Obb b) => a.Overlaps(b);
    }
}
