using System.Runtime.CompilerServices;
#if NET7_0_OR_GREATER
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
#endif
using System.Runtime.InteropServices;

namespace SpanStructures
{
    /// <summary>
    /// Capsule: the points within R of the segment AB. Padded to 64 bytes so its layout is two Unity.Mathematics
    /// double4s, (A, R) and (B, unused). Same conventions as <see cref="Sphere4"/>: R &lt;= 0 contains no point and a
    /// negative R shrinks every match by |R|. A capsule with A == B is the sphere (A, R).
    /// </summary>
    [StructLayout(LayoutKind.Sequential, Size = 64)]
    public struct Capsule
    {
        /// <summary>Segment ends A and B, and radius R.</summary>
        public double AX, AY, AZ, R, BX, BY, BZ;

        /// <summary>Capsule of radius <paramref name="r"/> around the segment from (ax, ay, az) to (bx, by, bz).</summary>
        public Capsule(double ax, double ay, double az, double bx, double by, double bz, double r)
        {
            AX = ax; AY = ay; AZ = az; BX = bx; BY = by; BZ = bz; R = r;
        }

        /// <summary>Squared distance from the point to the segment AB, NaN for NaN input.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double SegmentDistanceSq(double x, double y, double z)
        {
            double abx = BX - AX, aby = BY - AY, abz = BZ - AZ;
            double dd = abx * abx + aby * aby + abz * abz;
            double t = 0;
            if (dd > 0)
            {
                t = ((x - AX) * abx + (y - AY) * aby + (z - AZ) * abz) / dd;
                t = t < 0 ? 0 : (t > 1 ? 1 : t);
            }
            // A - p when t == 0, the sphere's (X - x)
            double dx = AX + t * abx - x, dy = AY + t * aby - y, dz = AZ + t * abz - z;
            return dx * dx + dy * dy + dz * dz;
        }

        /// <summary>Distance from the point to the surface, negative inside.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double Distance(double x, double y, double z) => System.Math.Sqrt(SegmentDistanceSq(x, y, z)) - R;

        /// <summary>Segment distance &lt; R + r (never true when R + r &lt;= 0).</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool OverlapsSphere(double x, double y, double z, double r)
        {
            double rr = R + r;
            return rr > 0 && SegmentDistanceSq(x, y, z) < rr * rr;
        }

        /// <summary>Segment distance &lt; R (never true when R &lt;= 0).</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool ContainsPoint(double x, double y, double z) => R > 0 && SegmentDistanceSq(x, y, z) < R * R;

        /// <summary>
        /// Entry distance along a normalized ray (0 if the origin is on or inside), +inf on a miss: the earliest of the
        /// two end spheres and the cylinder body. The body uses the cross-product form, which stays accurate for rays
        /// nearly parallel to the axis and is skipped when exactly parallel (the end spheres then decide).
        /// </summary>
        public readonly double Ray(in RayQuery q)
        {
            if (!(R > 0)) return double.PositiveInfinity;
            if (SegmentDistanceSq(q.OX, q.OY, q.OZ) <= R * R) return 0;
            double best = new Sphere4(AX, AY, AZ, R).Ray(q.OX, q.OY, q.OZ, q.DX, q.DY, q.DZ);
            double tb = new Sphere4(BX, BY, BZ, R).Ray(q.OX, q.OY, q.OZ, q.DX, q.DY, q.DZ);
            if (tb < best) best = tb;
            return BodyRay(q, best);
        }

        /// <summary>
        /// The cylinder between A and B without its end spheres: the entry distance if the ray hits it before
        /// <paramref name="best"/>, else <paramref name="best"/>. The origin must be outside the capsule.
        /// </summary>
        internal readonly double BodyRay(in RayQuery q, double best)
        {
            double abx = BX - AX, aby = BY - AY, abz = BZ - AZ;
            double dd = abx * abx + aby * aby + abz * abz;
            if (!(dd > 0)) return best;
            double mx = q.OX - AX, my = q.OY - AY, mz = q.OZ - AZ;
            // |(m + t d) x ab|^2 = R^2 |ab|^2, with u = m x ab and v = d x ab
            double ux = my * abz - mz * aby, uy = mz * abx - mx * abz, uz = mx * aby - my * abx;
            double vx = q.DY * abz - q.DZ * aby, vy = q.DZ * abx - q.DX * abz, vz = q.DX * aby - q.DY * abx;
            double a = vx * vx + vy * vy + vz * vz;
            if (!(a > 0)) return best;
            double b = ux * vx + uy * vy + uz * vz;
            double c = ux * ux + uy * uy + uz * uz - R * R * dd;
            double disc = b * b - a * c;
            if (!(disc >= 0)) return best;
            double sq = System.Math.Sqrt(disc);
            // smaller root without cancellation
            double t = b > 0 ? (-b - sq) / a : (sq - b > 0 ? c / (sq - b) : double.NaN);
            if (!(t >= 0) || !(t < best)) return best;
            double s = (mx + t * q.DX) * abx + (my + t * q.DY) * aby + (mz + t * q.DZ) * abz;
            return s >= 0 && s <= dd ? t : best;
        }

        /// <summary>
        /// Distance a sphere of radius <paramref name="r"/> travels along the normalized ray before it touches this
        /// capsule, 0 if it touches at the start, +inf if it never does: the ray against the capsule of radius R + r.
        /// With r = 0 this is <see cref="Ray"/>. +inf for a negative or NaN r.
        /// </summary>
        public readonly double SweepSphere(in RayQuery q, double r) =>
            r >= 0 ? new Capsule(AX, AY, AZ, BX, BY, BZ, R + r).Ray(q) : double.PositiveInfinity;

        /// <summary>Segment-to-segment distance &lt; R + o.R. Symmetric: the operands are put in a canonical order first.</summary>
        public readonly bool Overlaps(in Capsule o)
        {
            double rr = R + o.R;
            if (!(rr > 0)) return false;
            if (double.IsNaN(AX + AY + AZ + BX + BY + BZ + o.AX + o.AY + o.AZ + o.BX + o.BY + o.BZ)) return false;
            double d = Precedes(o, this) ? SegmentSegmentDistanceSq(o, this) : SegmentSegmentDistanceSq(this, o);
            return d < rr * rr;
        }

        /// <summary>
        /// Overlap with a box: the least signed distance from the segment AB to the box is below R. For R &gt; 0 the
        /// segment comes within R of the box, and one that touches or enters it always overlaps. For R &lt;= 0 the
        /// segment must go deeper than |R| into the box on every axis, so nothing overlaps a flat box. A capsule with
        /// A == B gives <c>box.OverlapsSphere(A, R)</c>, and a capsule overlaps whenever the sphere at either end
        /// does. False if the bounds of the two do not meet, so pair queries cannot lose a pair to rounding.
        /// </summary>
        public readonly bool Overlaps(in Aabb box)
        {
            if (!box.IsValid) return false;
            double dx = BX - AX, dy = BY - AY, dz = BZ - AZ;
            // an end with a NaN or an infinity matches nothing; the comparisons below would pick the other end instead
            double q = dx + dy + dz;
            if (!(q - q == 0)) return false;
            double r = R < 0 ? -R : R;
            if (!((AX < BX ? AX : BX) - r <= box.MaxX && box.MinX <= (AX > BX ? AX : BX) + r &&
                  (AY < BY ? AY : BY) - r <= box.MaxY && box.MinY <= (AY > BY ? AY : BY) + r &&
                  (AZ < BZ ? AZ : BZ) - r <= box.MaxZ && box.MinZ <= (AZ > BZ ? AZ : BZ) + r)) return false;
            if (box.OverlapsSphere(AX, AY, AZ, R) || box.OverlapsSphere(BX, BY, BZ, R)) return true;
            if (dx == 0 && dy == 0 && dz == 0) return false;
            return R > 0 ? BodyWithinR(box, dx, dy, dz) : BodyDeeperThanR(box, dx, dy, dz);
        }

        /// <summary>
        /// R &gt; 0, neither end sphere overlaps: is the box within R of an inner point of the segment? The squared
        /// distance f(t) from A + t * d to the box is convex and f' is piecewise linear, with kinks where the segment
        /// crosses a face plane. The kinks narrow [lo, hi] around the root of f'; f is then measured at lo, hi and the
        /// root of the linear piece between them.
        /// </summary>
        private readonly bool BodyWithinR(in Aabb box, double dx, double dy, double dz)
        {
            // f' >= 0 at A or <= 0 at B puts the minimum at an end, which the end spheres have tested
            if (!(Slope(box, dx, dy, dz, 0) < 0 && Slope(box, dx, dy, dz, 1) > 0)) return false;
            double lo = 0, hi = 1;
            if (dx != 0) { Narrow(box, dx, dy, dz, (box.MinX - AX) / dx, ref lo, ref hi); Narrow(box, dx, dy, dz, (box.MaxX - AX) / dx, ref lo, ref hi); }
            if (dy != 0) { Narrow(box, dx, dy, dz, (box.MinY - AY) / dy, ref lo, ref hi); Narrow(box, dx, dy, dz, (box.MaxY - AY) / dy, ref lo, ref hi); }
            if (dz != 0) { Narrow(box, dx, dy, dz, (box.MinZ - AZ) / dz, ref lo, ref hi); Narrow(box, dx, dy, dz, (box.MaxZ - AZ) / dz, ref lo, ref hi); }
            double best = BoxDistanceSq(box, dx, dy, dz, lo), f = BoxDistanceSq(box, dx, dy, dz, hi);
            if (f < best) best = f;
            double sl = Slope(box, dx, dy, dz, lo), sh = Slope(box, dx, dy, dz, hi);
            if (sh - sl > 0)
            {
                f = BoxDistanceSq(box, dx, dy, dz, lo + (hi - lo) * (-sl / (sh - sl)));
                if (f < best) best = f;
            }
            // 0 is a point in or on the box; R * R can underflow to 0
            return best == 0 || best < R * R;
        }

        /// <summary>Half of f'(t): the vector from the box to A + t * d, dotted with d.</summary>
        private readonly double Slope(in Aabb box, double dx, double dy, double dz, double t) =>
            Excess(AX + t * dx, box.MinX, box.MaxX) * dx + Excess(AY + t * dy, box.MinY, box.MaxY) * dy +
            Excess(AZ + t * dz, box.MinZ, box.MaxZ) * dz;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Excess(double p, double min, double max) => p > max ? p - max : (p < min ? p - min : 0);

        private readonly void Narrow(in Aabb box, double dx, double dy, double dz, double t, ref double lo, ref double hi)
        {
            if (!(t > lo && t < hi)) return;
            if (Slope(box, dx, dy, dz, t) >= 0) hi = t; else lo = t;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private readonly double BoxDistanceSq(in Aabb box, double dx, double dy, double dz, double t) =>
            box.OutsideDistanceSq(AX + t * dx, AY + t * dy, AZ + t * dz);

        /// <summary>
        /// R &lt;= 0, neither end sphere overlaps: does the segment pass through the open box shrunk by |R| on every
        /// side? Clips the parameter t against the three shrunk slabs.
        /// </summary>
        private readonly bool BodyDeeperThanR(in Aabb box, double dx, double dy, double dz)
        {
            double lo = double.NegativeInfinity, hi = double.PositiveInfinity;
            ShrunkSlab(box.MinX, box.MaxX, AX, dx, R, ref lo, ref hi);
            ShrunkSlab(box.MinY, box.MaxY, AY, dy, R, ref lo, ref hi);
            ShrunkSlab(box.MinZ, box.MaxZ, AZ, dz, R, ref lo, ref hi);
            return lo < hi && lo < 1 && hi > 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void ShrunkSlab(double min, double max, double a, double d, double r, ref double lo, ref double hi)
        {
            if (d == 0)
            {
                // the gaps of Aabb.OverlapsSphere
                if (!(min - a < r && a - max < r)) lo = double.PositiveInfinity;
                return;
            }
            double t1 = (min - r - a) / d, t2 = (max + r - a) / d;
            // entry and exit by the sign of d, not sorted: a slab thinner than 2 |R| has no shrunk interior
            double enter = d > 0 ? t1 : t2, exit = d > 0 ? t2 : t1;
            if (!(enter < exit)) { lo = double.PositiveInfinity; return; }
            if (enter > lo) lo = enter;
            if (exit < hi) hi = exit;
        }

        /// <summary>Lexicographic order on the fields; used to make pair tests independent of argument order.</summary>
        private static bool Precedes(in Capsule a, in Capsule b)
        {
            if (a.AX != b.AX) return a.AX < b.AX;
            if (a.AY != b.AY) return a.AY < b.AY;
            if (a.AZ != b.AZ) return a.AZ < b.AZ;
            if (a.BX != b.BX) return a.BX < b.BX;
            if (a.BY != b.BY) return a.BY < b.BY;
            if (a.BZ != b.BZ) return a.BZ < b.BZ;
            return a.R < b.R;
        }

        /// <summary>
        /// Squared distance between segments p (A to B) and q (Ericson, Real-Time Collision Detection 5.1.9). The
        /// result is measured between two points on the segments, so rounding can only overestimate it. Degenerate
        /// segments are handled exactly; both degenerate gives |p.A - q.A|^2 like two spheres.
        /// </summary>
        internal static double SegmentSegmentDistanceSq(in Capsule p, in Capsule q)
        {
            double d1x = p.BX - p.AX, d1y = p.BY - p.AY, d1z = p.BZ - p.AZ;
            double d2x = q.BX - q.AX, d2y = q.BY - q.AY, d2z = q.BZ - q.AZ;
            double rx = p.AX - q.AX, ry = p.AY - q.AY, rz = p.AZ - q.AZ;
            double a = d1x * d1x + d1y * d1y + d1z * d1z;
            double e = d2x * d2x + d2y * d2y + d2z * d2z;
            double f = d2x * rx + d2y * ry + d2z * rz;
            double s = 0, t = 0;
            if (a > 0 || e > 0)
            {
                if (!(a > 0)) t = Clamp01(f / e);
                else
                {
                    double c = d1x * rx + d1y * ry + d1z * rz;
                    if (!(e > 0)) s = Clamp01(-c / a);
                    else
                    {
                        double b = d1x * d2x + d1y * d2y + d1z * d2z;
                        double denom = a * e - b * b;
                        s = denom > 0 ? Clamp01((b * f - c * e) / denom) : 0;
                        t = (b * s + f) / e;
                        if (t < 0) { t = 0; s = Clamp01(-c / a); }
                        else if (t > 1) { t = 1; s = Clamp01((b - c) / a); }
                    }
                }
            }
            double dx = p.AX + d1x * s - (q.AX + d2x * t);
            double dy = p.AY + d1y * s - (q.AY + d2y * t);
            double dz = p.AZ + d1z * s - (q.AZ + d2z * t);
            return dx * dx + dy * dy + dz * dz;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Clamp01(double v) => v < 0 ? 0 : (v > 1 ? 1 : v);
    }

    /// <summary>
    /// Ops for <see cref="Capsule"/>. The DynamicTree margin is relative to the radius, as for spheres: the fat box
    /// is the capsule's with radius |R + marginAbsolute + marginRelative * R|. A box with a NaN, from a NaN field,
    /// becomes <see cref="Box3.Empty"/>, so it cannot hide other proxies in a DynamicTree.
    /// </summary>
    public struct CapsuleOps : IPrimitiveOps<Capsule>
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Box3 Box(in Capsule p, double r)
        {
            if (r < 0) r = -r;
            Box3 b;
            b.MinX = (p.AX < p.BX ? p.AX : p.BX) - r; b.MaxX = (p.AX > p.BX ? p.AX : p.BX) + r;
            b.MinY = (p.AY < p.BY ? p.AY : p.BY) - r; b.MaxY = (p.AY > p.BY ? p.AY : p.BY) + r;
            b.MinZ = (p.AZ < p.BZ ? p.AZ : p.BZ) - r; b.MaxZ = (p.AZ > p.BZ ? p.AZ : p.BZ) + r;
            return b;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Grow(in Capsule p, ref Box3 box)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) { Box3Avx.Grow(p, ref box); return; }
            if (AdvSimd.Arm64.IsSupported) { Box3Neon.Grow(p, ref box); return; }
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) { Box3Burst.Grow(p, ref box); return; }
#endif
            box.Encapsulate(Box(p, p.R));
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Box3 Bounds(in Capsule p) => Box3.NaNToEmpty(Box(p, p.R));

        /// <summary>The midpoint of the segment AB.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Centroid(in Capsule p, out double x, out double y, out double z)
        {
            x = 0.5 * p.AX + 0.5 * p.BX;
            y = 0.5 * p.AY + 0.5 * p.BY;
            z = 0.5 * p.AZ + 0.5 * p.BZ;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Center(in Capsule p, int axis) =>
            axis == 0 ? 0.5 * p.AX + 0.5 * p.BX : axis == 1 ? 0.5 * p.AY + 0.5 * p.BY : 0.5 * p.AZ + 0.5 * p.BZ;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Box3 FatBounds(in Capsule p, double marginAbsolute, double marginRelative)
        {
            double r = p.R + marginAbsolute;
            if (marginRelative != 0) r += marginRelative * p.R; // skipped at 0, so an infinite R stays infinite instead of NaN
            return Box3.NaNToEmpty(Box(p, r));
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool OverlapsSphere(in Capsule p, double x, double y, double z, double r) => p.OverlapsSphere(x, y, z, r);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool ContainsPoint(in Capsule p, double x, double y, double z) => p.ContainsPoint(x, y, z);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Ray(in Capsule p, in RayQuery ray) => p.Ray(ray);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Distance(in Capsule p, double x, double y, double z) => p.Distance(x, y, z);

        /// <summary>Closed overlap of the capsule's bounds with the node box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Capsule p, in Box3 box)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) return Box3Avx.MayOverlap(p, box);
            if (AdvSimd.Arm64.IsSupported) return Box3Neon.MayOverlap(p, box);
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) return Box3Burst.MayOverlap(p, box);
#endif
            var b = Box(p, p.R);
            return b.MinX <= box.MaxX && box.MinX <= b.MaxX && b.MinY <= box.MaxY && box.MinY <= b.MaxY &&
                   b.MinZ <= box.MaxZ && box.MinZ <= b.MaxZ;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Overlaps(in Capsule a, in Capsule b) => a.Overlaps(b);
    }
}
