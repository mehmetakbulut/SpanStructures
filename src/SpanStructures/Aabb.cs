using System.Runtime.CompilerServices;
#if NET7_0_OR_GREATER
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
#endif

namespace SpanStructures
{
    /// <summary>
    /// Axis-aligned box primitive (48 bytes). Unlike <see cref="Box3"/>, the node box with inclusive tests, its
    /// predicates are open: a point on a face is not inside and boxes that only touch do not overlap. A box with
    /// Min &gt; Max on any axis, or a NaN field, is invalid and matches nothing. A flat box (Min == Max on an axis)
    /// has no interior, like a sphere of radius 0: it contains no point, but rays hit it and it overlaps query
    /// spheres and boxes that it penetrates.
    /// </summary>
    public struct Aabb
    {
        /// <summary>Minimum and maximum corner.</summary>
        public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;

        /// <summary>Box from its minimum and maximum corner; they are stored as given, see <see cref="IsValid"/>.</summary>
        public Aabb(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            MinX = minX; MinY = minY; MinZ = minZ; MaxX = maxX; MaxY = maxY; MaxZ = maxZ;
        }

        /// <summary>Min &lt;= Max on every axis (false for NaN).</summary>
        public readonly bool IsValid
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => MinX <= MaxX && MinY <= MaxY && MinZ <= MaxZ;
        }

        /// <summary>The same bounds as a node box, even if invalid.</summary>
        public readonly Box3 ToBox3() => new Box3 { MinX = MinX, MinY = MinY, MinZ = MinZ, MaxX = MaxX, MaxY = MaxY, MaxZ = MaxZ };

        /// <summary>
        /// Signed distance from the point to the surface: Euclidean outside, minus the distance to the nearest face
        /// inside. +inf for an invalid box, NaN for a NaN point.
        /// </summary>
        public readonly double Distance(double x, double y, double z)
        {
            if (!IsValid) return double.PositiveInfinity;
            Gaps(x, y, z, out double gx, out double gy, out double gz);
            if (double.IsNaN(gx + gy + gz)) return double.NaN;
            if (gx > 0 || gy > 0 || gz > 0) return System.Math.Sqrt(OutsideSq(gx, gy, gz));
            return gx > gy ? (gx > gz ? gx : gz) : (gy > gz ? gy : gz);
        }

        /// <summary>Signed distance &lt; r, computed without a square root outside the box.</summary>
        public readonly bool OverlapsSphere(double x, double y, double z, double r)
        {
            if (!IsValid) return false;
            Gaps(x, y, z, out double gx, out double gy, out double gz);
            if (double.IsNaN(gx + gy + gz)) return false;
            if (gx > 0 || gy > 0 || gz > 0) return r > 0 && OutsideSq(gx, gy, gz) < r * r;
            double inner = gx > gy ? (gx > gz ? gx : gz) : (gy > gz ? gy : gz);
            return inner < r;
        }

        /// <summary>Strictly inside on every axis.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool ContainsPoint(double x, double y, double z) =>
            MinX < x && x < MaxX && MinY < y && y < MaxY && MinZ < z && z < MaxZ;

        /// <summary>Entry distance along the ray, 0 if the origin is on or inside the box, +inf on a miss; the node slab test.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double Ray(in RayQuery q) =>
            IsValid ? ToBox3().RayEnter(q.OX, q.OY, q.OZ, q.IX, q.IY, q.IZ, double.PositiveInfinity) : double.PositiveInfinity;

        /// <summary>
        /// Distance a sphere of radius <paramref name="r"/> travels along the normalized ray before it touches this box,
        /// 0 if it touches at the start, +inf if it never does: the ray against the box with its faces moved out by r
        /// and its edges and corners rounded. With r = 0 this is <see cref="Ray"/>. +inf for a negative or NaN r.
        /// <para>
        /// The ray enters the box grown by r at a point beside a face, an edge or a corner of this box. Beside a face
        /// that point is the hit. Beside an edge the hit is on the capsule around that edge, and beside a corner on the
        /// capsule around one of its three edges; no other part can be hit first.
        /// </para>
        /// </summary>
        public readonly double SweepSphere(in RayQuery q, double r)
        {
            if (!(r > 0)) return r == 0 ? Ray(q) : double.PositiveInfinity;
            if (!IsValid) return double.PositiveInfinity;
            Box3 grown;
            grown.MinX = MinX - r; grown.MinY = MinY - r; grown.MinZ = MinZ - r;
            grown.MaxX = MaxX + r; grown.MaxY = MaxY + r; grown.MaxZ = MaxZ + r;
            double t = grown.RayEnter(q.OX, q.OY, q.OZ, q.IX, q.IY, q.IZ, double.PositiveInfinity);
            if (!(t < double.PositiveInfinity)) return double.PositiveInfinity;
            // where the ray enters the grown box, or its origin if that is inside
            double px = q.OX + t * q.DX, py = q.OY + t * q.DY, pz = q.OZ + t * q.DZ;
            bool ox = px < MinX || px > MaxX, oy = py < MinY || py > MaxY, oz = pz < MinZ || pz > MaxZ;
            int outside = (ox ? 1 : 0) + (oy ? 1 : 0) + (oz ? 1 : 0);
            if (outside < 2) return t;
            // the corner nearest to the point; on an axis where the point is inside, the edge spans the box
            double cx = px < MinX ? MinX : MaxX, cy = py < MinY ? MinY : MaxY, cz = pz < MinZ ? MinZ : MaxZ;
            double best = double.PositiveInfinity, e;
            if (outside == 3 || !ox) { e = new Capsule(MinX, cy, cz, MaxX, cy, cz, r).Ray(q); if (e < best) best = e; }
            if (outside == 3 || !oy) { e = new Capsule(cx, MinY, cz, cx, MaxY, cz, r).Ray(q); if (e < best) best = e; }
            if (outside == 3 || !oz) { e = new Capsule(cx, cy, MinZ, cx, cy, MaxZ, r).Ray(q); if (e < best) best = e; }
            return best;
        }

        /// <summary>Overlap when the separation on every axis is negative; touching boxes do not overlap.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Overlaps(in Aabb o) =>
            MinX < o.MaxX && o.MinX < MaxX && MinY < o.MaxY && o.MinY < MaxY && MinZ < o.MaxZ && o.MinZ < MaxZ &&
            IsValid && o.IsValid;

        /// <summary>Squared distance from the point to the box, 0 inside and on the surface; the sum <see cref="OverlapsSphere"/> compares with r * r.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal readonly double OutsideDistanceSq(double x, double y, double z)
        {
            Gaps(x, y, z, out double gx, out double gy, out double gz);
            return OutsideSq(gx, gy, gz);
        }

        /// <summary>Per-axis gap from the box to the point: positive outside that slab, negative inside.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private readonly void Gaps(double x, double y, double z, out double gx, out double gy, out double gz)
        {
            double a, b;
            a = MinX - x; b = x - MaxX; gx = a > b ? a : b;
            a = MinY - y; b = y - MaxY; gy = a > b ? a : b;
            a = MinZ - z; b = z - MaxZ; gz = a > b ? a : b;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double OutsideSq(double gx, double gy, double gz)
        {
            double s = 0;
            if (gx > 0) s += gx * gx;
            if (gy > 0) s += gy * gy;
            if (gz > 0) s += gz * gz;
            return s;
        }
    }

    /// <summary>
    /// Ops for <see cref="Aabb"/>. Bounds are the box itself; the DynamicTree margin is
    /// marginAbsolute + marginRelative * (half the largest extent). An invalid box gets <see cref="Box3.Empty"/> as
    /// bounds and fat bounds, which unions ignore, so it cannot hide other proxies in a DynamicTree.
    /// </summary>
    public struct AabbOps : IPrimitiveOps<Aabb>
    {

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Grow(in Aabb p, ref Box3 box)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) { Box3Avx.Grow(p, ref box); return; }
            if (AdvSimd.Arm64.IsSupported) { Box3Neon.Grow(p, ref box); return; }
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) { Box3Burst.Grow(p, ref box); return; }
#endif
            if (!p.IsValid) return;
            if (p.MinX < box.MinX) box.MinX = p.MinX;
            if (p.MinY < box.MinY) box.MinY = p.MinY;
            if (p.MinZ < box.MinZ) box.MinZ = p.MinZ;
            if (p.MaxX > box.MaxX) box.MaxX = p.MaxX;
            if (p.MaxY > box.MaxY) box.MaxY = p.MaxY;
            if (p.MaxZ > box.MaxZ) box.MaxZ = p.MaxZ;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Box3 Bounds(in Aabb p) => p.IsValid ? p.ToBox3() : Box3.Empty;

        /// <summary>0.5 * Min + 0.5 * Max, which cannot overflow and lies inside the box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Centroid(in Aabb p, out double x, out double y, out double z)
        {
            x = 0.5 * p.MinX + 0.5 * p.MaxX;
            y = 0.5 * p.MinY + 0.5 * p.MaxY;
            z = 0.5 * p.MinZ + 0.5 * p.MaxZ;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Center(in Aabb p, int axis) =>
            axis == 0 ? 0.5 * p.MinX + 0.5 * p.MaxX : axis == 1 ? 0.5 * p.MinY + 0.5 * p.MaxY : 0.5 * p.MinZ + 0.5 * p.MaxZ;

        /// <inheritdoc/>
        public Box3 FatBounds(in Aabb p, double marginAbsolute, double marginRelative)
        {
            if (!p.IsValid) return Box3.Empty;
            double m = marginAbsolute;
            if (marginRelative != 0)
            {
                double ex = p.MaxX - p.MinX, ey = p.MaxY - p.MinY, ez = p.MaxZ - p.MinZ;
                m += marginRelative * 0.5 * (ex > ey ? (ex > ez ? ex : ez) : (ey > ez ? ey : ez));
            }
            Box3 b;
            b.MinX = p.MinX - m; b.MinY = p.MinY - m; b.MinZ = p.MinZ - m;
            b.MaxX = p.MaxX + m; b.MaxY = p.MaxY + m; b.MaxZ = p.MaxZ + m;
            return b;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool OverlapsSphere(in Aabb p, double x, double y, double z, double r) => p.OverlapsSphere(x, y, z, r);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool ContainsPoint(in Aabb p, double x, double y, double z) => p.ContainsPoint(x, y, z);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Ray(in Aabb p, in RayQuery ray) => p.Ray(ray);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Distance(in Aabb p, double x, double y, double z) => p.Distance(x, y, z);

        /// <summary>Closed overlap with the node box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Aabb p, in Box3 box)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) return Box3Avx.MayOverlap(p, box);
            if (AdvSimd.Arm64.IsSupported) return Box3Neon.MayOverlap(p, box);
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) return Box3Burst.MayOverlap(p, box);
#endif
            return p.MinX <= box.MaxX && box.MinX <= p.MaxX && p.MinY <= box.MaxY && box.MinY <= p.MaxY &&
                   p.MinZ <= box.MaxZ && box.MinZ <= p.MaxZ && p.IsValid;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Overlaps(in Aabb a, in Aabb b) => a.Overlaps(b);
    }
}
