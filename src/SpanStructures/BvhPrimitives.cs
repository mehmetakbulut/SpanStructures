using System;
using System.Runtime.CompilerServices;
#if NET7_0_OR_GREATER
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
#endif

// Engine-agnostic spatial core for .NET and for Unity, including Burst jobs.
// Rules for everything in this namespace: blittable structs only, no allocation, no exceptions,
// no recursion, no managed references. Storage is owned by the caller and passed in as spans.
namespace SpanStructures
{
    /// <summary>Double-precision axis-aligned box (48 bytes).</summary>
    public struct Box3
    {
        /// <summary>Minimum and maximum corner.</summary>
        public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;

        /// <summary>Box with inverted bounds; any Encapsulate or Union replaces it.</summary>
        public static Box3 Empty => new Box3
        {
            MinX = double.PositiveInfinity, MinY = double.PositiveInfinity, MinZ = double.PositiveInfinity,
            MaxX = double.NegativeInfinity, MaxY = double.NegativeInfinity, MaxZ = double.NegativeInfinity,
        };

        /// <summary>Bounds of a sphere; uses |r| so a negative radius never yields an inverted box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Box3 FromSphere(double x, double y, double z, double r)
        {
            if (r < 0) r = -r;
            Box3 b;
            b.MinX = x - r; b.MinY = y - r; b.MinZ = z - r;
            b.MaxX = x + r; b.MaxY = y + r; b.MaxZ = z + r;
            return b;
        }

        /// <summary><paramref name="b"/>, or <see cref="Empty"/> if any of its bounds is NaN.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static Box3 NaNToEmpty(in Box3 b) =>
            double.IsNaN(b.MinX) || double.IsNaN(b.MinY) || double.IsNaN(b.MinZ) ||
            double.IsNaN(b.MaxX) || double.IsNaN(b.MaxY) || double.IsNaN(b.MaxZ) ? Empty : b;

        /// <summary>
        /// <paramref name="b"/> grown by <paramref name="margin"/> on every side. A bound that the margin would turn
        /// into NaN stays as it is: +inf - inf for a bound at infinity and an infinite margin, or any bound for a NaN
        /// margin, which a relative margin gives a box whose extent is inf - inf.
        /// </summary>
        internal static Box3 Fatten(in Box3 b, double margin)
        {
            Box3 f;
            f.MinX = b.MinX - margin; f.MinY = b.MinY - margin; f.MinZ = b.MinZ - margin;
            f.MaxX = b.MaxX + margin; f.MaxY = b.MaxY + margin; f.MaxZ = b.MaxZ + margin;
            if (double.IsNaN(f.MinX)) f.MinX = b.MinX;
            if (double.IsNaN(f.MinY)) f.MinY = b.MinY;
            if (double.IsNaN(f.MinZ)) f.MinZ = b.MinZ;
            if (double.IsNaN(f.MaxX)) f.MaxX = b.MaxX;
            if (double.IsNaN(f.MaxY)) f.MaxY = b.MaxY;
            if (double.IsNaN(f.MaxZ)) f.MaxZ = b.MaxZ;
            return f;
        }

        /// <summary>
        /// Smallest box containing both. Not symmetric for NaN: a NaN bound of <paramref name="b"/> is kept, one of
        /// <paramref name="a"/> is ignored.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Box3 Union(in Box3 a, in Box3 b)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) { Box3Avx.Union(a, b, out var v); return v; }
            if (AdvSimd.Arm64.IsSupported) { Box3Neon.Union(a, b, out var w); return w; }
#endif
            Box3 r;
            r.MinX = a.MinX < b.MinX ? a.MinX : b.MinX;
            r.MinY = a.MinY < b.MinY ? a.MinY : b.MinY;
            r.MinZ = a.MinZ < b.MinZ ? a.MinZ : b.MinZ;
            r.MaxX = a.MaxX > b.MaxX ? a.MaxX : b.MaxX;
            r.MaxY = a.MaxY > b.MaxY ? a.MaxY : b.MaxY;
            r.MaxZ = a.MaxZ > b.MaxZ ? a.MaxZ : b.MaxZ;
            return r;
        }

        /// <summary>Grows this box to contain the bounds of a sphere, using |R|; NaN bounds are skipped.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Encapsulate(in Sphere4 s)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) { Box3Avx.Encapsulate(ref this, s); return; }
            if (AdvSimd.Arm64.IsSupported) { Box3Neon.Encapsulate(ref this, s); return; }
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) { Box3Burst.Encapsulate(ref this, s); return; }
#endif
            double r = s.R < 0 ? -s.R : s.R;
            if (s.X - r < MinX) MinX = s.X - r;
            if (s.Y - r < MinY) MinY = s.Y - r;
            if (s.Z - r < MinZ) MinZ = s.Z - r;
            if (s.X + r > MaxX) MaxX = s.X + r;
            if (s.Y + r > MaxY) MaxY = s.Y + r;
            if (s.Z + r > MaxZ) MaxZ = s.Z + r;
        }

        /// <summary>
        /// Grows this box to contain <paramref name="b"/>. Uses the same comparisons as the sphere overload, so NaN
        /// bounds of <paramref name="b"/> are skipped instead of propagated (unlike <see cref="Union"/>).
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Encapsulate(in Box3 b)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) { Box3Avx.Encapsulate(ref this, b); return; }
            if (AdvSimd.Arm64.IsSupported) { Box3Neon.Encapsulate(ref this, b); return; }
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) { Box3Burst.Encapsulate(ref this, b); return; }
#endif
            if (b.MinX < MinX) MinX = b.MinX;
            if (b.MinY < MinY) MinY = b.MinY;
            if (b.MinZ < MinZ) MinZ = b.MinZ;
            if (b.MaxX > MaxX) MaxX = b.MaxX;
            if (b.MaxY > MaxY) MaxY = b.MaxY;
            if (b.MaxZ > MaxZ) MaxZ = b.MaxZ;
        }

        /// <summary>Half the surface area; proportional to the SAH cost.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double HalfArea()
        {
            double dx = MaxX - MinX, dy = MaxY - MinY, dz = MaxZ - MinZ;
            return dx * dy + dy * dz + dz * dx;
        }

        /// <summary>True if <paramref name="o"/> lies inside this box; shared faces count.</summary>
        // Scalar on purpose: MoveProxy calls it on a box whose fields were just written one by one, and a vector load
        // of those stalls on store forwarding.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Contains(in Box3 o) =>
            MinX <= o.MinX && MinY <= o.MinY && MinZ <= o.MinZ &&
            MaxX >= o.MaxX && MaxY >= o.MaxY && MaxZ >= o.MaxZ;

        /// <summary>True if the point is inside or on the box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool ContainsPoint(double x, double y, double z)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) return Box3Avx.ContainsPoint(this, x, y, z);
            if (AdvSimd.Arm64.IsSupported) return Box3Neon.ContainsPoint(this, x, y, z);
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) return Box3Burst.ContainsPoint(this, x, y, z);
#endif
            return x >= MinX && x <= MaxX && y >= MinY && y <= MaxY && z >= MinZ && z <= MaxZ;
        }

        /// <summary>Squared distance from a point to the box (0 inside).</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double DistanceSq(double x, double y, double z)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported) return Box3Avx.DistanceSq(this, x, y, z);
            if (AdvSimd.Arm64.IsSupported) return Box3Neon.DistanceSq(this, x, y, z);
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported) return Box3Burst.DistanceSq(this, x, y, z);
#endif
            double d = 0, t;
            if (x < MinX) { t = MinX - x; d += t * t; } else if (x > MaxX) { t = x - MaxX; d += t * t; }
            if (y < MinY) { t = MinY - y; d += t * t; } else if (y > MaxY) { t = y - MaxY; d += t * t; }
            if (z < MinZ) { t = MinZ - z; d += t * t; } else if (z > MaxZ) { t = z - MaxZ; d += t * t; }
            return d;
        }

        /// <summary>Closed overlap with a sphere: touching counts. A negative r acts as |r|.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool OverlapsSphere(double x, double y, double z, double r) => DistanceSq(x, y, z) <= r * r;

        /// <summary>
        /// Slab test against a ray given by origin and inverse direction (1 / d; an infinite component means the ray
        /// is parallel to that slab and is handled exactly, so an origin on a slab plane never produces 0 * inf = NaN).
        /// Returns the entry distance clamped to 0, or +inf on a miss or beyond tMax.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double RayEnter(double ox, double oy, double oz, double ix, double iy, double iz, double tMax)
        {
#if NET7_0_OR_GREATER
            if (Avx2.IsSupported && Box3Avx.TryRayEnter(this, ox, oy, oz, ix, iy, iz, tMax, out double t)) return t;
            if (AdvSimd.Arm64.IsSupported && Box3Neon.TryRayEnter(this, ox, oy, oz, ix, iy, iz, tMax, out double u)) return u;
#elif UNITY_6000_7_OR_NEWER
            if (Box3Burst.IsSupported && Box3Burst.TryRayEnter(this, ox, oy, oz, ix, iy, iz, tMax, out double t)) return t;
#endif
            double tmin = 0, tmax = tMax;
            Slab(MinX, MaxX, ox, ix, ref tmin, ref tmax);
            Slab(MinY, MaxY, oy, iy, ref tmin, ref tmax);
            Slab(MinZ, MaxZ, oz, iz, ref tmin, ref tmax);
            return tmax >= tmin ? tmin : double.PositiveInfinity;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void Slab(double min, double max, double o, double inv, ref double tmin, ref double tmax)
        {
            if (double.IsInfinity(inv))
            {
                // parallel to this slab (the branch goes the same way for every node of a query, so it predicts well)
                if (o < min || o > max) tmin = double.PositiveInfinity;
                return;
            }
            double t1 = (min - o) * inv, t2 = (max - o) * inv;
            // Explicit comparisons, because Math.Min/Max treat NaN differently across runtimes.
            // If t1 or t2 is NaN (NaN box, origin or direction), the ray misses the box.
            double lo = t1 < t2 ? t1 : t2, hi = t1 < t2 ? t2 : t1;
            if (!(lo <= hi)) { tmin = double.PositiveInfinity; return; }
            if (lo > tmin) tmin = lo;
            if (hi < tmax) tmax = hi;
        }
    }

    /// <summary>Sphere as center and radius (32 bytes). Memory layout matches Unity.Mathematics double4.</summary>
    public struct Sphere4
    {
        /// <summary>Center (X, Y, Z) and radius R. A negative R shrinks every match by |R|.</summary>
        public double X, Y, Z, R;

        /// <summary>Sphere of radius <paramref name="r"/> centered at (x, y, z).</summary>
        public Sphere4(double x, double y, double z, double r) { X = x; Y = y; Z = z; R = r; }

        /// <summary>|center distance| &lt; R + r (never true when R + r &lt;= 0).</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool OverlapsSphere(double x, double y, double z, double r)
        {
            double dx = X - x, dy = Y - y, dz = Z - z, rr = R + r;
            return rr > 0 && dx * dx + dy * dy + dz * dz < rr * rr;
        }

        /// <summary>|center distance| &lt; R (never true when R &lt;= 0).</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool ContainsPoint(double x, double y, double z)
        {
            double dx = X - x, dy = Y - y, dz = Z - z;
            return R > 0 && dx * dx + dy * dy + dz * dz < R * R;
        }

        /// <summary>Distance from the point to the surface, negative inside.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double Distance(double x, double y, double z)
        {
            double dx = X - x, dy = Y - y, dz = Z - z;
            return System.Math.Sqrt(dx * dx + dy * dy + dz * dz) - R;
        }

        /// <summary>Distance along a normalized ray to the sphere surface (0 if the origin is inside), or +inf.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double Ray(double ox, double oy, double oz, double dx, double dy, double dz)
        {
            if (!(R > 0)) return double.PositiveInfinity;
            double mx = ox - X, my = oy - Y, mz = oz - Z;
            double b = mx * dx + my * dy + mz * dz;
            double c = mx * mx + my * my + mz * mz - R * R;
            if (c > 0 && b > 0) return double.PositiveInfinity;
            double disc = b * b - c;
            if (disc < 0) return double.PositiveInfinity;
            double t = -b - System.Math.Sqrt(disc);
            return t < 0 ? 0 : t;
        }
    }

    /// <summary>
    /// Receives the index of every primitive that passes a query's exact test. Implement as a struct so the
    /// JIT (or Burst) specializes and inlines it. Return false to stop the query.
    /// </summary>
    public interface IHitVisitor
    {
        /// <summary>Receives a match: its input index (FlatBvh) or user data (DynamicTree). Return false to stop.</summary>
        bool Hit(int index);
    }

    /// <summary>
    /// A volume for the <c>Query</c> methods of the trees: a box, a frustum, a cylinder or any other shape. Implement it
    /// as a struct so the JIT (or Burst) specializes and inlines it; it is passed by <c>ref</c> and may hold context.
    /// <para>
    /// Rules every implementation must follow. If one is broken, a query can miss items, and which ones depends on the
    /// shape of the tree:
    /// </para>
    /// <list type="bullet">
    /// <item><see cref="MayOverlap"/> is conservative: true for the box of every item that <see cref="Overlaps"/>
    /// accepts. That box is the item's <see cref="IPrimitiveOps{T}.Bounds"/> in a FlatBvh and its
    /// <see cref="IPrimitiveOps{T}.FatBounds"/> in a DynamicTree.</item>
    /// <item><see cref="MayOverlap"/> is monotone: true for a box means true for every box that contains it.</item>
    /// <item>Both rules hold for the computed values, not only in exact arithmetic. The trees add no slack. If the two
    /// tests can round differently, let <see cref="Overlaps"/> also require <see cref="MayOverlap"/> of the item's bounds.</item>
    /// <item><see cref="Overlaps"/> is false for an item with a NaN field, or one its type calls invalid. A test that
    /// only rejects, such as <c>if (d &lt; -r) return false;</c>, accepts NaN.</item>
    /// <item><see cref="MayOverlap"/> never returns false because of a NaN. A node box can be unbounded, where a
    /// product such as 0 * infinity is NaN. For a box with Min &gt; Max, such as <see cref="Box3.Empty"/>, either
    /// answer is correct: no item below it can match.</item>
    /// <item>No exceptions, allocation or managed references.</item>
    /// </list>
    /// </summary>
    public interface IVolumeQuery<T> where T : unmanaged
    {
        /// <summary>Node test: false only if the volume overlaps no item inside <paramref name="nodeBox"/>. False skips the branch.</summary>
        bool MayOverlap(in Box3 nodeBox);
        /// <summary>Exact test of one item.</summary>
        bool Overlaps(in T item);
    }

    /// <summary>
    /// A volume for the <c>Query</c> methods of the mixed trees (<see cref="FlatMixedBvh"/>, <see cref="DynamicMixedTree"/>):
    /// an <see cref="IVolumeQuery{T}"/> for every primitive type, with one <see cref="IVolumeQuery{T}.MayOverlap"/> for all
    /// of them. A type that the volume should not report can return false from its <see cref="IVolumeQuery{T}.Overlaps"/>.
    /// </summary>
    public interface IMixedVolumeQuery : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>, IVolumeQuery<Obb>
    {
    }

    /// <summary>Receives each overlapping pair once, a &lt; b not guaranteed.</summary>
    public interface IPairVisitor
    {
        /// <summary>Called once per overlapping pair with the input indices (FlatBvh) or user data (DynamicTree) of its primitives.</summary>
        void Pair(int a, int b);
    }

    /// <summary>
    /// Decides which hits of a ray cast count, for example to ignore the shooter or to let a ray through a hole in a wall.
    /// Implement as a struct so the JIT (or Burst) specializes and inlines it; it is passed by <c>ref</c> and may collect data.
    /// </summary>
    public interface IRayFilter
    {
        /// <summary>
        /// Receives a hit: its input index (FlatBvh) or user data (DynamicTree), and the distance
        /// <see cref="IPrimitiveOps{T}.Ray"/> returned, which is where the ray enters the primitive (0 if it starts inside).
        /// Return false to ignore the primitive, and the ray continues past it. Hits arrive in no particular order, each
        /// primitive at most once. The result must not depend on earlier calls if the cast is to be independent of tree shape.
        /// </summary>
        bool Accept(int index, double t);
    }

    /// <summary>A result of a closest-hit ray query, or of a nearest or k-nearest query.</summary>
    public struct BvhHit
    {
        /// <summary>Input index (FlatBvh) or user data (DynamicTree) of the hit, or -1 for none.</summary>
        public int Index;
        /// <summary>Ray: distance along the ray (MaxDistance on a miss). Nearest: distance to the surface, negative inside (+inf for none).</summary>
        public double Distance;
    }

    /// <summary>
    /// The hits of a k-nearest query while it runs: a binary heap in the caller's span with the worst hit, the
    /// farthest and among equally far ones the highest index, at element 0.
    /// </summary>
    internal static class HitHeap
    {
        /// <summary>True if <paramref name="a"/> is farther than <paramref name="b"/>, or as far with a higher index.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Worse(in BvhHit a, in BvhHit b) =>
            a.Distance > b.Distance || (a.Distance == b.Distance && a.Index > b.Index);

        /// <summary>Adds a hit to a heap of <paramref name="count"/> hits; the span must have room for it.</summary>
        public static void Push(Span<BvhHit> hits, int count, in BvhHit hit)
        {
            int i = count;
            while (i > 0)
            {
                int parent = (i - 1) >> 1;
                if (!Worse(hit, hits[parent])) break;
                hits[i] = hits[parent];
                i = parent;
            }
            hits[i] = hit;
        }

        /// <summary>Replaces the worst of <paramref name="count"/> hits with <paramref name="hit"/>.</summary>
        public static void ReplaceWorst(Span<BvhHit> hits, int count, in BvhHit hit)
        {
            int i = 0;
            while (true)
            {
                int child = 2 * i + 1;
                if (child >= count) break;
                if (child + 1 < count && Worse(hits[child + 1], hits[child])) child++;
                if (!Worse(hits[child], hit)) break;
                hits[i] = hits[child];
                i = child;
            }
            hits[i] = hit;
        }

        /// <summary>Turns the heap into a list from the nearest hit to the farthest; equally far hits are in index order.</summary>
        public static void Sort(Span<BvhHit> hits, int count)
        {
            for (int end = count - 1; end > 0; end--)
            {
                BvhHit last = hits[end];
                hits[end] = hits[0];
                ReplaceWorst(hits, end, last);
            }
        }
    }

    /// <summary>The filter of the unfiltered ray casts.</summary>
    internal struct AcceptEveryHit : IRayFilter
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)] public bool Accept(int index, double t) => true;
    }

    /// <summary>Counts hits and pairs; useful for tests and benchmarks.</summary>
    public struct CountVisitor : IHitVisitor, IPairVisitor
    {
        /// <summary>Number of hits and pairs received so far.</summary>
        public int Count;
        /// <summary>Counts the hit and continues the query.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)] public bool Hit(int index) { Count++; return true; }
        /// <summary>Counts the pair.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)] public void Pair(int a, int b) => Count++;
    }
}
