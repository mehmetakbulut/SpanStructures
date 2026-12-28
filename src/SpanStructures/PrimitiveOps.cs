using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// A ray with its inverse direction precomputed. The direction must be normalized. An infinite inverse component
    /// marks a ray parallel to that axis; <see cref="Box3.RayEnter"/> handles it exactly.
    /// </summary>
    public struct RayQuery
    {
        /// <summary>Origin O, direction D and inverse direction I = 1 / D, per component.</summary>
        public double OX, OY, OZ, DX, DY, DZ, IX, IY, IZ;

        /// <summary>Precomputes the inverse of the direction, which must be normalized; this is not checked.</summary>
        public RayQuery(double ox, double oy, double oz, double dx, double dy, double dz)
        {
            OX = ox; OY = oy; OZ = oz; DX = dx; DY = dy; DZ = dz;
            IX = 1 / dx; IY = 1 / dy; IZ = 1 / dz;
        }
    }

    /// <summary>
    /// Geometry of a primitive type <typeparamref name="T"/> for <see cref="FlatBvh{T, TOps}"/> and
    /// <see cref="DynamicTree{T, TOps}"/>. Implement it on a struct; the trees take it by <c>ref</c> and call it
    /// with primitives passed <c>in</c>, so neither the ops nor the primitive is copied (Mono and IL2CPP do not
    /// remove such copies). The ops may hold context, such as a vertex buffer, as long as it is unmanaged.
    /// <para>
    /// Rules every implementation must follow; the trees' pruning and result guarantees depend on them:
    /// </para>
    /// <list type="bullet">
    /// <item>Every predicate is defined through the signed distance <see cref="Distance"/> (negative inside):
    /// <see cref="OverlapsSphere"/> is <c>Distance &lt; r</c> and <see cref="ContainsPoint"/> is <c>Distance &lt; 0</c>,
    /// up to rounding. Overlap and containment are open (touching does not count); <see cref="Ray"/> is closed (the
    /// first t &gt;= 0 on the shape or inside it, so a tangent ray hits).</item>
    /// <item>A primitive with a NaN field, or one its type calls invalid, matches nothing: predicates return false,
    /// <see cref="Ray"/> and <see cref="Distance"/> return +inf or NaN, and <see cref="Grow"/> may skip it.</item>
    /// <item>Conservative bounds: whatever matches must also match the box <see cref="Grow"/> adds, up to a relative
    /// error of about 2^-40 (the slack the trees allow). <see cref="Ray"/> is never below the box's entry distance and
    /// <see cref="Distance"/> never below the box's distance, within that error.</item>
    /// <item><see cref="MayOverlap"/> is monotone (true for a box implies true for every box containing it) and, up
    /// to rounding where two primitives touch, true whenever the primitive overlaps any primitive inside the box.
    /// <see cref="Grow"/> adds at least <see cref="Bounds"/> for every primitive that can match. Because of that
    /// rounding, a pair query reports a pair only if <see cref="Overlaps"/> is true and each primitive passes
    /// MayOverlap on the other's Bounds (<see cref="FlatBvh{T, TOps}.IsPair"/>); no node box can reject such a pair.</item>
    /// <item><see cref="Overlaps"/> is symmetric: <c>Overlaps(a, b) == Overlaps(b, a)</c> for all inputs. With the
    /// previous rule, pair sets then do not depend on input order or tree shape.</item>
    /// <item>No exceptions, allocation or managed references; use explicit comparisons instead of Math.Min, Max or
    /// Clamp, whose NaN handling differs between CoreCLR, Mono and Burst.</item>
    /// </list>
    /// </summary>
    public interface IPrimitiveOps<T> where T : unmanaged
    {
        /// <summary>Box3.Encapsulate of the bounds. NaN bounds must be skipped, as Box3.Encapsulate does.</summary>
        void Grow(in T p, ref Box3 box);
        /// <summary>
        /// The bounds, as one box (DynamicTree, and pair queries through <see cref="FlatBvh{T, TOps}.IsPair"/>).
        /// <see cref="Box3.Empty"/> for a primitive that matches nothing, which every box contains, so MoveProxy
        /// leaves such a proxy where it is.
        /// </summary>
        Box3 Bounds(in T p);
        /// <summary>Binning key of the SAH build; must lie inside the bounds.</summary>
        void Centroid(in T p, out double x, out double y, out double z);
        /// <summary>One coordinate of <see cref="Centroid"/> (0 = x, 1 = y, 2 = z), bit-identical to it.</summary>
        double Center(in T p, int axis);
        /// <summary>
        /// DynamicTree leaf box: the bounds grown by a margin. For margins &gt;= 0 it must contain every point where the
        /// primitive can match a query, normally all of <see cref="Bounds"/>; MoveProxy reinserts while it does not contain the bounds.
        /// Must not contain NaN, which gives a NaN node box that hides other proxies from queries; return
        /// <see cref="Box3.Empty"/> for a primitive that matches nothing.
        /// </summary>
        Box3 FatBounds(in T p, double marginAbsolute, double marginRelative);
        /// <summary>Exact test of sphere queries: <see cref="Distance"/> &lt; r.</summary>
        bool OverlapsSphere(in T p, double x, double y, double z, double r);
        /// <summary>Exact test of point queries: <see cref="Distance"/> &lt; 0.</summary>
        bool ContainsPoint(in T p, double x, double y, double z);
        /// <summary>Entry distance along the ray (0 if the origin is on or inside the shape), +inf on a miss.</summary>
        double Ray(in T p, in RayQuery ray);
        /// <summary>Signed distance from the point to the surface, negative inside. Used by Nearest.</summary>
        double Distance(in T p, double x, double y, double z);
        /// <summary>
        /// Pair-query node test: false only if no primitive inside <paramref name="box"/> can overlap <paramref name="p"/>,
        /// up to rounding where two touch; see <see cref="FlatBvh{T, TOps}.IsPair"/>.
        /// </summary>
        bool MayOverlap(in T p, in Box3 box);
        /// <summary>
        /// Exact, symmetric pair predicate. Pair queries report <see cref="FlatBvh{T, TOps}.IsPair"/>, which also
        /// requires <see cref="MayOverlap"/> on each other's bounds.
        /// </summary>
        bool Overlaps(in T a, in T b);
    }

    /// <summary>Ops for <see cref="Sphere4"/>, the legacy predicates unchanged.</summary>
    public struct SphereOps : IPrimitiveOps<Sphere4>
    {
        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Grow(in Sphere4 p, ref Box3 box) => box.Encapsulate(p);

        /// <summary>Box of the sphere with radius |R|. A box with a NaN, from a NaN field, becomes <see cref="Box3.Empty"/>.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Box3 Bounds(in Sphere4 p) => Box3.NaNToEmpty(Box3.FromSphere(p.X, p.Y, p.Z, p.R));

        /// <summary>The center of the sphere.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Centroid(in Sphere4 p, out double x, out double y, out double z) { x = p.X; y = p.Y; z = p.Z; }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Center(in Sphere4 p, int axis) => axis == 0 ? p.X : axis == 1 ? p.Y : p.Z;

        /// <summary>
        /// A sphere of radius |R + marginAbsolute + marginRelative * R|.
        /// For R &lt; 0 the box can be smaller than <see cref="Bounds"/>; queries stay
        /// correct, because such a sphere only matches within r - |R| of its center, but MoveProxy reinserts it on every move.
        /// A box with a NaN, from a NaN field, becomes <see cref="Box3.Empty"/>, so it cannot hide other proxies in a DynamicTree.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Box3 FatBounds(in Sphere4 p, double marginAbsolute, double marginRelative)
        {
            double r = p.R + marginAbsolute;
            if (marginRelative != 0) r += marginRelative * p.R; // skipped at 0, so an infinite R stays infinite instead of NaN
            return Box3.NaNToEmpty(Box3.FromSphere(p.X, p.Y, p.Z, r));
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool OverlapsSphere(in Sphere4 p, double x, double y, double z, double r) => p.OverlapsSphere(x, y, z, r);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool ContainsPoint(in Sphere4 p, double x, double y, double z) => p.ContainsPoint(x, y, z);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Ray(in Sphere4 p, in RayQuery q) => p.Ray(q.OX, q.OY, q.OZ, q.DX, q.DY, q.DZ);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Distance(in Sphere4 p, double x, double y, double z) => p.Distance(x, y, z);

        /// <summary>Closed overlap of the sphere with the node box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Sphere4 p, in Box3 box) => box.OverlapsSphere(p.X, p.Y, p.Z, p.R);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Overlaps(in Sphere4 a, in Sphere4 b) => a.OverlapsSphere(b.X, b.Y, b.Z, b.R);
    }
}
