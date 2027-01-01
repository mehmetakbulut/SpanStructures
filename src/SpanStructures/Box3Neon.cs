#if NET7_0_OR_GREATER
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;

namespace SpanStructures
{
    /// <summary>
    /// ARM64 versions of the <see cref="Box3"/>, <see cref="AabbOps"/>, <see cref="CapsuleOps"/> and <see cref="ObbOps"/>
    /// methods of the same names, for callers that checked AdvSimd.Arm64.IsSupported. A box is three vectors: MinX MinY, MinZ MaxX and
    /// MaxY MaxZ. A value in Z alone is in both lanes.
    /// The comparisons are those of the scalar code, so operand order matters: a &lt; b ? a : b returns b if either
    /// operand is NaN or both are zero. FMIN, FMAX and Vector128.Min and Max propagate NaN and order the zeros, so they
    /// are not equivalent.
    /// </summary>
    internal static class Box3Neon
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Union(in Box3 a, in Box3 b, out Box3 result)
        {
            var minXy = Less(MinXy(a), MinXy(b));
            var minZMaxX = LessGreater(MinZMaxX(a), MinZMaxX(b));
            var maxYz = Greater(MaxYz(a), MaxYz(b));
            Unsafe.SkipInit(out result);
            Store(ref result, minXy, minZMaxX, maxYz);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Encapsulate(ref Box3 box, in Sphere4 s)
        {
            ref var first = ref Unsafe.As<Sphere4, double>(ref Unsafe.AsRef(in s));
            var xy = Vector128.LoadUnsafe(ref first);
            var z = Vector128.Create(s.Z);
            // negated only below zero, as in the scalar code: clearing the sign bit would change -0
            var r = Vector128.Create(s.R < 0 ? -s.R : s.R);
            Encapsulate(ref box, xy - r, z - r, xy + r, z + r);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Encapsulate(ref Box3 box, in Box3 b) =>
            // Create instead of a load: Grow passes a box whose fields were just written one by one, and a vector load of
            // those can stall on store forwarding
            Encapsulate(ref box, Vector128.Create(b.MinX, b.MinY), Vector128.Create(b.MinZ, b.MaxX), Vector128.Create(b.MaxY, b.MaxZ));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Capsule p, ref Box3 box)
        {
            CapsuleBounds(p, out var minXy, out var minZ, out var maxXy, out var maxZ);
            Encapsulate(ref box, minXy, minZ, maxXy, maxZ);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Aabb p, ref Box3 box)
        {
            ref var b = ref Unsafe.As<Aabb, Box3>(ref Unsafe.AsRef(in p));
            if (All(Vector128.LessThanOrEqual(MinXy(b), MaxXy(b))) && b.MinZ <= b.MaxZ) Union(b, box, out box);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Obb p, ref Box3 box)
        {
            if (!p.IsValid) return;
            ObbBounds(p, out var minXy, out var minZ, out var maxXy, out var maxZ);
            Encapsulate(ref box, minXy, minZ, maxXy, maxZ);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool MayOverlap(in Aabb p, in Box3 box)
        {
            ref var b = ref Unsafe.As<Aabb, Box3>(ref Unsafe.AsRef(in p));
            var minXy = MinXy(b);
            var maxXy = MaxXy(b);
            return All(Touches(minXy, Vector128.Create(b.MinZ), maxXy, Vector128.Create(b.MaxZ), box) & Vector128.LessThanOrEqual(minXy, maxXy)) && b.MinZ <= b.MaxZ;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool MayOverlap(in Capsule p, in Box3 box)
        {
            CapsuleBounds(p, out var minXy, out var minZ, out var maxXy, out var maxZ);
            return All(Touches(minXy, minZ, maxXy, maxZ, box));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool MayOverlap(in Obb p, in Box3 box)
        {
            // not the cheap test first, as in the scalar code: most nodes pass it, and its branch is hard to predict
            ObbBounds(p, out var minXy, out var minZ, out var maxXy, out var maxZ);
            if (!All(Touches(minXy, minZ, maxXy, maxZ, box))) return false;
            var cXy = Vector128.LoadUnsafe(ref Unsafe.As<Obb, double>(ref Unsafe.AsRef(in p)));
            var cZ = Vector128.Create(p.Z);
            var h = Vector128.Create(p.HU + p.HV + p.HW);
            return All(Touches(cXy - h, cZ - h, cXy + h, cZ + h, box));
        }

        /// <summary>The bounds of the two meet; touching counts. Never true for a NaN bound.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool BoundsMeet(in Obb a, in Obb b)
        {
            ObbBounds(a, out var minXyA, out var minZA, out var maxXyA, out var maxZA);
            ObbBounds(b, out var minXyB, out var minZB, out var maxXyB, out var maxZB);
            return All(Vector128.LessThanOrEqual(minXyA, maxXyB) & Vector128.LessThanOrEqual(minXyB, maxXyA) &
                       Vector128.LessThanOrEqual(AdvSimd.Arm64.ZipLow(minZA, minZB), AdvSimd.Arm64.ZipLow(maxZB, maxZA)));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool ContainsPoint(in Box3 box, double x, double y, double z)
        {
            Vector128<double> xy = Vector128.Create(x, y), zz = Vector128.Create(z);
            return All(Touches(xy, zz, xy, zz, box));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static double DistanceSq(in Box3 box, double x, double y, double z)
        {
            var xy = Vector128.Create(x, y);
            var zz = Vector128.Create(z);
            var gapXy = Gap(MinXy(box) - xy, xy - MaxXy(box));
            var gapZ = Gap(Vector128.Create(box.MinZ) - zz, zz - Vector128.Create(box.MaxZ));
            // (x + y) + z, the order of the scalar sum
            return Vector128.Sum(gapXy * gapXy) + (gapZ * gapZ).ToScalar();
        }

        /// <summary>False if an inverse direction is infinite: such an axis needs the scalar parallel-slab test.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool TryRayEnter(in Box3 box, double ox, double oy, double oz, double ix, double iy, double iz, double tMax, out double t)
        {
            // an infinite or NaN sum: at least one is infinite or NaN, or they overflow, which the scalar test handles too
            double sum = ix + iy + iz;
            if (!(sum - sum == 0))
            {
                t = 0;
                return false;
            }
            var oXy = Vector128.Create(ox, oy);
            var iXy = Vector128.Create(ix, iy);
            var t1Xy = (MinXy(box) - oXy) * iXy;
            var t2Xy = (MaxXy(box) - oXy) * iXy;
            var t1Z = Vector128.Create((box.MinZ - oz) * iz);
            var t2Z = Vector128.Create((box.MaxZ - oz) * iz);
            // both from the same comparison, so a NaN in 1 or 2 reaches lo or hi and fails lo <= hi
            var orderXy = Vector128.LessThan(t1Xy, t2Xy);
            var orderZ = Vector128.LessThan(t1Z, t2Z);
            var loXy = Vector128.ConditionalSelect(orderXy, t1Xy, t2Xy);
            var hiXy = Vector128.ConditionalSelect(orderXy, t2Xy, t1Xy);
            var loZ = Vector128.ConditionalSelect(orderZ, t1Z, t2Z);
            var hiZ = Vector128.ConditionalSelect(orderZ, t2Z, t1Z);
            // FMAX and FMIN are safe here: a NaN is a miss below, and FMAX turns -0 into 0
            var enter = AdvSimd.Arm64.Max(AdvSimd.Arm64.Max(loXy, loZ), Vector128<double>.Zero);
            var exit = AdvSimd.Arm64.Min(AdvSimd.Arm64.Min(hiXy, hiZ), Vector128.Create(tMax));
            double tmin = AdvSimd.Arm64.MaxPairwiseScalar(enter).ToScalar();
            var hit = Vector128.LessThanOrEqual(loXy, hiXy) & Vector128.LessThanOrEqual(loZ, hiZ) & Vector128.LessThanOrEqual(Vector128.Create(tmin), exit);
            t = All(hit) ? tmin : double.PositiveInfinity;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void CapsuleBounds(in Capsule p, out Vector128<double> minXy, out Vector128<double> minZ, out Vector128<double> maxXy, out Vector128<double> maxZ)
        {
            ref var first = ref Unsafe.As<Capsule, double>(ref Unsafe.AsRef(in p));
            Vector128<double> aXy = Vector128.LoadUnsafe(ref first), bXy = Vector128.LoadUnsafe(ref first, 4);
            Vector128<double> aZ = Vector128.Create(p.AZ), bZ = Vector128.Create(p.BZ);
            var r = Vector128.Create(p.R < 0 ? -p.R : p.R);
            minXy = Less(aXy, bXy) - r;
            minZ = Less(aZ, bZ) - r;
            maxXy = Greater(aXy, bXy) + r;
            maxZ = Greater(aZ, bZ) + r;
        }

        /// <summary><see cref="Obb.WorldBounds"/>.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void ObbBounds(in Obb p, out Vector128<double> minXy, out Vector128<double> minZ, out Vector128<double> maxXy, out Vector128<double> maxZ)
        {
            ref var first = ref Unsafe.As<Obb, double>(ref Unsafe.AsRef(in p));
            Vector128<double> uXy = Vector128.LoadUnsafe(ref first, 3), vXy = Vector128.LoadUnsafe(ref first, 6);
            Vector128<double> uYz = Vector128.LoadUnsafe(ref first, 4), vYz = Vector128.LoadUnsafe(ref first, 7);
            Vector128<double> uZx = AdvSimd.Arm64.InsertSelectedScalar(Vector128.Create(p.UZ), 1, uXy, 0);
            Vector128<double> vZx = AdvSimd.Arm64.InsertSelectedScalar(Vector128.Create(p.VZ), 1, vXy, 0);
            // W = U x V
            var wXy = uYz * vZx - uZx * vYz;
            var wZ = Vector128.Create(p.UX * p.VY - p.UY * p.VX);
            Vector128<double> hu = Vector128.Create(p.HU), hv = Vector128.Create(p.HV), hw = Vector128.Create(p.HW);
            var eXy = hu * Vector128.Abs(uXy) + hv * Vector128.Abs(vXy) + hw * Vector128.Abs(wXy);
            var eZ = hu * Vector128.Abs(Vector128.Create(p.UZ)) + hv * Vector128.Abs(Vector128.Create(p.VZ)) + hw * Vector128.Abs(wZ);
            var cXy = Vector128.LoadUnsafe(ref first);
            var cZ = Vector128.Create(p.Z);
            minXy = cXy - eXy;
            minZ = cZ - eZ;
            maxXy = cXy + eXy;
            maxZ = cZ + eZ;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void Encapsulate(ref Box3 box, Vector128<double> minXy, Vector128<double> minZ, Vector128<double> maxXy, Vector128<double> maxZ) =>
            Encapsulate(ref box, minXy, AdvSimd.Arm64.ZipLow(minZ, maxXy), AdvSimd.Arm64.ZipHigh(maxXy, maxZ));

        /// <summary>Encapsulates the bounds; NaN bounds are skipped, because the bounds are the first operands.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void Encapsulate(ref Box3 box, Vector128<double> minXy, Vector128<double> minZMaxX, Vector128<double> maxYz) =>
            Store(ref box, Less(minXy, MinXy(box)), LessGreater(minZMaxX, MinZMaxX(box)), Greater(maxYz, MaxYz(box)));

        /// <summary>The closed bounds overlap the box if both lanes are set.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> Touches(Vector128<double> minXy, Vector128<double> minZ, Vector128<double> maxXy, Vector128<double> maxZ, in Box3 box) =>
            Vector128.LessThanOrEqual(minXy, MaxXy(box)) & Vector128.LessThanOrEqual(MinXy(box), maxXy) &
            Vector128.LessThanOrEqual(AdvSimd.Arm64.ZipLow(minZ, Vector128.CreateScalarUnsafe(box.MinZ)),
                                      AdvSimd.Arm64.ZipLow(Vector128.CreateScalarUnsafe(box.MaxZ), maxZ));

        /// <summary>Distance to a slab: below if above 0, else above if above 0, else 0. FMAXNM returns 0 for a NaN; the sign of a zero is lost in the square.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> Gap(Vector128<double> below, Vector128<double> above) =>
            Vector128.ConditionalSelect(Vector128.GreaterThan(below, Vector128<double>.Zero), below, AdvSimd.Arm64.MaxNumber(above, Vector128<double>.Zero));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> Less(Vector128<double> a, Vector128<double> b) => Vector128.ConditionalSelect(Vector128.LessThan(a, b), a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> Greater(Vector128<double> a, Vector128<double> b) => Vector128.ConditionalSelect(Vector128.GreaterThan(a, b), a, b);

        /// <summary><see cref="Less"/> in the lower lane, <see cref="Greater"/> in the upper.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> LessGreater(Vector128<double> a, Vector128<double> b) =>
            Vector128.ConditionalSelect(AdvSimd.Arm64.InsertSelectedScalar(Vector128.LessThan(a, b), 1, Vector128.GreaterThan(a, b), 1), a, b);

        /// <summary>True if both lanes of a comparison are set.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool All(Vector128<double> mask) => AdvSimd.Arm64.MinAcross(mask.AsUInt32()).ToScalar() != 0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void Store(ref Box3 box, Vector128<double> minXy, Vector128<double> minZMaxX, Vector128<double> maxYz)
        {
            ref double first = ref First(box);
            minXy.StoreUnsafe(ref first);
            minZMaxX.StoreUnsafe(ref first, 2);
            maxYz.StoreUnsafe(ref first, 4);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static ref double First(in Box3 b) => ref Unsafe.As<Box3, double>(ref Unsafe.AsRef(in b));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> MinXy(in Box3 b) => Vector128.LoadUnsafe(ref First(b));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> MinZMaxX(in Box3 b) => Vector128.LoadUnsafe(ref First(b), 2);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> MaxXy(in Box3 b) => Vector128.LoadUnsafe(ref First(b), 3);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> MaxYz(in Box3 b) => Vector128.LoadUnsafe(ref First(b), 4);
    }
}
#endif
