#if UNITY_6000_7_OR_NEWER
using System.Runtime.CompilerServices;
using Unity.Burst.Intrinsics;
using Unity.Mathematics;

namespace SpanStructures
{
    /// <summary>
    /// Branch-free versions of the <see cref="Box3"/>, <see cref="AabbOps"/>, <see cref="CapsuleOps"/> and
    /// <see cref="ObbOps"/> methods of the same names, for callers that checked <see cref="IsSupported"/>. Box3.Union has none: its scalar code has no
    /// branches, and Burst vectorizes it better than a double4 version.
    /// The comparisons are those of the scalar code, so operand order matters: a &lt; b ? a : b returns b if either
    /// operand is NaN or both are zero. math.min and math.max treat NaN differently, so they are not equivalent.
    /// </summary>
    internal static class Box3Burst
    {
        /// <summary>
        /// A compile-time constant: true in Burst code for x64 and ARM64, false in managed code, where the branches of the
        /// scalar code are faster.
        /// </summary>
        internal static bool IsSupported
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => X86.Sse2.IsSse2Supported || Arm.Neon.IsNeonSupported;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Encapsulate(ref Box3 box, in Sphere4 s)
        {
            var c = new double4(s.X, s.Y, s.Z, s.Z);
            double4 r = s.R < 0 ? -s.R : s.R;
            Encapsulate(ref box, c - r, c + r);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Encapsulate(ref Box3 box, in Box3 b) => Encapsulate(ref box, Min(b), Max(b));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Capsule p, ref Box3 box)
        {
            CapsuleBounds(p, out var min, out var max);
            Encapsulate(ref box, min, max);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Aabb p, ref Box3 box)
        {
            AabbBounds(p, out var min, out var max);
            if (AllXyz(min <= max)) Encapsulate(ref box, min, max);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Obb p, ref Box3 box)
        {
            if (!p.IsValid) return;
            ObbBounds(p, out var min, out var max);
            Encapsulate(ref box, min, max);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool MayOverlap(in Aabb p, in Box3 box)
        {
            AabbBounds(p, out var min, out var max);
            return AllXyz(Touches(min, max, box) & (min <= max));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool MayOverlap(in Capsule p, in Box3 box)
        {
            CapsuleBounds(p, out var min, out var max);
            return AllXyz(Touches(min, max, box));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool MayOverlap(in Obb p, in Box3 box)
        {
            // not the cheap test first, as in the scalar code: most nodes pass it, and its branch is hard to predict
            ObbBounds(p, out var min, out var max);
            if (!AllXyz(Touches(min, max, box))) return false;
            var c = new double4(p.X, p.Y, p.Z, p.Z);
            double4 h = p.HU + p.HV + p.HW;
            return AllXyz(Touches(c - h, c + h, box));
        }

        /// <summary>The bounds of the two meet; touching counts. Never true for a NaN bound.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool BoundsMeet(in Obb a, in Obb b)
        {
            ObbBounds(a, out var minA, out var maxA);
            ObbBounds(b, out var minB, out var maxB);
            return AllXyz((minA <= maxB) & (minB <= maxA));
        }

        // The query tests below are plain C#, which runs faster than double4. How much of them Burst vectorizes depends on
        // the query and the CPU: most of a closest-ray or nearest query, nothing of RayCastAny on ARM64.

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool ContainsPoint(in Box3 box, double x, double y, double z) =>
            (x >= box.MinX) & (y >= box.MinY) & (z >= box.MinZ) & (x <= box.MaxX) & (y <= box.MaxY) & (z <= box.MaxZ);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static double DistanceSq(in Box3 box, double x, double y, double z)
        {
            double belowX = box.MinX - x, belowY = box.MinY - y, belowZ = box.MinZ - z;
            double aboveX = x - box.MaxX, aboveY = y - box.MaxY, aboveZ = z - box.MaxZ;
            aboveX = aboveX > 0 ? aboveX : 0;
            aboveY = aboveY > 0 ? aboveY : 0;
            aboveZ = aboveZ > 0 ? aboveZ : 0;
            double dx = belowX > 0 ? belowX : aboveX, dy = belowY > 0 ? belowY : aboveY, dz = belowZ > 0 ? belowZ : aboveZ;
            return dx * dx + dy * dy + dz * dz;
        }

        /// <summary>False if an inverse direction is infinite: such an axis needs the scalar parallel-slab test.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool TryRayEnter(in Box3 box, double ox, double oy, double oz, double ix, double iy, double iz, double tMax, out double t)
        {
            t = 0;
            if (double.IsInfinity(ix) | double.IsInfinity(iy) | double.IsInfinity(iz)) return false;
            double x1 = (box.MinX - ox) * ix, y1 = (box.MinY - oy) * iy, z1 = (box.MinZ - oz) * iz;
            double x2 = (box.MaxX - ox) * ix, y2 = (box.MaxY - oy) * iy, z2 = (box.MaxZ - oz) * iz;
            // both from the same comparison, so a NaN in 1 or 2 reaches lo or hi and fails lo <= hi
            double loX = x1 < x2 ? x1 : x2, loY = y1 < y2 ? y1 : y2, loZ = z1 < z2 ? z1 : z2;
            double hiX = x1 < x2 ? x2 : x1, hiY = y1 < y2 ? y2 : y1, hiZ = z1 < z2 ? z2 : z1;
            double tmin = loX > 0 ? loX : 0;
            tmin = loY > tmin ? loY : tmin;
            tmin = loZ > tmin ? loZ : tmin;
            double tmax = hiX < tMax ? hiX : tMax;
            tmax = hiY < tmax ? hiY : tmax;
            tmax = hiZ < tmax ? hiZ : tmax;
            t = (loX <= hiX) & (loY <= hiY) & (loZ <= hiZ) & (tmax >= tmin) ? tmin : double.PositiveInfinity;
            return true;
        }

        /// <summary>Encapsulates the bounds in x, y and z; NaN bounds are skipped.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void Encapsulate(ref Box3 box, double4 min, double4 max)
        {
            double4 boxMin = Min(box), boxMax = Max(box);
            min = math.select(boxMin, min, min < boxMin);
            max = math.select(boxMax, max, max > boxMax);
            box.MinX = min.x; box.MinY = min.y; box.MinZ = min.z;
            box.MaxX = max.x; box.MaxY = max.y; box.MaxZ = max.z;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void AabbBounds(in Aabb p, out double4 min, out double4 max)
        {
            min = new double4(p.MinX, p.MinY, p.MinZ, p.MinZ);
            max = new double4(p.MaxX, p.MaxY, p.MaxZ, p.MaxZ);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void CapsuleBounds(in Capsule p, out double4 min, out double4 max)
        {
            double4 a = new double4(p.AX, p.AY, p.AZ, p.AZ), b = new double4(p.BX, p.BY, p.BZ, p.BZ);
            double4 r = p.R < 0 ? -p.R : p.R;
            min = math.select(b, a, a < b) - r;
            max = math.select(b, a, a > b) + r;
        }

        /// <summary><see cref="Obb.WorldBounds"/>.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void ObbBounds(in Obb p, out double4 min, out double4 max)
        {
            double4 u = new double4(p.UX, p.UY, p.UZ, p.UZ), v = new double4(p.VX, p.VY, p.VZ, p.VZ);
            // W = U x V
            double4 w = new double4(p.UY, p.UZ, p.UX, p.UX) * new double4(p.VZ, p.VX, p.VY, p.VY) -
                        new double4(p.UZ, p.UX, p.UY, p.UY) * new double4(p.VY, p.VZ, p.VX, p.VX);
            double4 c = new double4(p.X, p.Y, p.Z, p.Z), e = p.HU * math.abs(u) + p.HV * math.abs(v) + p.HW * math.abs(w);
            min = c - e;
            max = c + e;
        }

        /// <summary>Per axis: closed overlap of the bounds with the box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool4 Touches(double4 min, double4 max, in Box3 box) => (min <= Max(box)) & (Min(box) <= max);

        // The fourth lane repeats z.

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double4 Min(in Box3 b) => new double4(b.MinX, b.MinY, b.MinZ, b.MinZ);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double4 Max(in Box3 b) => new double4(b.MaxX, b.MaxY, b.MaxZ, b.MaxZ);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool AllXyz(bool4 mask) => math.all(mask.xyz);
    }
}
#endif
