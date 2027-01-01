#if NET7_0_OR_GREATER
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;

namespace SpanStructures
{
    /// <summary>
    /// AVX2 versions of the <see cref="Box3"/>, <see cref="AabbOps"/>, <see cref="CapsuleOps"/> and <see cref="ObbOps"/>
    /// methods of the same names, for callers that checked Avx2.IsSupported.
    /// MINPD(a, b) is a &lt; b ? a : b and MAXPD(a, b) is a &gt; b ? a : b, as in the scalar code: both return b if
    /// either operand is NaN or both are zero. Operand order therefore matters. Vector256.Min and Max propagate NaN and
    /// order the zeros, so they are not equivalent.
    /// </summary>
    internal static class Box3Avx
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Union(in Box3 a, in Box3 b, out Box3 result)
        {
            var a4 = MinXyzMaxX(a);
            var b4 = MinXyzMaxX(b);
            var maxYz = Sse2.Max(MaxYz(a), MaxYz(b));
            Unsafe.SkipInit(out result);
            Avx.Blend(Avx.Min(a4, b4), Avx.Max(a4, b4), 0b1000).StoreUnsafe(ref First(result));
            maxYz.StoreUnsafe(ref First(result), 4);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Encapsulate(ref Box3 box, in Sphere4 s)
        {
            var c = Vector256.LoadUnsafe(ref Unsafe.As<Sphere4, double>(ref Unsafe.AsRef(in s)));
            var r = Avx2.Permute4x64(c, 0b11_11_11_11);
            // negated only below zero, as in the scalar code: clearing the sign bit would change -0
            r = Avx.BlendVariable(r, Avx.Xor(r, Vector256.Create(-0.0)), Avx.CompareLessThan(r, Vector256<double>.Zero));
            Encapsulate(ref box, Avx.Subtract(c, r), Avx.Add(c, r));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Encapsulate(ref Box3 box, in Box3 b)
        {
            // Create instead of a load: Grow passes a box whose fields were just written one by one, and a vector load
            // of those stalls on store forwarding
            var b4 = Vector256.Create(b.MinX, b.MinY, b.MinZ, b.MaxX);
            var box4 = MinXyzMaxX(box);
            // b first: its NaN bounds are skipped
            var maxYz = Sse2.Max(Vector128.Create(b.MaxY, b.MaxZ), MaxYz(box));
            Avx.Blend(Avx.Min(b4, box4), Avx.Max(b4, box4), 0b1000).StoreUnsafe(ref First(box));
            maxYz.StoreUnsafe(ref First(box), 4);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Capsule p, ref Box3 box)
        {
            CapsuleBounds(p, out var min, out var max);
            Encapsulate(ref box, min, max);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Grow(in Aabb p, ref Box3 box)
        {
            ref var b = ref Unsafe.As<Aabb, Box3>(ref Unsafe.AsRef(in p));
            if (AllXyz(Avx.CompareLessThanOrEqual(MinXyzMaxX(b), MaxXyz(b)))) Union(b, box, out box);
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
            ref var b = ref Unsafe.As<Aabb, Box3>(ref Unsafe.AsRef(in p));
            var min = MinXyzMaxX(b);
            var max = MaxXyz(b);
            return AllXyz(Avx.And(Touches(min, max, box), Avx.CompareLessThanOrEqual(min, max)));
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
            var c = Vector256.LoadUnsafe(ref Unsafe.As<Obb, double>(ref Unsafe.AsRef(in p)));
            var h = Vector256.Create(p.HU + p.HV + p.HW);
            return AllXyz(Touches(Avx.Subtract(c, h), Avx.Add(c, h), box));
        }

        /// <summary>The bounds of the two meet; touching counts. Never true for a NaN bound.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool BoundsMeet(in Obb a, in Obb b)
        {
            ObbBounds(a, out var minA, out var maxA);
            ObbBounds(b, out var minB, out var maxB);
            return AllXyz(Avx.And(Avx.CompareLessThanOrEqual(minA, maxB), Avx.CompareLessThanOrEqual(minB, maxA)));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool ContainsPoint(in Box3 box, double x, double y, double z)
        {
            var p = Vector256.Create(x, y, z, z);
            var inside = Avx.And(Avx.CompareGreaterThanOrEqual(p, MinXyzMaxX(box)), Avx.CompareLessThanOrEqual(p, MaxXyz(box)));
            return AllXyz(inside);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static double DistanceSq(in Box3 box, double x, double y, double z)
        {
            var p = Vector256.Create(x, y, z, z);
            var below = Avx.Subtract(MinXyzMaxX(box), p);
            var above = Avx.Max(Avx.Subtract(p, MaxXyz(box)), Vector256<double>.Zero);
            var d = Avx.BlendVariable(above, below, Avx.CompareGreaterThan(below, Vector256<double>.Zero));
            var sq = Avx.Multiply(d, d);
            // (x + y) + z, the order of the scalar sum
            var xy = sq.GetLower();
            return Sse2.AddScalar(Sse2.AddScalar(xy, Sse2.UnpackHigh(xy, xy)), sq.GetUpper()).ToScalar();
        }

        /// <summary>False if an inverse direction is infinite: such an axis needs the scalar parallel-slab test.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool TryRayEnter(in Box3 box, double ox, double oy, double oz, double ix, double iy, double iz, double tMax, out double t)
        {
            var inv = Vector256.Create(ix, iy, iz, 1.0);
            var abs = Avx.AndNot(Vector256.Create(-0.0), inv);
            if (Avx.MoveMask(Avx.CompareEqual(abs, Vector256.Create(double.PositiveInfinity))) != 0)
            {
                t = 0;
                return false;
            }
            var o = Vector256.Create(ox, oy, oz, oz);
            var t1 = Avx.Multiply(Avx.Subtract(MinXyzMaxX(box), o), inv);
            var t2 = Avx.Multiply(Avx.Subtract(MaxXyz(box), o), inv);
            // operands swapped in Max, so a NaN in t1 or t2 reaches lo or hi and fails lo <= hi
            var lo = Avx.Min(t1, t2);
            var hi = Avx.Max(t2, t1);
            var enter = Avx.Max(lo, Vector256<double>.Zero);
            var xy = enter.GetLower();
            var tmin = Sse2.MaxScalar(Sse2.MaxScalar(xy, Sse2.UnpackHigh(xy, xy)), enter.GetUpper());
            var tmax = Avx.Min(hi, Vector256.Create(tMax));
            var hit = Avx.And(Avx.CompareLessThanOrEqual(lo, hi), Avx.CompareGreaterThanOrEqual(tmax, Avx2.BroadcastScalarToVector256(tmin)));
            t = AllXyz(hit) ? tmin.ToScalar() : double.PositiveInfinity;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void CapsuleBounds(in Capsule p, out Vector256<double> min, out Vector256<double> max)
        {
            // AX, AY, AZ, R and BX, BY, BZ, padding; the fourth lanes are ignored
            ref var first = ref Unsafe.As<Capsule, double>(ref Unsafe.AsRef(in p));
            var a = Vector256.LoadUnsafe(ref first);
            var b = Vector256.LoadUnsafe(ref first, 4);
            var r = Vector256.Create(p.R < 0 ? -p.R : p.R);
            min = Avx.Subtract(Avx.Min(a, b), r);
            max = Avx.Add(Avx.Max(a, b), r);
        }

        /// <summary><see cref="Obb.WorldBounds"/> in the X, Y and Z lanes; the fourth lanes are ignored.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void ObbBounds(in Obb p, out Vector256<double> min, out Vector256<double> max)
        {
            // X, Y, Z, UX and UX, UY, UZ, VX and VX, VY, VZ, HU
            ref var first = ref Unsafe.As<Obb, double>(ref Unsafe.AsRef(in p));
            var c = Vector256.LoadUnsafe(ref first);
            var u = Vector256.LoadUnsafe(ref first, 3);
            var v = Vector256.LoadUnsafe(ref first, 6);
            // W = U x V, first as Z, X, Y
            var w = Avx.Subtract(Avx.Multiply(u, Avx2.Permute4x64(v, 0b11_00_10_01)), Avx.Multiply(Avx2.Permute4x64(u, 0b11_00_10_01), v));
            w = Avx2.Permute4x64(w, 0b11_00_10_01);
            var sign = Vector256.Create(-0.0);
            var e = Avx.Add(Avx.Add(Avx.Multiply(Vector256.Create(p.HU), Avx.AndNot(sign, u)), Avx.Multiply(Vector256.Create(p.HV), Avx.AndNot(sign, v))),
                            Avx.Multiply(Vector256.Create(p.HW), Avx.AndNot(sign, w)));
            min = Avx.Subtract(c, e);
            max = Avx.Add(c, e);
        }

        /// <summary>Encapsulates the bounds in the X, Y and Z lanes; NaN bounds are skipped.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void Encapsulate(ref Box3 box, Vector256<double> min, Vector256<double> max)
        {
            var box4 = MinXyzMaxX(box);
            var maxYz = Sse2.Max(Avx2.Permute4x64(max, 0b11_11_10_01).GetLower(), MaxYz(box));
            Avx.Blend(Avx.Min(min, box4), Avx.Max(Avx2.Permute4x64(max, 0b00_00_00_00), box4), 0b1000).StoreUnsafe(ref First(box));
            maxYz.StoreUnsafe(ref First(box), 4);
        }

        /// <summary>Per axis: closed overlap of the bounds with the box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector256<double> Touches(Vector256<double> min, Vector256<double> max, in Box3 box) =>
            Avx.And(Avx.CompareLessThanOrEqual(min, MaxXyz(box)), Avx.CompareLessThanOrEqual(MinXyzMaxX(box), max));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static ref double First(in Box3 b) => ref Unsafe.As<Box3, double>(ref Unsafe.AsRef(in b));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector256<double> MinXyzMaxX(in Box3 b) => Vector256.LoadUnsafe(ref First(b));

        /// <summary>MaxX, MaxY, MaxZ, MaxZ; loads from MinZ on, so it stays inside the box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector256<double> MaxXyz(in Box3 b) => Avx2.Permute4x64(Vector256.LoadUnsafe(ref First(b), 2), 0b11_11_10_01);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Vector128<double> MaxYz(in Box3 b) => Vector128.LoadUnsafe(ref First(b), 4);

        /// <summary>True if the X, Y and Z lanes of a comparison are set; the fourth lane is ignored.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool AllXyz(Vector256<double> mask) => (Avx.MoveMask(mask) & 0b0111) == 0b0111;
    }
}
#endif
