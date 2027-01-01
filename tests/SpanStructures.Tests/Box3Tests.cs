using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>
    /// Compares <see cref="Box3"/> and the box tests of the ops with the scalar formulas below. On the net10.0 build this
    /// covers the vector code of the machine, AVX2 or ARM64; elsewhere the scalar code.
    /// </summary>
    public class Box3Tests
    {
        private const int Cases = 200_000;

        private static readonly double[] Special =
        {
            double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0.0, -0.0, 1, -1, 2, -2,
            double.Epsilon, -double.Epsilon, double.MaxValue, double.MinValue,
        };

        [Fact]
        public void Union_EqualsScalar() => Check((rng, _) =>
        {
            Box3 a = NextBox(rng), b = NextBox(rng);
            return (Bits(Box3.Union(a, b)), Bits(ScalarUnion(a, b)), $"{Text(a)} | {Text(b)}");
        });

        [Fact]
        public void EncapsulateBox_EqualsScalar() => Check((rng, _) =>
        {
            Box3 box = NextBox(rng), b = NextBox(rng), actual = box;
            actual.Encapsulate(b);
            return (Bits(actual), Bits(ScalarUnion(b, box)), $"{Text(box)} | {Text(b)}");
        });

        [Fact]
        public void EncapsulateSphere_EqualsScalar() => Check((rng, _) =>
        {
            Box3 box = NextBox(rng), actual = box;
            var s = new Sphere4(Next(rng), Next(rng), Next(rng), Next(rng));
            actual.Encapsulate(s);
            double r = s.R < 0 ? -s.R : s.R;
            var bounds = new Box3 { MinX = s.X - r, MinY = s.Y - r, MinZ = s.Z - r, MaxX = s.X + r, MaxY = s.Y + r, MaxZ = s.Z + r };
            return (Bits(actual), Bits(ScalarUnion(bounds, box)), $"{Text(box)} | {s.X:R} {s.Y:R} {s.Z:R} {s.R:R}");
        });

        [Fact]
        public void ContainsPoint_EqualsScalar() => Check((rng, _) =>
        {
            var b = NextBox(rng);
            double x = Next(rng), y = Next(rng), z = Next(rng);
            bool expected = x >= b.MinX && x <= b.MaxX && y >= b.MinY && y <= b.MaxY && z >= b.MinZ && z <= b.MaxZ;
            return (Bits(b.ContainsPoint(x, y, z) ? 1 : 0), Bits(expected ? 1 : 0), $"{Text(b)} | {x:R} {y:R} {z:R}");
        });

        [Fact]
        public void DistanceSq_EqualsScalar() => Check((rng, _) =>
        {
            var b = NextBox(rng);
            double x = Next(rng), y = Next(rng), z = Next(rng);
            double expected = 0;
            expected += Square(Gap(x, b.MinX, b.MaxX));
            expected += Square(Gap(y, b.MinY, b.MaxY));
            expected += Square(Gap(z, b.MinZ, b.MaxZ));
            return (Bits(b.DistanceSq(x, y, z)), Bits(expected), $"{Text(b)} | {x:R} {y:R} {z:R}");
        });

        [Fact]
        public void RayEnter_EqualsScalar() => Check((rng, i) =>
        {
            var b = NextBox(rng);
            double ox = Next(rng), oy = Next(rng), oz = Next(rng), ix = 1 / Next(rng), iy = 1 / Next(rng), iz = 1 / Next(rng);
            double tMax = i % 2 == 0 ? double.PositiveInfinity : Next(rng);
            double tmin = 0, tmax = tMax;
            ScalarSlab(b.MinX, b.MaxX, ox, ix, ref tmin, ref tmax);
            ScalarSlab(b.MinY, b.MaxY, oy, iy, ref tmin, ref tmax);
            ScalarSlab(b.MinZ, b.MaxZ, oz, iz, ref tmin, ref tmax);
            double expected = tmax >= tmin ? tmin : double.PositiveInfinity;
            return (Bits(b.RayEnter(ox, oy, oz, ix, iy, iz, tMax)), Bits(expected), $"{Text(b)} | {ox:R} {oy:R} {oz:R} | {ix:R} {iy:R} {iz:R} | {tMax:R}");
        });

        [Fact]
        public void AabbGrow_EqualsScalar() => Check((rng, _) =>
        {
            Box3 box = NextBox(rng), p = NextBox(rng), actual = box;
            var aabb = new Aabb(p.MinX, p.MinY, p.MinZ, p.MaxX, p.MaxY, p.MaxZ);
            new AabbOps().Grow(aabb, ref actual);
            return (Bits(actual), Bits(IsValid(p) ? ScalarUnion(p, box) : box), $"{Text(box)} | {Text(p)}");
        });

        [Fact]
        public void AabbMayOverlap_EqualsScalar() => Check((rng, _) =>
        {
            Box3 box = NextBox(rng), p = NextBox(rng);
            var aabb = new Aabb(p.MinX, p.MinY, p.MinZ, p.MaxX, p.MaxY, p.MaxZ);
            bool expected = ScalarTouches(p, box) && IsValid(p);
            return (Bits(new AabbOps().MayOverlap(aabb, box) ? 1 : 0), Bits(expected ? 1 : 0), $"{Text(box)} | {Text(p)}");
        });

        [Fact]
        public void CapsuleGrow_EqualsScalar() => Check((rng, _) =>
        {
            Box3 box = NextBox(rng), actual = box;
            var p = NextCapsule(rng);
            new CapsuleOps().Grow(p, ref actual);
            return (Bits(actual), Bits(ScalarUnion(ScalarBounds(p), box)), $"{Text(box)} | {Text(p)}");
        });

        [Fact]
        public void CapsuleMayOverlap_EqualsScalar() => Check((rng, _) =>
        {
            var box = NextBox(rng);
            var p = NextCapsule(rng);
            return (Bits(new CapsuleOps().MayOverlap(p, box) ? 1 : 0), Bits(ScalarTouches(ScalarBounds(p), box) ? 1 : 0), $"{Text(box)} | {Text(p)}");
        });

        [Fact]
        public void ObbGrow_EqualsScalar() => Check((rng, _) =>
        {
            Box3 box = NextBox(rng), actual = box;
            var p = NextObb(rng);
            new ObbOps().Grow(p, ref actual);
            return (Bits(actual), Bits(p.IsValid ? ScalarUnion(ScalarBounds(p), box) : box), $"{Text(box)} | {Text(p)}");
        });

        [Fact]
        public void ObbMayOverlap_EqualsScalar() => Check((rng, i) =>
        {
            var box = NextBox(rng);
            var p = NextObb(rng);
            Box3 bounds = ScalarBounds(p);
            if (i % 4 == 0) { box.MinY = bounds.MaxY; box.MaxY = bounds.MaxY + 1; } // touches
            double h = p.HU + p.HV + p.HW;
            var cube = new Box3 { MinX = p.X - h, MinY = p.Y - h, MinZ = p.Z - h, MaxX = p.X + h, MaxY = p.Y + h, MaxZ = p.Z + h };
            bool expected = ScalarTouches(bounds, box) && ScalarTouches(cube, box);
            return (Bits(new ObbOps().MayOverlap(p, box) ? 1 : 0), Bits(expected ? 1 : 0), $"{Text(box)} | {Text(p)}");
        });

        /// <summary>The vector code only rejects pairs early; the scalar test behind it has the same result without it.</summary>
        [Fact]
        public void ObbOverlaps_EqualsScalar() => Check((rng, i) =>
        {
            Obb a = NextObb(rng), b = NextObb(rng);
            if (i % 4 == 0) b = new Obb { X = a.X + a.HU + b.HU, Y = a.Y, Z = a.Z, UX = 1, VY = 1, HU = b.HU, HV = b.HV, HW = b.HW };
            bool expected = a.IsValid && b.IsValid && ScalarTouches(ScalarBounds(a), ScalarBounds(b)) && Obb.EnterEachOther(a, b);
            return (Bits(a.Overlaps(b) ? 1 : 0), Bits(expected ? 1 : 0), $"{Text(a)} | {Text(b)}");
        });

        private static void Check(Func<Random, int, (long[] Actual, long[] Expected, string Input)> run)
        {
            // Arrange
            var rng = new Random(41);
            var mismatches = new List<string>();

            // Act
            for (int i = 0; i < Cases; i++)
            {
                var (actual, expected, input) = run(rng, i);
                if (!actual.SequenceEqual(expected)) mismatches.Add(input);
            }

            // Assert
            mismatches.Should().BeEmpty();
        }

        /// <summary>Mostly ordinary values, so that queries also hit, with a special value in about one of eight.</summary>
        private static double Next(Random rng) => rng.Next(8) == 0 ? Special[rng.Next(Special.Length)] : (rng.NextDouble() - 0.5) * 20;

        /// <summary>One box in four has unordered corners, one in sixteen is empty.</summary>
        private static Box3 NextBox(Random rng)
        {
            if (rng.Next(16) == 0) return Box3.Empty;
            var b = new Box3 { MinX = Next(rng), MinY = Next(rng), MinZ = Next(rng), MaxX = Next(rng), MaxY = Next(rng), MaxZ = Next(rng) };
            if (rng.Next(4) == 0) return b;
            if (b.MinX > b.MaxX) (b.MinX, b.MaxX) = (b.MaxX, b.MinX);
            if (b.MinY > b.MaxY) (b.MinY, b.MaxY) = (b.MaxY, b.MinY);
            if (b.MinZ > b.MaxZ) (b.MinZ, b.MaxZ) = (b.MaxZ, b.MinZ);
            return b;
        }

        private static Box3 ScalarUnion(in Box3 a, in Box3 b) => new Box3
        {
            MinX = a.MinX < b.MinX ? a.MinX : b.MinX, MinY = a.MinY < b.MinY ? a.MinY : b.MinY, MinZ = a.MinZ < b.MinZ ? a.MinZ : b.MinZ,
            MaxX = a.MaxX > b.MaxX ? a.MaxX : b.MaxX, MaxY = a.MaxY > b.MaxY ? a.MaxY : b.MaxY, MaxZ = a.MaxZ > b.MaxZ ? a.MaxZ : b.MaxZ,
        };

        private static Capsule NextCapsule(Random rng) => new Capsule(Next(rng), Next(rng), Next(rng), Next(rng), Next(rng), Next(rng), Next(rng));

        private static Box3 ScalarBounds(in Capsule p)
        {
            double r = p.R < 0 ? -p.R : p.R;
            return new Box3
            {
                MinX = (p.AX < p.BX ? p.AX : p.BX) - r, MinY = (p.AY < p.BY ? p.AY : p.BY) - r, MinZ = (p.AZ < p.BZ ? p.AZ : p.BZ) - r,
                MaxX = (p.AX > p.BX ? p.AX : p.BX) + r, MaxY = (p.AY > p.BY ? p.AY : p.BY) + r, MaxZ = (p.AZ > p.BZ ? p.AZ : p.BZ) + r,
            };
        }

        /// <summary>One box in two has every field ordinary, the others mostly.</summary>
        private static Obb NextObb(Random rng)
        {
            double Ordinary() => (rng.NextDouble() - 0.5) * 20;
            var p = Obb.FromRotation(Ordinary(), Ordinary(), Ordinary(), Ordinary(), Ordinary(), Ordinary(), Ordinary(),
                                     rng.NextDouble() * 5, rng.NextDouble() * 5, rng.NextDouble() * 5);
            if (rng.Next(2) == 0) return p;
            Span<double> fields = MemoryMarshal.Cast<Obb, double>(MemoryMarshal.CreateSpan(ref p, 1));
            for (int i = 0; i < fields.Length; i++) if (rng.Next(6) == 0) fields[i] = Next(rng);
            return p;
        }

        private static Box3 ScalarBounds(in Obb p)
        {
            double wx = p.UY * p.VZ - p.UZ * p.VY, wy = p.UZ * p.VX - p.UX * p.VZ, wz = p.UX * p.VY - p.UY * p.VX;
            double ex = p.HU * Math.Abs(p.UX) + p.HV * Math.Abs(p.VX) + p.HW * Math.Abs(wx);
            double ey = p.HU * Math.Abs(p.UY) + p.HV * Math.Abs(p.VY) + p.HW * Math.Abs(wy);
            double ez = p.HU * Math.Abs(p.UZ) + p.HV * Math.Abs(p.VZ) + p.HW * Math.Abs(wz);
            return new Box3 { MinX = p.X - ex, MinY = p.Y - ey, MinZ = p.Z - ez, MaxX = p.X + ex, MaxY = p.Y + ey, MaxZ = p.Z + ez };
        }

        private static bool IsValid(in Box3 b) => b.MinX <= b.MaxX && b.MinY <= b.MaxY && b.MinZ <= b.MaxZ;

        private static bool ScalarTouches(in Box3 a, in Box3 b) =>
            a.MinX <= b.MaxX && b.MinX <= a.MaxX && a.MinY <= b.MaxY && b.MinY <= a.MaxY && a.MinZ <= b.MaxZ && b.MinZ <= a.MaxZ;

        private static double Gap(double p, double min, double max) => p < min ? min - p : p > max ? p - max : 0;

        private static double Square(double d) => d * d;

        private static void ScalarSlab(double min, double max, double o, double inv, ref double tmin, ref double tmax)
        {
            if (double.IsInfinity(inv))
            {
                if (o < min || o > max) tmin = double.PositiveInfinity;
                return;
            }
            double t1 = (min - o) * inv, t2 = (max - o) * inv;
            double lo = t1 < t2 ? t1 : t2, hi = t1 < t2 ? t2 : t1;
            if (!(lo <= hi)) { tmin = double.PositiveInfinity; return; }
            if (lo > tmin) tmin = lo;
            if (hi < tmax) tmax = hi;
        }

        private static long[] Bits(double d) => new[] { BitConverter.DoubleToInt64Bits(d) };

        private static long[] Bits(in Box3 b) =>
            new[] { b.MinX, b.MinY, b.MinZ, b.MaxX, b.MaxY, b.MaxZ }.Select(BitConverter.DoubleToInt64Bits).ToArray();

        private static string Text(in Capsule p) => $"{p.AX:R} {p.AY:R} {p.AZ:R} {p.BX:R} {p.BY:R} {p.BZ:R} {p.R:R}";

        private static string Text(in Obb p) =>
            $"{p.X:R} {p.Y:R} {p.Z:R} {p.UX:R} {p.UY:R} {p.UZ:R} {p.VX:R} {p.VY:R} {p.VZ:R} {p.HU:R} {p.HV:R} {p.HW:R}";

        private static string Text(in Box3 b) => $"{b.MinX:R} {b.MinY:R} {b.MinZ:R} {b.MaxX:R} {b.MaxY:R} {b.MaxZ:R}";
    }
}
