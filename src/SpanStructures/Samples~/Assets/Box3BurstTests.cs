using System;
using SpanStructures;
using NUnit.Framework;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Random = System.Random;

namespace BurstSmokeTest.Tests
{
    /// <summary>
    /// Compares the methods of <see cref="Box3"/> and the box tests of the ops in Burst code, where they take the vector
    /// path, with the same methods in managed code, which takes the scalar path.
    /// </summary>
    public class Box3BurstTests
    {
        private const int Seed = 20261225, Cases = 200_000;
        private bool _wasSynchronous;

        private static readonly double[] Special =
        {
            double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0.0, -0.0, 1, -1, 2, -2,
            double.Epsilon, -double.Epsilon, double.MaxValue, double.MinValue,
        };

        [OneTimeSetUp]
        public void CompileBurstSynchronously()
        {
            Assert.That(BurstCompiler.IsEnabled, Is.True, "Enable Jobs > Burst > Enable Compilation");
            _wasSynchronous = BurstCompiler.Options.EnableBurstCompileSynchronously;
            BurstCompiler.Options.EnableBurstCompileSynchronously = true;
        }

        [OneTimeTearDown]
        public void RestoreBurstOptions() => BurstCompiler.Options.EnableBurstCompileSynchronously = _wasSynchronous;

        [Test]
        public void BoxMethods_InBurstCode_EqualManagedCode()
        {
            // Arrange
            var rng = new Random(Seed);
            var inputs = new NativeArray<BoxInput>(Cases, Allocator.TempJob);
            var burst = new NativeArray<BoxOutput>(Cases, Allocator.TempJob);
            var managed = new NativeArray<BoxOutput>(Cases, Allocator.TempJob);
            var vectorPath = new NativeReference<bool>(Allocator.TempJob);
            try
            {
                for (int i = 0; i < Cases; i++) inputs[i] = NextInput(rng);

                // Act: Execute called directly runs as managed code
                new BoxMethodsJob { Inputs = inputs, Outputs = burst, VectorPath = vectorPath }.Schedule().Complete();
                bool burstPath = vectorPath.Value;
                new BoxMethodsJob { Inputs = inputs, Outputs = managed, VectorPath = vectorPath }.Execute();
                bool managedPath = vectorPath.Value;

                // Assert
                Assert.That(burstPath, Is.True, "the job was not compiled with Burst, or for a CPU without the vector path");
                Assert.That(managedPath, Is.False, "managed code took the vector path");
                int size = UnsafeUtility.SizeOf<BoxOutput>(), fields = size / sizeof(long);
                NativeArray<long> actual = burst.Reinterpret<long>(size), expected = managed.Reinterpret<long>(size);
                for (int i = 0; i < actual.Length; i++)
                    if (actual[i] != expected[i])
                        Assert.Fail($"case {i / fields}, double {i % fields} of {nameof(BoxOutput)}: Burst " +
                                    $"{BitConverter.Int64BitsToDouble(actual[i]):R}, managed {BitConverter.Int64BitsToDouble(expected[i]):R}");
            }
            finally
            {
                inputs.Dispose(); burst.Dispose(); managed.Dispose(); vectorPath.Dispose();
            }
        }

        private static BoxInput NextInput(Random rng) => new BoxInput
        {
            Box = NextBox(rng),
            Other = NextBox(rng),
            Capsule = new Capsule(Next(rng), Next(rng), Next(rng), Next(rng), Next(rng), Next(rng), Next(rng)),
            Sphere = new Sphere4(Next(rng), Next(rng), Next(rng), Next(rng)),
            Ray = new RayQuery(Next(rng), Next(rng), Next(rng), Next(rng), Next(rng), Next(rng)),
            Obb = NextObb(rng),
            OtherObb = NextObb(rng),
            MaxT = rng.Next(2) == 0 ? double.PositiveInfinity : Next(rng),
        };

        /// <summary>In one box in four, one field is replaced.</summary>
        private static Obb NextObb(Random rng)
        {
            double Ordinary() => (rng.NextDouble() - 0.5) * 20;
            var p = Obb.FromRotation(Ordinary(), Ordinary(), Ordinary(), Ordinary(), Ordinary(), Ordinary(), Ordinary(),
                                     rng.NextDouble() * 5, rng.NextDouble() * 5, rng.NextDouble() * 5);
            if (rng.Next(4) != 0) return p;
            switch (rng.Next(5))
            {
                case 0: p.X = Next(rng); break;
                case 1: p.UY = Next(rng); break;
                case 2: p.VZ = Next(rng); break;
                case 3: p.HU = Next(rng); break;
                default: p.HW = Next(rng); break;
            }
            return p;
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
    }

    public struct BoxInput
    {
        public Box3 Box, Other;
        public Capsule Capsule;
        public Obb Obb, OtherObb;
        /// <summary>Also the query point.</summary>
        public Sphere4 Sphere;
        public RayQuery Ray;
        public double MaxT;
    }

    /// <summary>Doubles only, so the test can compare the bits; true is 1.</summary>
    public struct BoxOutput
    {
        public Box3 Union, EncapsulateSphere, EncapsulateBox, AabbGrow, CapsuleGrow, ObbGrow;
        public double ContainsPoint, DistanceSq, RayEnter, AabbMayOverlap, CapsuleMayOverlap, ObbMayOverlap, ObbOverlaps;
    }

    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct BoxMethodsJob : IJob
    {
        [ReadOnly] public NativeArray<BoxInput> Inputs;
        [WriteOnly] public NativeArray<BoxOutput> Outputs;
        /// <summary>Whether the code ran with the condition for the vector path of <see cref="Box3"/>.</summary>
        [WriteOnly] public NativeReference<bool> VectorPath;

        public void Execute()
        {
            VectorPath.Value = X86.Sse2.IsSse2Supported || Arm.Neon.IsNeonSupported;
            for (int i = 0; i < Inputs.Length; i++) Outputs[i] = Run(Inputs[i]);
        }

        public static BoxOutput Run(in BoxInput c)
        {
            var o = new BoxOutput { EncapsulateSphere = c.Box, EncapsulateBox = c.Box, AabbGrow = c.Box, CapsuleGrow = c.Box, ObbGrow = c.Box };
            var aabb = new Aabb(c.Other.MinX, c.Other.MinY, c.Other.MinZ, c.Other.MaxX, c.Other.MaxY, c.Other.MaxZ);
            var aabbOps = new AabbOps();
            var capsuleOps = new CapsuleOps();
            var obbOps = new ObbOps();
            o.Union = Box3.Union(c.Box, c.Other);
            o.EncapsulateSphere.Encapsulate(c.Sphere);
            o.EncapsulateBox.Encapsulate(c.Other);
            aabbOps.Grow(aabb, ref o.AabbGrow);
            capsuleOps.Grow(c.Capsule, ref o.CapsuleGrow);
            obbOps.Grow(c.Obb, ref o.ObbGrow);
            o.ContainsPoint = c.Box.ContainsPoint(c.Sphere.X, c.Sphere.Y, c.Sphere.Z) ? 1 : 0;
            o.DistanceSq = c.Box.DistanceSq(c.Sphere.X, c.Sphere.Y, c.Sphere.Z);
            o.RayEnter = c.Box.RayEnter(c.Ray.OX, c.Ray.OY, c.Ray.OZ, c.Ray.IX, c.Ray.IY, c.Ray.IZ, c.MaxT);
            o.AabbMayOverlap = aabbOps.MayOverlap(aabb, c.Box) ? 1 : 0;
            o.CapsuleMayOverlap = capsuleOps.MayOverlap(c.Capsule, c.Box) ? 1 : 0;
            o.ObbMayOverlap = obbOps.MayOverlap(c.Obb, c.Box) ? 1 : 0;
            o.ObbOverlaps = obbOps.Overlaps(c.Obb, c.OtherObb) ? 1 : 0;
            return o;
        }
    }
}
