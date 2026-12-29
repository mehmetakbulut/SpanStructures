using System;
using System.Runtime.CompilerServices;
using BenchmarkDotNet.Attributes;

namespace SpanStructures.Benchmarks
{
    /// <summary>A ray as a cast: the ray's two tests behind <see cref="ICastQuery{T}"/>, to measure what the cast traversal costs a ray.</summary>
    public struct RayAsCast<T, TOps> : ICastQuery<T> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        public RayQuery Ray;
        public TOps Ops;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Enter(in Box3 nodeBox, double tMax) => nodeBox.RayEnter(Ray.OX, Ray.OY, Ray.OZ, Ray.IX, Ray.IY, Ray.IZ, tMax);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Hit(in T item) => Ops.Ray(item, Ray);
    }

    /// <summary>
    /// Ray casts and sphere casts on the flat tree of <see cref="PrimitiveBenchmarks{T, TOps, TGen}"/>, with a scene
    /// and rays made the same way. <c>RayThroughCast*</c> sends the rays through the cast traversal. The sphere casts use the rays
    /// as paths, with a radius of 2 km. Each reports the time of one query. The classes below name the primitive types.
    /// </summary>
    [MemoryDiagnoser]
    public abstract class CastBenchmarks<T, TOps, TGen, TCast>
        where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TGen : struct, IPrimitiveGenerator<T>
        where TCast : struct, ICastQuery<T>
    {
        public const int Queries = 2000;
        private const double Cell = 100_000, Radius = 2_000;

        [Params(1_000, 10_000, 100_000)]
        public int N;

        private RayQuery[] _rays = null!;
        private FlatPrimitiveBvh<T, TOps> _built = null!;

        /// <summary>TCast is SphereCast, which implements ICastQuery of every built-in primitive; a generic T cannot state that.</summary>
        private static TCast Sphere(in RayQuery ray)
        {
            var cast = new SphereCast(ray, Radius);
            return Unsafe.As<SphereCast, TCast>(ref cast);
        }

        [GlobalSetup]
        public void Setup()
        {
            var rng = new Random(1);
            var gen = new TGen();
            double side = Cell * Math.Pow(N, 1.0 / 3);
            var items = new T[N];
            for (int i = 0; i < N; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side, size = 100 + rng.NextDouble() * 9_900;
                items[i] = gen.Make(rng, x, y, z, size);
            }
            _rays = new RayQuery[Queries];
            for (int i = 0; i < Queries; i++)
            {
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5, l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                _rays[i] = new RayQuery((rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side, dx / l, dy / l, dz / l);
            }
            _built = new FlatPrimitiveBvh<T, TOps>();
            _built.Build(items);
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long RayCastClosest()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++) sink += _built.RayCastClosest(_rays[i], double.PositiveInfinity, out _);
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long RayThroughCastClosest()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
            {
                var cast = new RayAsCast<T, TOps> { Ray = _rays[i] };
                sink += _built.CastClosest(ref cast, double.PositiveInfinity, out _);
            }
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long RayCastAny()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
                if (_built.RayCastAny(_rays[i], double.PositiveInfinity)) sink++;
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long RayThroughCastAny()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
            {
                var cast = new RayAsCast<T, TOps> { Ray = _rays[i] };
                if (_built.CastAny(ref cast, double.PositiveInfinity)) sink++;
            }
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long SphereCastClosest()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
            {
                TCast cast = Sphere(_rays[i]);
                sink += _built.CastClosest(ref cast, double.PositiveInfinity, out _);
            }
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long SphereCastAny()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
            {
                TCast cast = Sphere(_rays[i]);
                if (_built.CastAny(ref cast, double.PositiveInfinity)) sink++;
            }
            return sink;
        }
    }

    public class Sphere4CastBenchmarks : CastBenchmarks<Sphere4, SphereOps, SphereGenerator, SphereCast> { }

    public class AabbCastBenchmarks : CastBenchmarks<Aabb, AabbOps, AabbGenerator, SphereCast> { }

    public class CapsuleCastBenchmarks : CastBenchmarks<Capsule, CapsuleOps, CapsuleGenerator, SphereCast> { }

    public class TriangleCastBenchmarks : CastBenchmarks<Triangle, TriangleOps, TriangleGenerator, SphereCast> { }

    public class ShapeCastBenchmarks : CastBenchmarks<Shape, ShapeOps, SphereAsShapeGenerator, SphereCast> { }
}
