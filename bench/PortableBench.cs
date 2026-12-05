using System;
using System.Diagnostics;
using SpanStructures;

namespace SpanStructures.Benchmarks
{
    /// <summary>
    /// Stopwatch harness that depends only on the BCL and the BVH core, so the identical source runs
    /// on CoreCLR and on Mono (Unity's managed runtime for code that Burst does not compile).
    /// CoreCLR: dotnet run -c Release --project bench. Mono: bench/Mono/run-mono.sh.
    /// </summary>
    public static class PortableBench
    {
        /// <summary>Keeps query results observable so they cannot be optimized away.</summary>
        public static long Sink;

        public static void Run()
        {
            Console.WriteLine($"runtime: {RuntimeName()}");
            Console.WriteLine("| Primitive |      N | Flat build | Flat set+refit | Dynamic move (1 km) | Sphere query | Point query | Closest ray | Nearest |      Pairs |");
            Console.WriteLine("|:----------|-------:|-----------:|---------------:|--------------------:|-------------:|------------:|------------:|--------:|-----------:|");
            foreach (var n in new[] { 1_000, 10_000, 100_000 })
                Measure<Sphere4, SphereOps>("Sphere4", n, (rng, x, y, z, s) => new Sphere4(x, y, z, s),
                    (p, dx, dy) => new Sphere4(p.X + dx, p.Y + dy, p.Z, p.R));
            foreach (var n in new[] { 1_000, 10_000, 100_000 })
                Measure<Aabb, AabbOps>("Aabb", n, (rng, x, y, z, s) =>
                    {
                        double hx = s * (0.5 + rng.NextDouble()), hy = s * (0.5 + rng.NextDouble()), hz = s * (0.5 + rng.NextDouble());
                        return new Aabb(x - hx, y - hy, z - hz, x + hx, y + hy, z + hz);
                    },
                    (p, dx, dy) => new Aabb(p.MinX + dx, p.MinY + dy, p.MinZ, p.MaxX + dx, p.MaxY + dy, p.MaxZ));
            foreach (var n in new[] { 1_000, 10_000, 100_000 })
                Measure<Capsule, CapsuleOps>("Capsule", n, (rng, x, y, z, s) =>
                    {
                        double ux = rng.NextDouble() - 0.5, uy = rng.NextDouble() - 0.5, uz = rng.NextDouble() - 0.5;
                        double h = s / System.Math.Sqrt(ux * ux + uy * uy + uz * uz);
                        return new Capsule(x - ux * h, y - uy * h, z - uz * h, x + ux * h, y + uy * h, z + uz * h, 0.25 * s);
                    },
                    (p, dx, dy) => new Capsule(p.AX + dx, p.AY + dy, p.AZ, p.BX + dx, p.BY + dy, p.BZ, p.R));
            foreach (var n in new[] { 1_000, 10_000, 100_000 })
                Measure<Triangle, TriangleOps>("Triangle", n, (rng, x, y, z, s) =>
                    {
                        double R() => (rng.NextDouble() - 0.5) * 2 * s;
                        return new Triangle(x + R(), y + R(), z + R(), x + R(), y + R(), z + R(), x + R(), y + R(), z + R());
                    },
                    (p, dx, dy) => new Triangle(p.AX + dx, p.AY + dy, p.AZ, p.BX + dx, p.BY + dy, p.BZ, p.CX + dx, p.CY + dy, p.CZ));
        }

        private static string RuntimeName()
        {
            var mono = Type.GetType("Mono.Runtime");
            if (mono != null)
            {
                var m = mono.GetMethod("GetDisplayName", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static);
                return "Mono " + (m != null ? m.Invoke(null, null) : "");
            }
            var fx = System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription;
            return Type.GetType("Mono.RuntimeStructs") != null ? fx + " (Mono runtime)" : fx + " (CoreCLR)";
        }

        /// <summary>
        /// Measures one primitive type. <paramref name="make"/> builds a primitive around a center with a size from
        /// 100 to 10,000 (a sphere's radius); <paramref name="shift"/> moves one by (dx, dy, 0).
        /// </summary>
        private static void Measure<T, TOps>(string name, int n, Func<Random, double, double, double, double, T> make, Func<T, double, double, T> shift)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            const int Q = 2000;
            var rng = new Random(1);
            var ops = new TOps();
            double cell = 100_000, side = cell * System.Math.Pow(n, 1.0 / 3);
            var a = new T[n];
            var b = new T[n];
            for (int i = 0; i < n; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side, size = 100 + rng.NextDouble() * 9_900;
                a[i] = make(rng, x, y, z, size);
                double dx = (rng.NextDouble() - 0.5) * 2_000;
                b[i] = shift(a[i], dx, (rng.NextDouble() - 0.5) * 2_000);
            }
            var queries = new Sphere4[Q];
            var rays = new double[Q * 6];
            for (int i = 0; i < Q; i++)
            {
                ops.Centroid(a[rng.Next(n)], out double cx, out double cy, out double cz);
                var c = new Sphere4(cx, cy, cz, 0);
                queries[i] = new Sphere4(c.X, c.Y, c.Z, cell * (0.5 + rng.NextDouble() * 1.5));
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5, l = System.Math.Sqrt(dx * dx + dy * dy + dz * dz);
                rays[i * 6] = c.X; rays[i * 6 + 1] = c.Y; rays[i * 6 + 2] = c.Z;
                rays[i * 6 + 3] = dx / l; rays[i * 6 + 4] = dy / l; rays[i * 6 + 5] = dz / l;
            }

            var flat = new FlatPrimitiveBvh<T, TOps>();
            double build = Time(() => flat.Build(a), 1);

            bool flip = false;
            double refit = Time(() =>
            {
                flip = !flip;
                var src = flip ? b : a;
                for (int i = 0; i < n; i++) flat.Set(i, src[i]);
                flat.Refit();
            }, 1);
            flat.Build(a);

            var dyn = new DynamicPrimitiveTree<T, TOps>(2 * n + 2, marginAbsolute: 2_000);
            var proxies = new int[n];
            for (int i = 0; i < n; i++) proxies[i] = dyn.CreateProxy(a[i], i);
            flip = false;
            double move = Time(() =>
            {
                flip = !flip;
                var src = flip ? b : a;
                for (int i = 0; i < n; i++) dyn.MoveProxy(proxies[i], src[i]);
            }, 1);

            long sink = 0;
            double sphere = Time(() =>
            {
                for (int i = 0; i < Q; i++)
                {
                    var v = new CountVisitor();
                    flat.QuerySphere(queries[i].X, queries[i].Y, queries[i].Z, queries[i].R, ref v);
                    sink += v.Count;
                }
            }, Q);
            double point = Time(() =>
            {
                for (int i = 0; i < Q; i++)
                {
                    var v = new CountVisitor();
                    flat.QueryPoint(rays[i * 6], rays[i * 6 + 1], rays[i * 6 + 2], ref v);
                    sink += v.Count;
                }
            }, Q);
            double ray = Time(() =>
            {
                for (int i = 0; i < Q; i++)
                    sink += flat.RayCastClosest(rays[i * 6], rays[i * 6 + 1], rays[i * 6 + 2], rays[i * 6 + 3], rays[i * 6 + 4], rays[i * 6 + 5], double.PositiveInfinity, out _);
            }, Q);
            double nearest = Time(() =>
            {
                for (int i = 0; i < Q; i++) sink += flat.Nearest(queries[i].X, queries[i].Y, queries[i].Z, out _);
            }, Q);
            double pairs = Time(() =>
            {
                var v = new CountVisitor();
                flat.ForEachOverlappingPair(ref v);
                sink += v.Count;
            }, 1);

            Console.WriteLine($"| {name,-9} | {n,6} | {Ms(build),10} | {Ms(refit),14} | {Ms(move),19} | {Us(sphere),12} | {Us(point),11} | {Us(ray),11} | {Us(nearest),7} | {Ms(pairs),10} |");
            Sink += sink;
        }

        private static string Ms(double seconds) => (seconds * 1e3).ToString("F2") + " ms";
        private static string Us(double seconds) => (seconds * 1e6).ToString("F2") + " µs";

        /// <summary>Best of 9 runs after 2 warm-ups, divided by ops.</summary>
        private static double Time(Action action, int ops)
        {
            action();
            action();
            double best = double.MaxValue;
            for (int r = 0; r < 9; r++)
            {
                var sw = Stopwatch.StartNew();
                action();
                sw.Stop();
                best = System.Math.Min(best, sw.Elapsed.TotalSeconds / ops);
            }
            return best;
        }
    }
}
