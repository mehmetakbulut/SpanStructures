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
            Console.WriteLine("|      N | Flat build | Flat set+refit | Dynamic move (1 km) | Sphere query | Point query | Closest ray | Nearest |      Pairs |");
            Console.WriteLine("|-------:|-----------:|---------------:|--------------------:|-------------:|------------:|------------:|--------:|-----------:|");
            foreach (var n in new[] { 1_000, 10_000, 100_000 }) Measure(n);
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

        private static void Measure(int n)
        {
            const int Q = 2000;
            var rng = new Random(1);
            double cell = 100_000, side = cell * System.Math.Pow(n, 1.0 / 3);
            var a = new Sphere4[n];
            var b = new Sphere4[n];
            for (int i = 0; i < n; i++)
            {
                a[i] = new Sphere4((rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side, 100 + rng.NextDouble() * 9_900);
                b[i] = a[i];
                b[i].X += (rng.NextDouble() - 0.5) * 2_000;
                b[i].Y += (rng.NextDouble() - 0.5) * 2_000;
            }
            var queries = new Sphere4[Q];
            var rays = new double[Q * 6];
            for (int i = 0; i < Q; i++)
            {
                var c = a[rng.Next(n)];
                queries[i] = new Sphere4(c.X, c.Y, c.Z, cell * (0.5 + rng.NextDouble() * 1.5));
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5, l = System.Math.Sqrt(dx * dx + dy * dy + dz * dz);
                rays[i * 6] = c.X; rays[i * 6 + 1] = c.Y; rays[i * 6 + 2] = c.Z;
                rays[i * 6 + 3] = dx / l; rays[i * 6 + 4] = dy / l; rays[i * 6 + 5] = dz / l;
            }

            var flat = new FlatSphereBvh();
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

            var dyn = new DynamicSphereTree(2 * n + 2, marginAbsolute: 2_000);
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

            Console.WriteLine($"| {n,6} | {Ms(build),10} | {Ms(refit),14} | {Ms(move),19} | {Us(sphere),12} | {Us(point),11} | {Us(ray),11} | {Us(nearest),7} | {Ms(pairs),10} |");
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
