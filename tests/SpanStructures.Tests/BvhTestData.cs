using System;
using System.Collections.Generic;
using System.Linq;
using SpanStructures;

namespace SpanStructures.Tests
{
    /// <summary>A sphere query, a point query and a ray, generated together.</summary>
    internal readonly struct TestQuery
    {
        public readonly double X, Y, Z, R;
        public readonly double PX, PY, PZ;
        public readonly double DX, DY, DZ;

        public TestQuery(double x, double y, double z, double r, double px, double py, double pz, double dx, double dy, double dz)
        {
            X = x; Y = y; Z = z; R = r; PX = px; PY = py; PZ = pz; DX = dx; DY = dy; DZ = dz;
        }
    }

    /// <summary>Results of running a query set, comparable with FluentAssertions' BeEquivalentTo.</summary>
    internal sealed class QueryResults
    {
        public List<int[]> SphereHits = new List<int[]>();
        public List<int[]> PointHits = new List<int[]>();
        public List<int> ClosestRay = new List<int>();
        public List<double> ClosestRayT = new List<double>();
        public List<int> Nearest = new List<int>();
        public (int, int)[] Pairs = Array.Empty<(int, int)>();
    }

    /// <summary>Scene generation, query execution and brute-force oracles shared by the BVH tests.</summary>
    internal static class BvhTestData
    {
        public const double Side = 1e6;

        public static Sphere4[] RandomSpheres(int n, int seed, double side = Side, double minR = 100, double maxR = 20_000)
        {
            var rng = new Random(seed);
            var s = new Sphere4[n];
            for (int i = 0; i < n; i++)
                s[i] = new Sphere4((rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side,
                    minR + rng.NextDouble() * (maxR - minR));
            return s;
        }

        /// <summary>Random sphere queries and rays across the volume; point queries just inside a random sphere.</summary>
        public static TestQuery[] RandomQueries(Sphere4[] spheres, int count, int seed, double minR = 0, double maxR = 1e5)
        {
            var rng = new Random(seed);
            var q = new TestQuery[count];
            for (int i = 0; i < count; i++)
            {
                double x = (rng.NextDouble() - 0.5) * Side, y = (rng.NextDouble() - 0.5) * Side, z = (rng.NextDouble() - 0.5) * Side;
                double r = minR + rng.NextDouble() * (maxR - minR);
                var o = spheres.Length > 0 ? spheres[rng.Next(spheres.Length)] : new Sphere4(0, 0, 0, 1);
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
                double l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                q[i] = new TestQuery(x, y, z, r, o.X + o.R * 0.3, o.Y, o.Z, dx / l, dy / l, dz / l);
            }
            return q;
        }

        public static int[] Sphere(FlatSphereBvh bvh, double x, double y, double z, double r) =>
            PrimitiveHarness<Sphere4, SphereOps>.Sphere(bvh, x, y, z, r);

        public static QueryResults Run(FlatSphereBvh bvh, TestQuery[] queries, bool pairs = true) =>
            PrimitiveHarness<Sphere4, SphereOps>.Run(bvh, queries, pairs);

        /// <summary>Dynamic tree queries; the tree's user data must be the index into the oracle's sphere array.</summary>
        public static QueryResults Run(DynamicSphereTree tree, TestQuery[] queries) =>
            PrimitiveHarness<Sphere4, SphereOps>.Run(tree, queries);

        /// <summary>Brute-force oracle. Closest ray and nearest pick the lowest index on ties, as the trees do.</summary>
        public static QueryResults BruteForce(Sphere4[] s, TestQuery[] queries, bool pairs = true, bool nearest = true, IList<int> ids = null) =>
            PrimitiveHarness<Sphere4, SphereOps>.BruteForce(s, queries, pairs, nearest, ids);

        public static int[] Sorted(IEnumerable<int> hits) => hits.OrderBy(i => i).ToArray();
    }
}
