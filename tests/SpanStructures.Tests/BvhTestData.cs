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

        private struct Collect : IHitVisitor, IPairVisitor
        {
            public List<int> Hits;
            public List<(int, int)> Pairs;
            public bool Hit(int index) { Hits.Add(index); return true; }
            public void Pair(int a, int b) => Pairs.Add(a < b ? (a, b) : (b, a));
        }

        public static int[] Sphere(FlatSphereBvh bvh, double x, double y, double z, double r)
        {
            var v = new Collect { Hits = new List<int>() };
            bvh.QuerySphere(x, y, z, r, ref v);
            return Sorted(v.Hits);
        }

        public static QueryResults Run(FlatSphereBvh bvh, TestQuery[] queries, bool pairs = true)
        {
            var r = new QueryResults();
            foreach (var q in queries)
            {
                r.SphereHits.Add(Sphere(bvh, q.X, q.Y, q.Z, q.R));
                var v = new Collect { Hits = new List<int>() };
                bvh.QueryPoint(q.PX, q.PY, q.PZ, ref v);
                r.PointHits.Add(Sorted(v.Hits));
                r.ClosestRay.Add(bvh.RayCastClosest(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, double.PositiveInfinity, out var t));
                r.ClosestRayT.Add(t);
                r.Nearest.Add(bvh.Nearest(q.X, q.Y, q.Z, out _));
            }
            if (pairs)
            {
                var pv = new Collect { Pairs = new List<(int, int)>() };
                bvh.ForEachOverlappingPair(ref pv);
                r.Pairs = pv.Pairs.OrderBy(p => p).ToArray();
            }
            return r;
        }

        /// <summary>Dynamic tree queries; the tree's user data must be the index into the oracle's sphere array.</summary>
        public static QueryResults Run(DynamicSphereTree tree, TestQuery[] queries)
        {
            var r = new QueryResults();
            foreach (var q in queries)
            {
                var v = new Collect { Hits = new List<int>() };
                tree.QuerySphere(q.X, q.Y, q.Z, q.R, ref v);
                r.SphereHits.Add(Sorted(v.Hits));
                v = new Collect { Hits = new List<int>() };
                tree.QueryPoint(q.PX, q.PY, q.PZ, ref v);
                r.PointHits.Add(Sorted(v.Hits));
                r.ClosestRay.Add(tree.RayCastClosest(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, double.PositiveInfinity, out var t));
                r.ClosestRayT.Add(t);
            }
            return r;
        }

        /// <summary>Brute-force oracle. Closest ray and nearest pick the lowest index on ties, as the trees do.</summary>
        public static QueryResults BruteForce(Sphere4[] s, TestQuery[] queries, bool pairs = true, bool nearest = true, IList<int> ids = null)
        {
            int Id(int i) => ids == null ? i : ids[i];
            var r = new QueryResults();
            foreach (var q in queries)
            {
                r.SphereHits.Add(Sorted(Enumerable.Range(0, s.Length).Where(i => s[i].OverlapsSphere(q.X, q.Y, q.Z, q.R)).Select(Id)));
                r.PointHits.Add(Sorted(Enumerable.Range(0, s.Length).Where(i => s[i].ContainsPoint(q.PX, q.PY, q.PZ)).Select(Id)));
                int ray = -1;
                double bestT = double.PositiveInfinity;
                for (int i = 0; i < s.Length; i++)
                {
                    double t = s[i].Ray(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);
                    if (t < bestT || (t == bestT && ray >= 0 && Id(i) < ray)) { bestT = t; ray = Id(i); }
                }
                r.ClosestRay.Add(ray);
                r.ClosestRayT.Add(bestT);
                if (nearest)
                {
                    int near = -1;
                    double bestD = double.PositiveInfinity;
                    for (int i = 0; i < s.Length; i++)
                    {
                        double dx = s[i].X - q.X, dy = s[i].Y - q.Y, dz = s[i].Z - q.Z;
                        double d = Math.Sqrt(dx * dx + dy * dy + dz * dz) - s[i].R;
                        if (d < bestD) { bestD = d; near = Id(i); }
                    }
                    r.Nearest.Add(near);
                }
            }
            if (pairs)
            {
                var p = new List<(int, int)>();
                for (int i = 0; i < s.Length; i++)
                    for (int j = i + 1; j < s.Length; j++)
                        if (s[i].OverlapsSphere(s[j].X, s[j].Y, s[j].Z, s[j].R)) p.Add((i, j));
                r.Pairs = p.OrderBy(x => x).ToArray();
            }
            return r;
        }

        public static int[] Sorted(IEnumerable<int> hits) => hits.OrderBy(i => i).ToArray();
    }
}
