using System;
using System.Collections.Generic;
using System.Linq;
using SpanStructures;

namespace SpanStructures.Tests
{
    /// <summary>Query execution, brute-force oracles and contract checks for any primitive type.</summary>
    internal static class PrimitiveHarness<T, TOps> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        private struct Collect : IHitVisitor, IPairVisitor
        {
            public List<int> Hits;
            public List<(int, int)> Pairs;
            public bool Hit(int index) { Hits.Add(index); return true; }
            public void Pair(int a, int b) => Pairs.Add(a < b ? (a, b) : (b, a));
        }

        private struct RejectOdd : IRayFilter
        {
            public bool Accept(int index, double t) => (index & 1) == 0;
        }

        public static int[] Sphere(FlatPrimitiveBvh<T, TOps> bvh, double x, double y, double z, double r)
        {
            var v = new Collect { Hits = new List<int>() };
            bvh.QuerySphere(x, y, z, r, ref v);
            return BvhTestData.Sorted(v.Hits);
        }

        public static QueryResults Run(FlatPrimitiveBvh<T, TOps> bvh, TestQuery[] queries, bool pairs = true)
        {
            var r = new QueryResults();
            foreach (var q in queries)
            {
                r.SphereHits.Add(Sphere(bvh, q.X, q.Y, q.Z, q.R));
                var v = new Collect { Hits = new List<int>() };
                bvh.QueryPoint(q.PX, q.PY, q.PZ, ref v);
                r.PointHits.Add(BvhTestData.Sorted(v.Hits));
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

        /// <summary>The k nearest within <paramref name="maxDistance"/> as (index, distance), nearest first.</summary>
        public static (int, double)[] NearestK(FlatPrimitiveBvh<T, TOps> bvh, double x, double y, double z, int k, double maxDistance)
        {
            var hits = new BvhHit[k];
            int count = bvh.NearestK(x, y, z, hits, maxDistance);
            return hits.Take(count).Select(h => (h.Index, h.Distance)).ToArray();
        }

        /// <summary>
        /// Oracle of NearestK: every primitive with a distance of at most <paramref name="maxDistance"/> that is not +inf,
        /// sorted by distance and then id, cut to <paramref name="k"/>.
        /// </summary>
        public static (int, double)[] BruteForceNearestK(T[] s, double x, double y, double z, int k, double maxDistance, IList<int> ids = null)
        {
            var ops = new TOps();
            var all = new List<(double d, int id)>();
            for (int i = 0; i < s.Length; i++)
            {
                double d = ops.Distance(s[i], x, y, z);
                if (d <= maxDistance && d < double.PositiveInfinity) all.Add((d, ids == null ? i : ids[i]));
            }
            return all.OrderBy(h => h).Take(k).Select(h => (h.id, h.d)).ToArray();
        }

        /// <summary>Dynamic tree queries; the tree's user data must be the index into the oracle's primitive array.</summary>
        public static QueryResults Run(DynamicPrimitiveTree<T, TOps> tree, TestQuery[] queries)
        {
            var r = new QueryResults();
            foreach (var q in queries)
            {
                var v = new Collect { Hits = new List<int>() };
                tree.QuerySphere(q.X, q.Y, q.Z, q.R, ref v);
                r.SphereHits.Add(BvhTestData.Sorted(v.Hits));
                v = new Collect { Hits = new List<int>() };
                tree.QueryPoint(q.PX, q.PY, q.PZ, ref v);
                r.PointHits.Add(BvhTestData.Sorted(v.Hits));
                r.ClosestRay.Add(tree.RayCastClosest(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, double.PositiveInfinity, out var t));
                r.ClosestRayT.Add(t);
                r.Nearest.Add(tree.Nearest(q.X, q.Y, q.Z, out _));
            }
            var pv = new Collect { Pairs = new List<(int, int)>() };
            tree.ForEachOverlappingPair(ref pv);
            r.Pairs = pv.Pairs.OrderBy(p => p).ToArray();
            return r;
        }

        /// <summary>The k nearest proxies within <paramref name="maxDistance"/> as (user data, distance), nearest first.</summary>
        public static (int, double)[] NearestK(DynamicPrimitiveTree<T, TOps> tree, double x, double y, double z, int k, double maxDistance)
        {
            var hits = new BvhHit[k];
            int count = tree.NearestK(x, y, z, hits, maxDistance);
            return hits.Take(count).Select(h => (h.Index, h.Distance)).ToArray();
        }

        /// <summary>
        /// Brute-force oracle over the same predicates. Closest ray and nearest pick the lowest id on ties, as the trees do.
        /// <paramref name="ids"/> gives the id of each primitive, for dynamic trees whose user data is not the array index.
        /// </summary>
        public static QueryResults BruteForce(T[] s, TestQuery[] queries, bool pairs = true, bool nearest = true, IList<int> ids = null)
        {
            var ops = new TOps();
            int Id(int i) => ids == null ? i : ids[i];
            var r = new QueryResults();
            foreach (var q in queries)
            {
                r.SphereHits.Add(BvhTestData.Sorted(Enumerable.Range(0, s.Length).Where(i => ops.OverlapsSphere(s[i], q.X, q.Y, q.Z, q.R)).Select(Id)));
                r.PointHits.Add(BvhTestData.Sorted(Enumerable.Range(0, s.Length).Where(i => ops.ContainsPoint(s[i], q.PX, q.PY, q.PZ)).Select(Id)));
                var ray = new RayQuery(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);
                int hit = -1;
                double bestT = double.PositiveInfinity;
                for (int i = 0; i < s.Length; i++)
                {
                    double t = ops.Ray(s[i], ray);
                    if (t < bestT || (t == bestT && hit >= 0 && Id(i) < hit)) { bestT = t; hit = Id(i); }
                }
                r.ClosestRay.Add(hit);
                r.ClosestRayT.Add(bestT);
                if (nearest)
                {
                    int near = -1;
                    double bestD = double.PositiveInfinity;
                    for (int i = 0; i < s.Length; i++)
                    {
                        double d = ops.Distance(s[i], q.X, q.Y, q.Z);
                        if (d < bestD || (d == bestD && near >= 0 && Id(i) < near)) { bestD = d; near = Id(i); }
                    }
                    r.Nearest.Add(near);
                }
            }
            if (pairs)
            {
                var p = new List<(int, int)>();
                for (int i = 0; i < s.Length; i++)
                    for (int j = i + 1; j < s.Length; j++)
                        if (ops.Overlaps(s[i], s[j])) p.Add(Id(i) < Id(j) ? (Id(i), Id(j)) : (Id(j), Id(i)));
                r.Pairs = p.OrderBy(x => x).ToArray();
            }
            return r;
        }

        /// <summary>
        /// Checks the <see cref="IPrimitiveOps{T}"/> rules on every primitive against every query and returns the
        /// violations. <paramref name="tolerance"/> is an absolute distance below which predicate and distance may
        /// disagree (boundary rounding); <paramref name="scale"/> multiplies every coordinate and length of a primitive;
        /// <paramref name="fatExempt"/> selects primitives whose fat box may be smaller than their bounds.
        /// </summary>
        public static List<string> CheckContract(T[] prims, TestQuery[] queries, double tolerance, Func<T, double, T> scale, Func<T, bool> fatExempt = null)
        {
            var ops = new TOps();
            var errors = new List<string>();
            void Fail(int i, string what) { if (errors.Count < 50) errors.Add($"#{i}: {what}"); }
            const double Slack = FlatBvh.Slack;

            for (int i = 0; i < prims.Length; i++)
            {
                ref readonly var p = ref prims[i];
                var bounds = ops.Bounds(p);
                var grown = Box3.Empty;
                ops.Grow(p, ref grown);
                bool finite = IsFinite(bounds);
                if (finite && !Same(bounds, grown)) Fail(i, "Grow differs from Bounds");
                ops.Centroid(p, out double cx, out double cy, out double cz);
                if (!Bits(cx, ops.Center(p, 0)) || !Bits(cy, ops.Center(p, 1)) || !Bits(cz, ops.Center(p, 2))) Fail(i, "Center differs from Centroid");
                if (finite && !bounds.ContainsPoint(cx, cy, cz)) Fail(i, "centroid outside bounds");
                foreach (var (ma, mr) in new[] { (0.0, 0.0), (10.0, 0.0), (0.0, 0.5), (3.0, 0.25) })
                    if (finite && (fatExempt == null || !fatExempt(p)) && !ops.FatBounds(p, ma, mr).Contains(bounds)) Fail(i, $"FatBounds({ma}, {mr}) misses bounds");

                foreach (var q in queries)
                {
                    bool overlaps = ops.OverlapsSphere(p, q.X, q.Y, q.Z, q.R);
                    double d = ops.Distance(p, q.X, q.Y, q.Z);
                    if (overlaps && !bounds.OverlapsSphere(q.X, q.Y, q.Z, q.R)) Fail(i, "sphere overlap outside bounds");
                    if (!double.IsNaN(d) && Math.Abs(d - q.R) > tolerance && overlaps != d < q.R) Fail(i, $"OverlapsSphere {overlaps} but Distance {d} vs r {q.R}");
                    if (d > 0 && d * Slack < Math.Sqrt(bounds.DistanceSq(q.X, q.Y, q.Z))) Fail(i, "Distance below bounds distance");

                    bool contains = ops.ContainsPoint(p, q.PX, q.PY, q.PZ);
                    double dp = ops.Distance(p, q.PX, q.PY, q.PZ);
                    if (contains && !bounds.ContainsPoint(q.PX, q.PY, q.PZ)) Fail(i, "contained point outside bounds");
                    if (!double.IsNaN(dp) && Math.Abs(dp) > tolerance && contains != dp < 0) Fail(i, $"ContainsPoint {contains} but Distance {dp}");

                    var ray = new RayQuery(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);
                    double t = ops.Ray(p, ray);
                    if (double.IsNaN(t) || t < 0) Fail(i, $"Ray returned {t}");
                    if (t < double.PositiveInfinity)
                    {
                        if (t * Slack < bounds.RayEnter(ray.OX, ray.OY, ray.OZ, ray.IX, ray.IY, ray.IZ, double.PositiveInfinity)) Fail(i, "ray hit before bounds entry");
                        double hd = ops.Distance(p, q.X + t * q.DX, q.Y + t * q.DY, q.Z + t * q.DZ);
                        if (t > 0 && Math.Abs(hd) > tolerance) Fail(i, $"ray hit point at distance {hd} from the surface");
                        if (t == 0 && hd > tolerance) Fail(i, $"ray t = 0 but origin at distance {hd}");
                    }
                    else if (d < -tolerance) Fail(i, "origin inside but ray misses");

                    var s2 = scale(p, 1024);
                    if (ops.OverlapsSphere(s2, q.X * 1024, q.Y * 1024, q.Z * 1024, q.R * 1024) != overlaps) Fail(i, "OverlapsSphere not scale invariant");
                    if (ops.ContainsPoint(s2, q.PX * 1024, q.PY * 1024, q.PZ * 1024) != contains) Fail(i, "ContainsPoint not scale invariant");
                    if (!Bits(ops.Distance(s2, q.X * 1024, q.Y * 1024, q.Z * 1024), d * 1024)) Fail(i, "Distance not scale invariant");
                    if (!Bits(ops.Ray(s2, new RayQuery(q.X * 1024, q.Y * 1024, q.Z * 1024, q.DX, q.DY, q.DZ)), t * 1024)) Fail(i, "Ray not scale invariant");
                }

                for (int j = 0; j < prims.Length; j++)
                {
                    ref readonly var o = ref prims[j];
                    bool ab = ops.Overlaps(p, o);
                    if (ab != ops.Overlaps(o, p)) Fail(i, $"Overlaps not symmetric with #{j}");
                    if (ab && !ops.MayOverlap(p, ops.Bounds(o))) Fail(i, $"overlaps #{j} but MayOverlap rejects its bounds");
                    if (ab != ops.Overlaps(scale(p, 1024), scale(o, 1024))) Fail(i, $"Overlaps with #{j} not scale invariant");
                    var ob = ops.Bounds(o);
                    if (ops.MayOverlap(p, ob) && !ops.MayOverlap(p, Box3.Union(ob, bounds))) Fail(i, "MayOverlap not monotone");
                }
            }
            return errors;
        }

        /// <summary>
        /// Managed bytes allocated by one pass over every core operation (build, refit, all queries, pairs, and dynamic
        /// create, move, query, pairs and destroy) after a warm-up pass. <paramref name="moved"/> replaces each primitive.
        /// </summary>
        public static long AllocatedBytes(T[] s, T[] moved)
        {
            int n = s.Length;
            var ops = new TOps();
            var nodes = new FlatBvhNode[FlatBvh.MaxNodes(n)];
            var prims = new T[n];
            var l2i = new int[n];
            var i2l = new int[n];
            var dnodes = new DynamicTreeNode[2 * n + 2];
            var dprims = new T[2 * n + 2];
            var state = new DynamicTreeState();
            var proxies = new int[n];
            RunEveryCoreOperation(); // JIT warm-up
            long before = GC.GetAllocatedBytesForCurrentThread();
            RunEveryCoreOperation();
            return GC.GetAllocatedBytesForCurrentThread() - before;

            void RunEveryCoreOperation()
            {
                int count = FlatBvh<T, TOps>.Build(s, nodes, prims, l2i, i2l, ref ops);
                var span = nodes.AsSpan(0, count);
                FlatBvh<T, TOps>.Refit(span, prims, ref ops);
                FlatBvh.Degradation(span);
                var c = new CountVisitor();
                var f = new RejectOdd();
                Span<BvhHit> hits = stackalloc BvhHit[8];
                for (int i = 0; i < 100 && i < n; i++)
                {
                    ops.Centroid(s[i], out double x, out double y, out double z);
                    var ray = new RayQuery(x, y, z, 1, 0, 0);
                    FlatBvh<T, TOps>.QuerySphere(span, prims, l2i, x, y, z, 5e4, ref ops, ref c);
                    FlatBvh<T, TOps>.QueryPoint(span, prims, l2i, x, y, z, ref ops, ref c);
                    var volume = new SphereVolume<T, TOps>(x, y, z, 5e4);
                    FlatBvh<T, TOps>.Query(span, prims, l2i, ref volume, ref c);
                    FlatBvh<T, TOps>.RayCastClosest(span, prims, l2i, ray, double.PositiveInfinity, ref ops, out _);
                    FlatBvh<T, TOps>.RayCastAny(span, prims, l2i, ray, double.PositiveInfinity, ref ops);
                    FlatBvh<T, TOps>.RayCastClosest(span, prims, l2i, ray, double.PositiveInfinity, ref ops, ref f, out _);
                    FlatBvh<T, TOps>.Nearest(span, prims, l2i, x, y, z, ref ops, out _);
                    FlatBvh<T, TOps>.Nearest(span, prims, l2i, x, y, z, 5e4, ref ops, out _);
                    FlatBvh<T, TOps>.NearestK(span, prims, l2i, x, y, z, hits, 5e5, ref ops);
                }
                FlatBvh<T, TOps>.ForEachOverlappingPair(span, prims, l2i, ref ops, ref c);
                DynamicTree.Initialize(ref state, dnodes, 1000);
                for (int i = 0; i < n; i++) proxies[i] = DynamicTree<T, TOps>.CreateProxy(ref state, dnodes, dprims, s[i], i, ref ops);
                for (int i = 0; i < n; i++) DynamicTree<T, TOps>.MoveProxy(ref state, dnodes, dprims, proxies[i], moved[i], ref ops);
                for (int i = 0; i < 100 && i < n; i++)
                {
                    ops.Centroid(s[i], out double x, out double y, out double z);
                    DynamicTree<T, TOps>.QuerySphere(state, dnodes, dprims, x, y, z, 5e4, ref ops, ref c);
                    DynamicTree<T, TOps>.QueryPoint(state, dnodes, dprims, x, y, z, ref ops, ref c);
                    var volume = new SphereVolume<T, TOps>(x, y, z, 5e4);
                    DynamicTree<T, TOps>.Query(state, dnodes, dprims, ref volume, ref c);
                    DynamicTree<T, TOps>.RayCastClosest(state, dnodes, dprims, new RayQuery(x, y, z, 0, 1, 0), double.PositiveInfinity, ref ops, out _);
                    DynamicTree<T, TOps>.RayCastAny(state, dnodes, dprims, new RayQuery(x, y, z, 0, 1, 0), double.PositiveInfinity, ref ops);
                    DynamicTree<T, TOps>.RayCastClosest(state, dnodes, dprims, new RayQuery(x, y, z, 0, 1, 0), double.PositiveInfinity, ref ops, ref f, out _);
                    DynamicTree<T, TOps>.Nearest(state, dnodes, dprims, x, y, z, ref ops, out _);
                    DynamicTree<T, TOps>.Nearest(state, dnodes, dprims, x, y, z, 5e4, ref ops, out _);
                    DynamicTree<T, TOps>.NearestK(state, dnodes, dprims, x, y, z, hits, 5e5, ref ops);
                }
                DynamicTree<T, TOps>.ForEachOverlappingPair(state, dnodes, dprims, ref ops, ref c);
                for (int i = 0; i < n; i++) DynamicTree.DestroyProxy(ref state, dnodes, proxies[i]);
            }
        }

        private static bool IsFinite(in Box3 b) =>
            !double.IsNaN(b.MinX + b.MinY + b.MinZ + b.MaxX + b.MaxY + b.MaxZ) && !double.IsInfinity(b.MinX + b.MinY + b.MinZ + b.MaxX + b.MaxY + b.MaxZ);

        private static bool Same(in Box3 a, in Box3 b) =>
            a.MinX == b.MinX && a.MinY == b.MinY && a.MinZ == b.MinZ && a.MaxX == b.MaxX && a.MaxY == b.MaxY && a.MaxZ == b.MaxZ;

        private static bool Bits(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    }
}
