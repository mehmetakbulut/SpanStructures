using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>
    /// Pins sphere behaviour bit for bit: tree layouts, hit order and every query result over a scene with negative,
    /// zero, NaN and infinite radii. The expected hashes were produced by the sphere-only code before the trees became
    /// generic, so a change here means sphere results changed.
    /// </summary>
    public class SphereGoldenTests
    {
        private const ulong FlatHash = 0x14DD98C8A60B8DFEUL;
        private const ulong DynamicHash = 0xD3CB3DBB448441B0UL;

        private struct Hasher : IHitVisitor, IPairVisitor
        {
            public ulong H;
            public void Add(ulong v) { H = (H ^ v) * 1099511628211UL; }
            public void Add(double v) => Add((ulong)BitConverter.DoubleToInt64Bits(v));
            public void Add(int v) => Add((ulong)(uint)v);
            public bool Hit(int index) { Add(index); return true; }
            public void Pair(int a, int b) { Add(a); Add(b); }
            public void AddBytes<T>(ReadOnlySpan<T> span) where T : unmanaged
            {
                foreach (var b in MemoryMarshal.AsBytes(span)) Add((ulong)b);
            }
        }

        private static Sphere4[] Scene(int n, int seed)
        {
            var s = BvhTestData.RandomSpheres(n, seed);
            for (int i = 0; i < n; i += 11) s[i].R = -s[i].R;
            for (int i = 5; i < n; i += 13) s[i].R = 0;
            s[7] = new Sphere4(double.NaN, 0, 0, 100);
            s[17] = new Sphere4(0, 0, 0, double.PositiveInfinity);
            s[27] = new Sphere4(double.PositiveInfinity, 1, 2, 100);
            s[37] = new Sphere4(3, 4, 5, double.NaN);
            for (int i = 40; i < 60; i++) s[i] = new Sphere4(1000 * (i % 4), 0, 0, 500); // coincident and tied
            return s;
        }

        [Fact]
        public void FlatSphereBvh_LayoutAndResults_MatchPreGenericCode()
        {
            // Arrange
            var spheres = Scene(3000, 21);
            var queries = BvhTestData.RandomQueries(spheres, 300, 22, minR: -2e4, maxR: 1e5);
            var h = new Hasher { H = 14695981039346656037UL };
            var bvh = new FlatSphereBvh();

            // Act
            bvh.Build(spheres);
            h.AddBytes(bvh.Nodes);
            h.AddBytes(bvh.Primitives);
            h.AddBytes(bvh.LeafToInput);
            foreach (var q in queries)
            {
                bvh.QuerySphere(q.X, q.Y, q.Z, q.R, ref h);
                bvh.QueryPoint(q.PX, q.PY, q.PZ, ref h);
                h.Add(bvh.RayCastClosest(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, double.PositiveInfinity, out var t));
                h.Add(t);
                h.Add(bvh.RayCastClosest(1000, 0, 0, q.DX, q.DY, q.DZ, 5e5, out t));
                h.Add(t);
                h.Add(bvh.Nearest(q.X, q.Y, q.Z, out var d));
                h.Add(d);
            }
            bvh.ForEachOverlappingPair(ref h);
            for (int i = 0; i < spheres.Length; i++) bvh.Set(i, new Sphere4(spheres[i].X + 3e4 * (i % 3), spheres[i].Y, spheres[i].Z, spheres[i].R));
            h.Add(bvh.RefitOrRebuild() ? 1 : 0);
            h.Add(bvh.Degradation);
            h.AddBytes(bvh.Nodes);

            // Assert
            h.H.Should().Be(FlatHash, $"actual 0x{h.H:X16}");
        }

        [Fact]
        public void DynamicSphereTree_LayoutAndResults_MatchPreGenericCode()
        {
            // Arrange
            var spheres = Scene(2000, 31);
            var queries = BvhTestData.RandomQueries(spheres, 200, 32, minR: -2e4, maxR: 1e5);
            var rng = new Random(33);
            var h = new Hasher { H = 14695981039346656037UL };
            var tree = new DynamicSphereTree(16, marginAbsolute: 1500, marginRelative: 0.25);
            var proxies = new List<int>();

            // Act
            for (int i = 0; i < spheres.Length; i++)
            {
                if (double.IsNaN(spheres[i].X) || double.IsNaN(spheres[i].R) || double.IsInfinity(spheres[i].R) || double.IsInfinity(spheres[i].X)) continue;
                proxies.Add(tree.CreateProxy(spheres[i], i));
            }
            for (int step = 0; step < 4000; step++)
            {
                int k = rng.Next(proxies.Count), id = tree.GetUserData(proxies[k]);
                var s = spheres[id];
                s.X += (rng.NextDouble() - 0.5) * 2e4;
                s.R *= 1 + (rng.NextDouble() - 0.5) * 0.2;
                spheres[id] = s;
                h.Add(tree.MoveProxy(proxies[k], s) ? 1 : 0);
                if (step % 10 == 0)
                {
                    tree.DestroyProxy(proxies[k]);
                    proxies[k] = tree.CreateProxy(s, id);
                }
            }
            h.Add(tree.Validate());
            h.Add(tree.Height);
            h.Add(tree.Reinserts);
            foreach (var q in queries)
            {
                tree.QuerySphere(q.X, q.Y, q.Z, q.R, ref h);
                tree.QueryPoint(q.PX, q.PY, q.PZ, ref h);
                h.Add(tree.RayCastClosest(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, double.PositiveInfinity, out var t));
                h.Add(t);
            }

            // Assert
            h.H.Should().Be(DynamicHash, $"actual 0x{h.H:X16}");
        }
    }
}
