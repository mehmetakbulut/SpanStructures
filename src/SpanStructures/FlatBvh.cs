using System;
using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// Node of a <see cref="FlatBvh"/>, 64 bytes. Nodes are stored in depth-first order: the left child of
    /// an interior node i is i + 1 and <see cref="Start"/> holds the right child.
    /// </summary>
    public struct FlatBvhNode
    {
        public Box3 Box;
        /// <summary>Leaf: first primitive slot. Interior: index of the right child.</summary>
        public int Start;
        /// <summary>Leaf: number of primitives (&gt; 0). Interior: 0.</summary>
        public int Count;
        /// <summary>Half surface area at build time; reference for <see cref="FlatBvh.Degradation"/>.</summary>
        public double BuildArea;
    }

    /// <summary>
    /// Linear BVH over spheres, built in bulk with binned SAH. All methods are static, allocation-free and
    /// operate on caller-owned spans, so the same code runs in managed .NET code and inside Burst jobs.
    /// <para>
    /// Storage per tree: nodes (<see cref="MaxNodes"/>), primitives in leaf order, and two index maps
    /// (leafToInput, inputToLeaf) of the input length. Query visitors receive input indices, so callers keep
    /// their own input-ordered payload (entities, ids) alongside.
    /// </para>
    /// <para>
    /// Every method after Build expects <c>nodes</c> to be exactly the built nodes: slice the storage to the
    /// count Build returned. Passing the whole MaxNodes buffer reads uninitialized nodes.
    /// </para>
    /// <para>
    /// Results: sphere, point and pair queries return the same sets regardless of input order. Closest-ray and
    /// nearest queries break ties by the lowest input index, so callers that need identical answers on several
    /// hosts must order their input by a stable key. Sphere queries match when |center distance| &lt; R + r, so a
    /// sphere never matches when R + r &lt;= 0; point and ray queries never match spheres with R &lt;= 0. An infinite
    /// radius covers everything. NaN radii and non-finite coordinates never match and do not break the build.
    /// </para>
    /// </summary>
    public static class FlatBvh
    {
        /// <summary>Depth after which the builder stops evaluating SAH and splits in the middle; bounds the traversal stack.</summary>
        public const int SahDepthLimit = 48;
        /// <summary>Traversal stack size. Tree depth is at most SahDepthLimit + log2(n) + 1.</summary>
        public const int StackSize = 128;
        public const int DefaultLeafSize = 4;
        internal const int Bins = 16;

        public static int MaxNodes(int count) => count <= 1 ? 1 : 2 * count - 1;

        private struct BuildTask
        {
            public int Start, End, Parent, Depth;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Axis(in Sphere4 s, int axis) => axis == 0 ? s.X : axis == 1 ? s.Y : s.Z;

        /// <summary>Bin of a centroid, clamped in floating point first so NaN and out-of-range values never index out of bounds.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static int Bin(double c, double cmin, double scale)
        {
            double f = (c - cmin) * scale;
            return f > 0 ? (f < Bins ? (int)f : Bins - 1) : 0;
        }

        /// <summary>
        /// Builds a tree over <paramref name="input"/>. Writes nodes, leaf-ordered primitives and both index maps.
        /// Returns the node count (0 for empty input). <paramref name="input"/> must not overlap <paramref name="prims"/>.
        /// </summary>
        public static int Build(ReadOnlySpan<Sphere4> input, Span<FlatBvhNode> nodes, Span<Sphere4> prims,
                                Span<int> leafToInput, Span<int> inputToLeaf, int leafSize = DefaultLeafSize)
        {
            int n = input.Length;
            if (n == 0) return 0;
            if (leafSize < 1) leafSize = 1;
            for (int i = 0; i < n; i++) leafToInput[i] = i;

            Span<BuildTask> stack = stackalloc BuildTask[StackSize];
            Span<int> binCount = stackalloc int[Bins];
            Span<Box3> binBox = stackalloc Box3[Bins];
            Span<double> rightCost = stackalloc double[Bins];
            int sp = 0, nodeCount = 0;
            stack[sp++] = new BuildTask { Start = 0, End = n, Parent = -1, Depth = 0 };

            while (sp > 0)
            {
                var task = stack[--sp];
                int me = nodeCount++;
                if (task.Parent >= 0) nodes[task.Parent].Start = me; // right child

                var box = Box3.Empty;
                double cminX = double.PositiveInfinity, cminY = cminX, cminZ = cminX;
                double cmaxX = double.NegativeInfinity, cmaxY = cmaxX, cmaxZ = cmaxX;
                for (int k = task.Start; k < task.End; k++)
                {
                    ref readonly var p = ref input[leafToInput[k]];
                    box.Encapsulate(p);
                    if (p.X < cminX) cminX = p.X; if (p.X > cmaxX) cmaxX = p.X;
                    if (p.Y < cminY) cminY = p.Y; if (p.Y > cmaxY) cmaxY = p.Y;
                    if (p.Z < cminZ) cminZ = p.Z; if (p.Z > cmaxZ) cmaxZ = p.Z;
                }
                nodes[me].Box = box;
                nodes[me].BuildArea = box.HalfArea();

                int count = task.End - task.Start;
                if (count <= leafSize)
                {
                    nodes[me].Start = task.Start;
                    nodes[me].Count = count;
                    continue;
                }
                nodes[me].Count = 0;

                double ex = cmaxX - cminX, ey = cmaxY - cminY, ez = cmaxZ - cminZ;
                int axis = ex >= ey && ex >= ez ? 0 : (ey >= ez ? 1 : 2);
                double cmin = axis == 0 ? cminX : axis == 1 ? cminY : cminZ;
                double extent = axis == 0 ? ex : axis == 1 ? ey : ez;

                int split = (task.Start + task.End) >> 1;
                if (extent > 0 && extent < double.PositiveInfinity && task.Depth < SahDepthLimit)
                {
                    for (int b = 0; b < Bins; b++) { binCount[b] = 0; binBox[b] = Box3.Empty; }
                    double scale = Bins / extent * 0.999999;
                    for (int k = task.Start; k < task.End; k++)
                    {
                        ref readonly var p = ref input[leafToInput[k]];
                        int b = Bin(Axis(p, axis), cmin, scale);
                        binCount[b]++;
                        binBox[b].Encapsulate(p);
                    }
                    var acc = Box3.Empty;
                    int accN = 0;
                    for (int b = Bins - 1; b > 0; b--)
                    {
                        acc = Box3.Union(acc, binBox[b]);
                        accN += binCount[b];
                        rightCost[b] = accN == 0 ? 0 : acc.HalfArea() * accN;
                    }
                    acc = Box3.Empty;
                    accN = 0;
                    double best = double.PositiveInfinity;
                    int bestBin = -1;
                    for (int b = 0; b < Bins - 1; b++)
                    {
                        acc = Box3.Union(acc, binBox[b]);
                        accN += binCount[b];
                        if (accN == 0 || accN == count) continue;
                        double cost = acc.HalfArea() * accN + rightCost[b + 1];
                        if (cost < best) { best = cost; bestBin = b + 1; }
                    }
                    if (bestBin < 0)
                    {
                        // every split had infinite cost (an unbounded sphere is present): split at the median bin so
                        // the partition stays spatial instead of halving the index range arbitrarily
                        int half = count / 2;
                        accN = 0;
                        for (int b = 0; b < Bins - 1 && bestBin < 0; b++)
                        {
                            accN += binCount[b];
                            if (accN >= half && accN > 0 && accN < count) bestBin = b + 1;
                        }
                    }
                    if (bestBin > 0)
                    {
                        int lo = task.Start, hi = task.End - 1;
                        while (lo <= hi)
                        {
                            if (Bin(Axis(input[leafToInput[lo]], axis), cmin, scale) < bestBin) lo++;
                            else { int t = leafToInput[lo]; leafToInput[lo] = leafToInput[hi]; leafToInput[hi] = t; hi--; }
                        }
                        if (lo > task.Start && lo < task.End) split = lo;
                    }
                }

                // right first so that left is popped next and receives index me + 1
                stack[sp++] = new BuildTask { Start = split, End = task.End, Parent = me, Depth = task.Depth + 1 };
                stack[sp++] = new BuildTask { Start = task.Start, End = split, Parent = -1, Depth = task.Depth + 1 };
            }

            for (int k = 0; k < n; k++)
            {
                int src = leafToInput[k];
                prims[k] = input[src];
                inputToLeaf[src] = k;
            }
            return nodeCount;
        }

        /// <summary>Recomputes every box bottom-up in O(n) after primitives changed in place.</summary>
        public static void Refit(Span<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims)
        {
            for (int i = nodes.Length - 1; i >= 0; i--)
            {
                ref var n = ref nodes[i];
                if (n.Count > 0)
                {
                    var b = Box3.Empty;
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++) b.Encapsulate(prims[k]);
                    n.Box = b;
                }
                else n.Box = Box3.Union(nodes[i + 1].Box, nodes[n.Start].Box);
            }
        }

        /// <summary>Leaf-weighted SAH cost relative to the root; compare against the value after Build to decide when to rebuild.</summary>
        public static double SahCost(ReadOnlySpan<FlatBvhNode> nodes)
        {
            if (nodes.Length == 0) return 0;
            double root = nodes[0].Box.HalfArea();
            if (root <= 0) return 0;
            double sum = 0;
            for (int i = 0; i < nodes.Length; i++) sum += nodes[i].Box.HalfArea() * (nodes[i].Count > 0 ? nodes[i].Count : 1);
            return sum / root;
        }

        /// <summary>
        /// Mean ratio of each node's current half area to its half area at build time (1 right after Build).
        /// Unlike <see cref="SahCost"/> it is not dominated by the root, so it also detects decay inside clusters
        /// that are small compared to the whole scene. Nodes with a zero or non-finite reference are ignored.
        /// </summary>
        public static double Degradation(ReadOnlySpan<FlatBvhNode> nodes)
        {
            double sum = 0;
            int count = 0;
            for (int i = 0; i < nodes.Length; i++)
            {
                double b = nodes[i].BuildArea, c = nodes[i].Box.HalfArea();
                if (b > 0 && b < double.PositiveInfinity && c < double.PositiveInfinity)
                {
                    sum += c / b;
                    count++;
                }
            }
            return count == 0 ? 1 : sum / count;
        }

        /// <summary>Visits every primitive whose sphere overlaps the query sphere (strict).</summary>
        public static void QuerySphere<TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                           double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (nodes.Length == 0) return;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0, i = 0;
            while (true)
            {
                ref readonly var n = ref nodes[i];
                if (n.Box.OverlapsSphere(x, y, z, r))
                {
                    if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                        if (prims[k].OverlapsSphere(x, y, z, r) && !visitor.Hit(leafToInput[k])) return;
                }
                if (sp == 0) return;
                i = stack[--sp];
            }
        }

        /// <summary>Visits every primitive whose sphere strictly contains the point.</summary>
        public static void QueryPoint<TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                          double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (nodes.Length == 0) return;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0, i = 0;
            while (true)
            {
                ref readonly var n = ref nodes[i];
                if (n.Box.ContainsPoint(x, y, z))
                {
                    if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                        if (prims[k].ContainsPoint(x, y, z) && !visitor.Hit(leafToInput[k])) return;
                }
                if (sp == 0) return;
                i = stack[--sp];
            }
        }

        /// <summary>Closest hit along a normalized ray within maxT, front-to-back with early-out. Returns the input index or -1.</summary>
        public static int RayCastClosest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                         double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT)
        {
            hitT = maxT;
            int best = -1;
            if (nodes.Length == 0) return best;
            double ix = 1 / dx, iy = 1 / dy, iz = 1 / dz;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            if (nodes[0].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT) < double.PositiveInfinity) stack[sp++] = 0;
            while (sp > 0)
            {
                int i = stack[--sp];
                ref readonly var n = ref nodes[i];
                if (n.Count > 0)
                {
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double t = prims[k].Ray(ox, oy, oz, dx, dy, dz);
                        int idx = leafToInput[k];
                        if (t < hitT || (t == hitT && best >= 0 && idx < best)) { hitT = t; best = idx; }
                    }
                    continue;
                }
                // RayEnter returns +inf for misses and for entries beyond hitT; entries equal to hitT are kept for tie-breaking
                int l = i + 1, rr = n.Start;
                double tl = nodes[l].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT);
                double tr = nodes[rr].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT);
                bool hl = tl < double.PositiveInfinity, hr = tr < double.PositiveInfinity;
                if (tl <= tr)
                {
                    if (hr) stack[sp++] = rr;
                    if (hl) stack[sp++] = l;
                }
                else
                {
                    if (hl) stack[sp++] = l;
                    if (hr) stack[sp++] = rr;
                }
            }
            return best;
        }

        /// <summary>Primitive with the nearest surface to the point (negative distance when inside). Returns the input index or -1.</summary>
        public static int Nearest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                  double x, double y, double z, out double distance)
        {
            distance = double.PositiveInfinity;
            int best = -1;
            if (nodes.Length == 0) return best;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = 0;
            double boundSq = double.PositiveInfinity;
            while (sp > 0)
            {
                int i = stack[--sp];
                ref readonly var n = ref nodes[i];
                if (n.Box.DistanceSq(x, y, z) > boundSq) continue;
                if (n.Count > 0)
                {
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double dx = prims[k].X - x, dy = prims[k].Y - y, dz = prims[k].Z - z;
                        double d = System.Math.Sqrt(dx * dx + dy * dy + dz * dz) - prims[k].R;
                        int idx = leafToInput[k];
                        if (d < distance || (d == distance && idx < best))
                        {
                            distance = d;
                            best = idx;
                            double b = d > 0 ? d : 0;
                            boundSq = b * b;
                        }
                    }
                    continue;
                }
                int l = i + 1, r = n.Start;
                double dl = nodes[l].Box.DistanceSq(x, y, z), dr = nodes[r].Box.DistanceSq(x, y, z);
                if (dl <= dr) { stack[sp++] = r; stack[sp++] = l; }
                else { stack[sp++] = l; stack[sp++] = r; }
            }
            return best;
        }

        /// <summary>Every overlapping pair of primitives, each reported once (broad phase).</summary>
        public static void ForEachOverlappingPair<TP>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                                      ref TP pairs) where TP : struct, IPairVisitor
        {
            if (nodes.Length == 0) return;
            Span<int> stack = stackalloc int[StackSize];
            for (int a = 0; a < prims.Length; a++)
            {
                var pa = prims[a];
                int sp = 0, i = 0;
                while (true)
                {
                    ref readonly var n = ref nodes[i];
                    if (n.Box.OverlapsSphere(pa.X, pa.Y, pa.Z, pa.R))
                    {
                        if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                        int k = n.Start > a + 1 ? n.Start : a + 1;
                        for (int e = n.Start + n.Count; k < e; k++)
                            if (prims[k].OverlapsSphere(pa.X, pa.Y, pa.Z, pa.R)) pairs.Pair(leafToInput[a], leafToInput[k]);
                    }
                    if (sp == 0) break;
                    i = stack[--sp];
                }
            }
        }
    }
}
