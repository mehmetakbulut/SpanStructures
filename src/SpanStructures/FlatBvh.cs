using System;
using System.Runtime.CompilerServices;
#if NET7_0_OR_GREATER
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
#endif

namespace SpanStructures
{
    /// <summary>
    /// Node of a <see cref="FlatBvh"/>, 64 bytes. Nodes are stored in depth-first order: the left child of
    /// an interior node i is i + 1 and <see cref="Start"/> holds the right child.
    /// </summary>
    public struct FlatBvhNode
    {
        /// <summary>Bounds of the primitives below the node; <see cref="Box3.Empty"/> if none of them has any.</summary>
        public Box3 Box;
        /// <summary>Leaf: first primitive slot. Interior: index of the right child.</summary>
        public int Start;
        /// <summary>Leaf: number of primitives (&gt; 0). Interior: 0.</summary>
        public int Count;
        /// <summary>Half surface area at build time; reference for <see cref="FlatBvh.Degradation"/>.</summary>
        public double BuildArea;
    }

    /// <summary>
    /// Constants, metrics and the <see cref="Sphere4"/> overloads of <see cref="FlatBvh{T, TOps}"/>.
    /// <para>
    /// Linear BVH built in bulk with binned SAH. All methods are static, allocation-free and
    /// operate on caller-owned spans, so the same code runs in managed .NET code and inside Burst jobs.
    /// </para>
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
        internal const int SahDepthLimit = 48;
        /// <summary>Traversal stack size. Tree depth is at most SahDepthLimit + log2(n) + 1.</summary>
        internal const int StackSize = 128;
        /// <summary>Default maximum number of primitives per leaf.</summary>
        public const int DefaultLeafSize = 4;
        /// <summary>Default <see cref="Degradation"/> above which the owners' RefitOrRebuild and Update rebuild.</summary>
        public const double DefaultRebuildThreshold = 1.5;
        internal const int Bins = 16;
        /// <summary>
        /// Relative widening (1 + 2^-40) of the distance bounds QuerySphere, RayCastClosest, RayCastAny and Nearest prune nodes with,
        /// in <see cref="FlatBvh{T, TOps}"/> and <see cref="DynamicTree{T, TOps}"/>. Covers the rounding between a
        /// primitive's exact test and its box test, so no match is dropped and ties still resolve to the lowest index.
        /// Query results depend on this value, so it stays fixed across versions.
        /// </summary>
        public const double Slack = 1.0 + 1.0 / (1L << 40);

        /// <summary>Most primitives a tree can hold: 2^30, for which <see cref="MaxNodes"/> is int.MaxValue.</summary>
        public const int MaxCount = 1 << 30;

        /// <summary>Number of nodes to allocate for <paramref name="count"/> primitives, or -1 above <see cref="MaxCount"/>.</summary>
        public static int MaxNodes(int count) => count <= 1 ? 1 : count > MaxCount ? -1 : 2 * count - 1;

        /// <summary>Bin of a centroid, clamped in floating point first so NaN and out-of-range values never index out of bounds.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static int Bin(double c, double cmin, double scale)
        {
            double f = (c - cmin) * scale;
            return f > 0 ? (f < Bins ? (int)f : Bins - 1) : 0;
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.Build"/>.</summary>
        public static int Build(ReadOnlySpan<Sphere4> input, Span<FlatBvhNode> nodes, Span<Sphere4> prims,
                                Span<int> leafToInput, Span<int> inputToLeaf, int leafSize = DefaultLeafSize)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.Build(input, nodes, prims, leafToInput, inputToLeaf, ref ops, leafSize);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.Refit"/>.</summary>
        public static void Refit(Span<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims)
        {
            var ops = new SphereOps();
            FlatBvh<Sphere4, SphereOps>.Refit(nodes, prims, ref ops);
        }

#if NET7_0_OR_GREATER
        /// <summary>
        /// As <see cref="Box3.Encapsulate(in Sphere4)"/> over every sphere from <see cref="Box3.Empty"/>, with a sphere's
        /// X, Y, Z in one vector. The radius is negated only where it is below zero, which keeps the sign of a zero. The
        /// fourth lane is ignored.
        /// </summary>
        internal static Box3 EncapsulateVector256(ReadOnlySpan<Sphere4> spheres)
        {
            var min = Vector256.Create(double.PositiveInfinity);
            var max = Vector256.Create(double.NegativeInfinity);
            ref var first = ref Unsafe.As<Sphere4, double>(ref MemoryMarshal.GetReference(spheres));
            for (int k = 0; k < spheres.Length; k++)
            {
                var c = Vector256.LoadUnsafe(ref first, (nuint)k * 4);
                var r = Vector256.Create(c.GetElement(3));
                r = Vector256.ConditionalSelect(Vector256.LessThan(r, Vector256<double>.Zero), -r, r);
                var lo = c - r;
                var hi = c + r;
                min = Vector256.ConditionalSelect(Vector256.LessThan(lo, min), lo, min);
                max = Vector256.ConditionalSelect(Vector256.GreaterThan(hi, max), hi, max);
            }
            return new Box3
            {
                MinX = min.GetElement(0), MinY = min.GetElement(1), MinZ = min.GetElement(2),
                MaxX = max.GetElement(0), MaxY = max.GetElement(1), MaxZ = max.GetElement(2)
            };
        }
#endif

        /// <summary>
        /// Leaf-weighted SAH cost relative to the root; compare against the value after Build to decide when to rebuild.
        /// Empty boxes (nodes that hold only invalid primitives) count as zero area. Not meaningful when the root box
        /// is unbounded or NaN.
        /// </summary>
        public static double SahCost(ReadOnlySpan<FlatBvhNode> nodes)
        {
            if (nodes.Length == 0) return 0;
            double root = AreaOrZero(nodes[0].Box);
            if (root <= 0) return 0;
            double sum = 0;
            for (int i = 0; i < nodes.Length; i++) sum += AreaOrZero(nodes[i].Box) * (nodes[i].Count > 0 ? nodes[i].Count : 1);
            return sum / root;
        }

        /// <summary>Half area, or 0 for an empty box, whose HalfArea is +inf.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double AreaOrZero(in Box3 b) =>
            b.MinX > b.MaxX || b.MinY > b.MaxY || b.MinZ > b.MaxZ ? 0 : b.HalfArea();

        /// <summary>
        /// Mean ratio of each node's current half area to its half area at build time (1 right after Build).
        /// Unlike <see cref="SahCost"/> it is not dominated by the root, so it also detects decay inside clusters
        /// that are small compared to the whole scene. Nodes with a zero or non-finite reference, or a non-finite current
        /// area, are ignored, so a primitive that becomes unbounded or invalid does not raise it.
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

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.QuerySphere"/>.</summary>
        public static void QuerySphere<TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                           double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = new SphereOps();
            FlatBvh<Sphere4, SphereOps>.QuerySphere(nodes, prims, leafToInput, x, y, z, r, ref ops, ref visitor);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.QueryPoint"/>.</summary>
        public static void QueryPoint<TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                          double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = new SphereOps();
            FlatBvh<Sphere4, SphereOps>.QueryPoint(nodes, prims, leafToInput, x, y, z, ref ops, ref visitor);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.Query"/>.</summary>
        public static void Query<TQ, TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                         ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<Sphere4> where TV : struct, IHitVisitor =>
            FlatBvh<Sphere4, SphereOps>.Query(nodes, prims, leafToInput, ref volume, ref visitor);

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>.</summary>
        public static int RayCastClosest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                         double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.RayCastClosest(nodes, prims, leafToInput, new RayQuery(ox, oy, oz, dx, dy, dz), maxT, ref ops, out hitT);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.RayCastClosest{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF, out double)"/>.</summary>
        public static int RayCastClosest<TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                             in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.RayCastClosest(nodes, prims, leafToInput, ray, maxT, ref ops, ref filter, out hitT);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>.</summary>
        public static bool RayCastAny(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                      double ox, double oy, double oz, double dx, double dy, double dz, double maxT)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.RayCastAny(nodes, prims, leafToInput, new RayQuery(ox, oy, oz, dx, dy, dz), maxT, ref ops);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.RayCastAny{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF)"/>.</summary>
        public static bool RayCastAny<TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                          in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.RayCastAny(nodes, prims, leafToInput, ray, maxT, ref ops, ref filter);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.CastClosest{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, out double)"/>.</summary>
        public static int CastClosest<TQ>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                          ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<Sphere4> =>
            FlatBvh<Sphere4, SphereOps>.CastClosest(nodes, prims, leafToInput, ref cast, maxT, out hitT);

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.CastClosest{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF, out double)"/>.</summary>
        public static int CastClosest<TQ, TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                              ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<Sphere4> where TF : struct, IRayFilter =>
            FlatBvh<Sphere4, SphereOps>.CastClosest(nodes, prims, leafToInput, ref cast, maxT, ref filter, out hitT);

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.CastAny{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double)"/>.</summary>
        public static bool CastAny<TQ>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                       ref TQ cast, double maxT) where TQ : struct, ICastQuery<Sphere4> =>
            FlatBvh<Sphere4, SphereOps>.CastAny(nodes, prims, leafToInput, ref cast, maxT);

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.CastAny{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF)"/>.</summary>
        public static bool CastAny<TQ, TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                           ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<Sphere4> where TF : struct, IRayFilter =>
            FlatBvh<Sphere4, SphereOps>.CastAny(nodes, prims, leafToInput, ref cast, maxT, ref filter);

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.Nearest"/>.</summary>
        public static int Nearest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                  double x, double y, double z, out double distance)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.Nearest(nodes, prims, leafToInput, x, y, z, ref ops, out distance);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.ForEachOverlappingPair"/>.</summary>
        public static void ForEachOverlappingPair<TP>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                                      ref TP pairs) where TP : struct, IPairVisitor
        {
            var ops = new SphereOps();
            FlatBvh<Sphere4, SphereOps>.ForEachOverlappingPair(nodes, prims, leafToInput, ref ops, ref pairs);
        }
    }

    /// <summary>
    /// <see cref="FlatBvh"/> over primitives of type <typeparamref name="T"/> whose geometry <typeparamref name="TOps"/>
    /// provides. Same storage, contracts and result guarantees as the sphere overloads.
    /// </summary>
    public static class FlatBvh<T, TOps> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        private const int Bins = FlatBvh.Bins;

        private struct BuildTask
        {
            public int Start, End, Parent, Depth;
        }

        /// <summary>
        /// Builds a tree over <paramref name="input"/>. Writes nodes, leaf-ordered primitives and both index maps.
        /// Returns the node count (0 for empty input). Returns -1 and writes nothing if the input is longer than
        /// <see cref="FlatBvh.MaxCount"/>, <paramref name="nodes"/> is shorter than <see cref="FlatBvh.MaxNodes"/>, or
        /// another span is shorter than the input. <paramref name="input"/> must not overlap <paramref name="prims"/>.
        /// </summary>
        public static int Build(ReadOnlySpan<T> input, Span<FlatBvhNode> nodes, Span<T> prims,
                                Span<int> leafToInput, Span<int> inputToLeaf, ref TOps ops, int leafSize = FlatBvh.DefaultLeafSize)
        {
            int n = input.Length;
            if (n == 0) return 0;
            if (n > FlatBvh.MaxCount || nodes.Length < FlatBvh.MaxNodes(n) || prims.Length < n || leafToInput.Length < n || inputToLeaf.Length < n)
                return -1;
            if (leafSize < 1) leafSize = 1;
            for (int i = 0; i < n; i++) leafToInput[i] = i;

            Span<BuildTask> stack = stackalloc BuildTask[FlatBvh.StackSize];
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
                    ops.Grow(p, ref box);
                    ops.Centroid(p, out double px, out double py, out double pz);
                    if (px < cminX) cminX = px; if (px > cmaxX) cmaxX = px;
                    if (py < cminY) cminY = py; if (py > cmaxY) cmaxY = py;
                    if (pz < cminZ) cminZ = pz; if (pz > cmaxZ) cmaxZ = pz;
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

                int split = task.Start + (count >> 1);
                if (extent > 0 && extent < double.PositiveInfinity && task.Depth < FlatBvh.SahDepthLimit)
                {
                    for (int b = 0; b < Bins; b++) { binCount[b] = 0; binBox[b] = Box3.Empty; }
                    double scale = Bins / extent * 0.999999;
                    for (int k = task.Start; k < task.End; k++)
                    {
                        ref readonly var p = ref input[leafToInput[k]];
                        int b = FlatBvh.Bin(ops.Center(p, axis), cmin, scale);
                        binCount[b]++;
                        ops.Grow(p, ref binBox[b]);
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
                            if (FlatBvh.Bin(ops.Center(input[leafToInput[lo]], axis), cmin, scale) < bestBin) lo++;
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
        public static void Refit(Span<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ref TOps ops)
        {
#if NET7_0_OR_GREATER
            // Constant per instantiation: only Sphere4 with SphereOps takes the vector path, other primitives the loop below.
            bool vectorSpheres = typeof(T) == typeof(Sphere4) && typeof(TOps) == typeof(SphereOps) && Vector256.IsHardwareAccelerated;
#endif
            for (int i = nodes.Length - 1; i >= 0; i--)
            {
                ref var n = ref nodes[i];
                if (n.Count > 0)
                {
#if NET7_0_OR_GREATER
                    if (vectorSpheres)
                    {
                        n.Box = FlatBvh.EncapsulateVector256(MemoryMarshal.Cast<T, Sphere4>(prims.Slice(n.Start, n.Count)));
                        continue;
                    }
#endif
                    var b = Box3.Empty;
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++) ops.Grow(prims[k], ref b);
                    n.Box = b;
                }
                else n.Box = Box3.Union(nodes[i + 1].Box, nodes[n.Start].Box);
            }
        }

        /// <summary>
        /// Visits every primitive that overlaps the query sphere (strict). Node boxes are tested against r widened by
        /// <see cref="FlatBvh.Slack"/>, so a primitive whose distance rounds just below its box's (a triangle lying in a
        /// face of its node box) is still found; primitives are tested exactly.
        /// </summary>
        public static void QuerySphere<TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                           double x, double y, double z, double r, ref TOps ops, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (nodes.Length == 0) return;
            double rBox = r * FlatBvh.Slack;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0, i = 0;
            while (true)
            {
                ref readonly var n = ref nodes[i];
                if (n.Box.OverlapsSphere(x, y, z, rBox))
                {
                    if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                        if (ops.OverlapsSphere(prims[k], x, y, z, r) && !visitor.Hit(leafToInput[k])) return;
                }
                if (sp == 0) return;
                i = stack[--sp];
            }
        }

        /// <summary>Visits every primitive that strictly contains the point.</summary>
        public static void QueryPoint<TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                          double x, double y, double z, ref TOps ops, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (nodes.Length == 0) return;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0, i = 0;
            while (true)
            {
                ref readonly var n = ref nodes[i];
                if (n.Box.ContainsPoint(x, y, z))
                {
                    if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                        if (ops.ContainsPoint(prims[k], x, y, z) && !visitor.Hit(leafToInput[k])) return;
                }
                if (sp == 0) return;
                i = stack[--sp];
            }
        }

        /// <summary>
        /// Visits every primitive that overlaps <paramref name="volume"/>, which the caller defines. Enters a node
        /// if <see cref="IVolumeQuery{T}.MayOverlap"/> is true for its box and reports a primitive if
        /// <see cref="IVolumeQuery{T}.Overlaps"/> is true. Unlike <see cref="QuerySphere"/>, no test is widened:
        /// the volume must follow the rules of <see cref="IVolumeQuery{T}"/>. Hits arrive in no particular order.
        /// </summary>
        public static void Query<TQ, TV>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                         ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<T> where TV : struct, IHitVisitor
        {
            if (nodes.Length == 0) return;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0, i = 0;
            while (true)
            {
                ref readonly var n = ref nodes[i];
                if (volume.MayOverlap(n.Box))
                {
                    if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                        if (volume.Overlaps(prims[k]) && !visitor.Hit(leafToInput[k])) return;
                }
                if (sp == 0) return;
                i = stack[--sp];
            }
        }

        /// <summary>
        /// Closest hit along a normalized ray with t &lt;= maxT, front-to-back with early-out. Returns the input index or -1.
        /// Ties go to the lowest input index. <paramref name="hitT"/> is the hit distance, or maxT on a miss.
        /// Node boxes are tested against hitT widened by <see cref="FlatBvh.Slack"/>, so a primitive whose hit rounds
        /// a few ulps below its box's entry still competes; primitives are compared exactly.
        /// </summary>
        public static int RayCastClosest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                         in RayQuery ray, double maxT, ref TOps ops, out double hitT)
        {
            var all = new AcceptEveryHit();
            return RayCastClosest(nodes, prims, leafToInput, ray, maxT, ref ops, ref all, out hitT);
        }

        /// <summary>
        /// Closest hit that <paramref name="filter"/> accepts, with the rules of the unfiltered overload. The filter is only asked
        /// about hits that would become the closest so far, in traversal order. A filter that rejects every hit therefore
        /// sees all of them with t &lt;= maxT, each once.
        /// </summary>
        public static int RayCastClosest<TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                             in RayQuery ray, double maxT, ref TOps ops, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            hitT = maxT;
            int best = -1;
            bool found = false;
            if (nodes.Length == 0) return best;
            double ox = ray.OX, oy = ray.OY, oz = ray.OZ, ix = ray.IX, iy = ray.IY, iz = ray.IZ;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0;
            if (nodes[0].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT * FlatBvh.Slack) < double.PositiveInfinity) stack[sp++] = 0;
            while (sp > 0)
            {
                int i = stack[--sp];
                ref readonly var n = ref nodes[i];
                if (n.Count > 0)
                {
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double t = ops.Ray(prims[k], ray);
                        int idx = leafToInput[k];
                        // closed at maxT: a hit exactly at hitT counts while nothing is found yet; a miss is +inf and never counts
                        if ((t < hitT || (t == hitT && t < double.PositiveInfinity && (!found || idx < best)))
                            && filter.Accept(idx, t)) { hitT = t; best = idx; found = true; }
                    }
                    continue;
                }
                // RayEnter returns +inf for misses and for entries beyond the widened hitT; entries up to it are kept for tie-breaking
                int l = i + 1, rr = n.Start;
                double tMax = hitT * FlatBvh.Slack;
                double tl = nodes[l].Box.RayEnter(ox, oy, oz, ix, iy, iz, tMax);
                double tr = nodes[rr].Box.RayEnter(ox, oy, oz, ix, iy, iz, tMax);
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

        /// <summary>
        /// True if a normalized ray hits any primitive with t &lt;= maxT, for example to test line of sight. The same answer as
        /// whether RayCastClosest finds a hit, but it stops at the first one it meets. That one depends on the tree's
        /// shape, so it is not reported.
        /// </summary>
        public static bool RayCastAny(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                      in RayQuery ray, double maxT, ref TOps ops)
        {
            var all = new AcceptEveryHit();
            return RayCastAny(nodes, prims, leafToInput, ray, maxT, ref ops, ref all);
        }

        /// <summary>
        /// True if a normalized ray hits any primitive with t &lt;= maxT that <paramref name="filter"/> accepts. Stops at the first
        /// accepted hit, so the filter may not see the others.
        /// </summary>
        public static bool RayCastAny<TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                          in RayQuery ray, double maxT, ref TOps ops, ref TF filter) where TF : struct, IRayFilter
        {
            if (nodes.Length == 0) return false;
            double ox = ray.OX, oy = ray.OY, oz = ray.OZ, ix = ray.IX, iy = ray.IY, iz = ray.IZ, tMax = maxT * FlatBvh.Slack;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0, i = 0;
            while (true)
            {
                ref readonly var n = ref nodes[i];
                if (n.Box.RayEnter(ox, oy, oz, ix, iy, iz, tMax) < double.PositiveInfinity)
                {
                    if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double t = ops.Ray(prims[k], ray);
                        if (t <= maxT && t < double.PositiveInfinity && filter.Accept(leafToInput[k], t)) return true;
                    }
                }
                if (sp == 0) return false;
                i = stack[--sp];
            }
        }

        /// <summary>
        /// Closest hit of a moving shape with t &lt;= maxT, front to back with early-out: <see cref="RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        /// with the two tests of <paramref name="cast"/> in place of the ray's. Returns the input index or -1. Ties go
        /// to the lowest input index. <paramref name="hitT"/> is the hit distance, or maxT on a miss. Nodes are tested
        /// against hitT widened by <see cref="FlatBvh.Slack"/>; primitives are compared exactly.
        /// </summary>
        public static int CastClosest<TQ>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                          ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<T>
        {
            var all = new AcceptEveryHit();
            return CastClosest(nodes, prims, leafToInput, ref cast, maxT, ref all, out hitT);
        }

        /// <summary>
        /// Closest hit of a moving shape that <paramref name="filter"/> accepts, with the rules of the unfiltered overload.
        /// The filter is only asked about hits that would become the closest so far, in traversal order.
        /// </summary>
        public static int CastClosest<TQ, TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                              ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter
        {
            hitT = maxT;
            int best = -1;
            bool found = false;
            if (nodes.Length == 0) return best;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0;
            if (cast.Enter(nodes[0].Box, hitT * FlatBvh.Slack) < double.PositiveInfinity) stack[sp++] = 0;
            while (sp > 0)
            {
                int i = stack[--sp];
                ref readonly var n = ref nodes[i];
                if (n.Count > 0)
                {
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double t = cast.Hit(prims[k]);
                        int idx = leafToInput[k];
                        // closed at maxT: a hit exactly at hitT counts while nothing is found yet; a miss is +inf and never counts
                        if ((t < hitT || (t == hitT && t < double.PositiveInfinity && (!found || idx < best)))
                            && filter.Accept(idx, t)) { hitT = t; best = idx; found = true; }
                    }
                    continue;
                }
                // Enter returns +inf for misses and for entries beyond the widened hitT; entries up to it are kept for tie-breaking
                int l = i + 1, rr = n.Start;
                double tMax = hitT * FlatBvh.Slack;
                double tl = cast.Enter(nodes[l].Box, tMax);
                double tr = cast.Enter(nodes[rr].Box, tMax);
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

        /// <summary>
        /// True if a moving shape touches any primitive with t &lt;= maxT. The same answer as whether CastClosest finds a
        /// hit, but it stops at the first one it meets. That one depends on the tree's shape, so it is not reported.
        /// </summary>
        public static bool CastAny<TQ>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                       ref TQ cast, double maxT) where TQ : struct, ICastQuery<T>
        {
            var all = new AcceptEveryHit();
            return CastAny(nodes, prims, leafToInput, ref cast, maxT, ref all);
        }

        /// <summary>
        /// True if a moving shape touches any primitive with t &lt;= maxT that <paramref name="filter"/> accepts. Stops at
        /// the first accepted hit, so the filter may not see the others.
        /// </summary>
        public static bool CastAny<TQ, TF>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                           ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter
        {
            if (nodes.Length == 0) return false;
            double tMax = maxT * FlatBvh.Slack;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0, i = 0;
            while (true)
            {
                ref readonly var n = ref nodes[i];
                if (cast.Enter(n.Box, tMax) < double.PositiveInfinity)
                {
                    if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double t = cast.Hit(prims[k]);
                        if (t <= maxT && t < double.PositiveInfinity && filter.Accept(leafToInput[k], t)) return true;
                    }
                }
                if (sp == 0) return false;
                i = stack[--sp];
            }
        }

        /// <summary>
        /// Primitive with the smallest signed <see cref="IPrimitiveOps{T}.Distance"/> to the point (negative inside).
        /// Returns the input index or -1. Node pruning is widened by <see cref="FlatBvh.Slack"/>, as in RayCastClosest.
        /// </summary>
        public static int Nearest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                  double x, double y, double z, ref TOps ops, out double distance)
        {
            distance = double.PositiveInfinity;
            int best = -1;
            if (nodes.Length == 0) return best;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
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
                        double d = ops.Distance(prims[k], x, y, z);
                        int idx = leafToInput[k];
                        if (d < distance || (d == distance && idx < best))
                        {
                            distance = d;
                            best = idx;
                            double b = d > 0 ? d * FlatBvh.Slack : 0;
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
        public static void ForEachOverlappingPair<TP>(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                                      ref TOps ops, ref TP pairs) where TP : struct, IPairVisitor
        {
            if (nodes.Length == 0) return;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            for (int a = 0; a < prims.Length; a++)
            {
                ref readonly var pa = ref prims[a];
                int sp = 0, i = 0;
                while (true)
                {
                    ref readonly var n = ref nodes[i];
                    if (ops.MayOverlap(pa, n.Box))
                    {
                        if (n.Count == 0) { stack[sp++] = n.Start; i++; continue; }
                        int k = n.Start > a + 1 ? n.Start : a + 1;
                        for (int e = n.Start + n.Count; k < e; k++)
                            if (ops.Overlaps(prims[k], pa)) pairs.Pair(leafToInput[a], leafToInput[k]);
                    }
                    if (sp == 0) break;
                    i = stack[--sp];
                }
            }
        }
    }
}
