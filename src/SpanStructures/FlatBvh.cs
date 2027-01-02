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
    /// One primitive during a flat build, 80 bytes: its bounds, its centroid and its input index. Scratch memory of
    /// <see cref="FlatBvh{T, TOps}.Build"/>: its contents mean nothing before or after the build.
    /// </summary>
    public struct FlatBvhBuildItem
    {
        internal Box3 Box;
        internal double X, Y, Z;
        internal int Index;
    }

    /// <summary>
    /// Constants, metrics and the <see cref="Sphere4"/> overloads of <see cref="FlatBvh{T, TOps}"/>.
    /// <para>
    /// Linear BVH built in bulk with binned SAH. All methods are static, allocation-free and
    /// operate on caller-owned spans, so the same code runs in managed .NET code and inside Burst jobs.
    /// </para>
    /// <para>
    /// Storage per tree: nodes (<see cref="MaxNodes"/>), primitives in leaf order, and two index maps
    /// (leafToInput, inputToLeaf) of the input length. A build also needs scratch memory, one
    /// <see cref="FlatBvhBuildItem"/> per primitive, which trees can share. Query visitors receive input indices, so
    /// callers keep their own input-ordered payload (entities, ids) alongside.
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
        /// Relative widening (1 + 2^-40) of the distance bounds QuerySphere, RayCastClosest, RayCastAny, Nearest and NearestK prune nodes with,
        /// in <see cref="FlatBvh{T, TOps}"/> and <see cref="DynamicTree{T, TOps}"/>. Covers the rounding between a
        /// primitive's exact test and its box test, so no match is dropped and ties still resolve to the lowest index.
        /// Nearest and NearestK also widen by 2^-40 of the coordinates' magnitude, for distances that are small next
        /// to the coordinates. Query results depend on this value, so it stays fixed across versions.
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

        /// <summary>
        /// The split of <paramref name="count"/> binned primitives with the lowest surface area cost: bins below the
        /// returned index go left. -1 if all of them are in one bin. <paramref name="rightCost"/> is scratch.
        /// </summary>
        private static int BestSplit(ReadOnlySpan<int> binCount, ReadOnlySpan<Box3> binBox, Span<double> rightCost, int count)
        {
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
            return bestBin;
        }

        private struct BuildTask
        {
            public int Start, End, Parent, Depth;
        }

        /// <summary>
        /// Builds the nodes over <paramref name="items"/> and sorts the items into leaf order. Returns the node count.
        /// </summary>
        internal static int BuildNodes(Span<FlatBvhBuildItem> items, Span<FlatBvhNode> nodes, int leafSize)
        {
            Span<BuildTask> stack = stackalloc BuildTask[StackSize];
            Span<int> binCount = stackalloc int[Bins];
            Span<Box3> binBox = stackalloc Box3[Bins];
            Span<double> rightCost = stackalloc double[Bins];
            int sp = 0, nodeCount = 0;
            stack[sp++] = new BuildTask { Start = 0, End = items.Length, Parent = -1, Depth = 0 };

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
                    ref readonly var p = ref items[k];
                    box.Encapsulate(p.Box);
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

                int split = task.Start + (count >> 1);
                if (extent > 0 && extent < double.PositiveInfinity && task.Depth < SahDepthLimit)
                {
                    for (int b = 0; b < Bins; b++) { binCount[b] = 0; binBox[b] = Box3.Empty; }
                    double scale = Bins / extent * 0.999999;
                    for (int k = task.Start; k < task.End; k++)
                    {
                        ref readonly var p = ref items[k];
                        int b = Bin(Center(p, axis), cmin, scale);
                        binCount[b]++;
                        binBox[b].Encapsulate(p.Box);
                    }
                    int bestBin = BestSplit(binCount, binBox, rightCost, count);
                    if (bestBin > 0)
                    {
                        int lo = task.Start, hi = task.End - 1;
                        while (lo <= hi)
                        {
                            if (Bin(Center(items[lo], axis), cmin, scale) < bestBin) lo++;
                            else { var t = items[lo]; items[lo] = items[hi]; items[hi] = t; hi--; }
                        }
                        if (lo > task.Start && lo < task.End) split = lo;
                    }
                }

                // right first so that left is popped next and receives index me + 1
                stack[sp++] = new BuildTask { Start = split, End = task.End, Parent = me, Depth = task.Depth + 1 };
                stack[sp++] = new BuildTask { Start = task.Start, End = split, Parent = -1, Depth = task.Depth + 1 };
            }
            return nodeCount;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Center(in FlatBvhBuildItem p, int axis) => axis == 0 ? p.X : axis == 1 ? p.Y : p.Z;

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.Build"/>.</summary>
        public static int Build(ReadOnlySpan<Sphere4> input, Span<FlatBvhNode> nodes, Span<Sphere4> prims, Span<int> leafToInput,
                                Span<int> inputToLeaf, Span<FlatBvhBuildItem> items, int leafSize = DefaultLeafSize)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.Build(input, nodes, prims, leafToInput, inputToLeaf, items, ref ops, leafSize);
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

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.Nearest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, ref TOps, out double)"/>.</summary>
        public static int Nearest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                  double x, double y, double z, out double distance)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.Nearest(nodes, prims, leafToInput, x, y, z, ref ops, out distance);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.Nearest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, double, ref TOps, out double)"/>.</summary>
        public static int Nearest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                  double x, double y, double z, double maxDistance, out double distance)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.Nearest(nodes, prims, leafToInput, x, y, z, maxDistance, ref ops, out distance);
        }

        /// <summary>Sphere overload of <see cref="FlatBvh{T, TOps}.NearestK(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, Span{BvhHit}, double, ref TOps)"/>.</summary>
        public static int NearestK(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<Sphere4> prims, ReadOnlySpan<int> leafToInput,
                                   double x, double y, double z, Span<BvhHit> hits, double maxDistance = double.PositiveInfinity)
        {
            var ops = new SphereOps();
            return FlatBvh<Sphere4, SphereOps>.NearestK(nodes, prims, leafToInput, x, y, z, hits, maxDistance, ref ops);
        }

        /// <summary>
        /// Square of the widest box distance at which a node can still hold a primitive within signed distance
        /// <paramref name="bound"/>: the bound widened by <see cref="Slack"/>, or 0 for a bound that is negative or NaN
        /// (only a box that contains the point can hold such a primitive), plus <paramref name="pad"/>.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static double BoundSq(double bound, double pad)
        {
            double b = (bound > 0 ? bound * Slack : 0) + pad;
            return b * b;
        }

        /// <summary>
        /// Absolute widening for Nearest and NearestK: 2^-40 of the largest finite magnitude among the point and the
        /// edges of <paramref name="box"/>. A primitive's distance and its box are rounded at the scale of the
        /// coordinates, not of the distance, so <see cref="Slack"/> alone does not cover a distance that is small
        /// next to them.
        /// </summary>
        internal static double Pad(in Box3 box, double x, double y, double z)
        {
            double m = 0;
            Largest(x, ref m); Largest(y, ref m); Largest(z, ref m);
            Largest(box.MinX, ref m); Largest(box.MinY, ref m); Largest(box.MinZ, ref m);
            Largest(box.MaxX, ref m); Largest(box.MaxY, ref m); Largest(box.MaxZ, ref m);
            return m * (Slack - 1);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Largest(double v, ref double m)
        {
            if (v < 0) v = -v;
            if (v > m && v < double.PositiveInfinity) m = v;
        }

        /// <summary>
        /// True if every edge of the box is finite. The box then bounds the coordinates of everything below it, so
        /// one <see cref="Pad"/> from it serves a whole traversal; otherwise each node needs its own.
        /// </summary>
        internal static bool IsFinite(in Box3 box) =>
            Math.Abs(box.MinX) < double.PositiveInfinity && Math.Abs(box.MinY) < double.PositiveInfinity && Math.Abs(box.MinZ) < double.PositiveInfinity &&
            Math.Abs(box.MaxX) < double.PositiveInfinity && Math.Abs(box.MaxY) < double.PositiveInfinity && Math.Abs(box.MaxZ) < double.PositiveInfinity;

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
        /// <summary>
        /// Builds a tree over <paramref name="input"/>. Writes nodes, leaf-ordered primitives and both index maps.
        /// Returns the node count (0 for empty input). Returns -1 and writes nothing if the input is longer than
        /// <see cref="FlatBvh.MaxCount"/>, <paramref name="nodes"/> is shorter than <see cref="FlatBvh.MaxNodes"/>, or
        /// another span is shorter than the input. <paramref name="input"/> must not overlap <paramref name="prims"/>.
        /// <para>
        /// <paramref name="items"/> is scratch memory for the build, free again when it returns. The ops are called once per
        /// primitive, to fill it; the tree is then built from the items alone, whatever the primitive type.
        /// </para>
        /// </summary>
        public static int Build(ReadOnlySpan<T> input, Span<FlatBvhNode> nodes, Span<T> prims, Span<int> leafToInput, Span<int> inputToLeaf,
                                Span<FlatBvhBuildItem> items, ref TOps ops, int leafSize = FlatBvh.DefaultLeafSize)
        {
            int n = input.Length;
            if (n == 0) return 0;
            if (n > FlatBvh.MaxCount || nodes.Length < FlatBvh.MaxNodes(n) || prims.Length < n || leafToInput.Length < n || inputToLeaf.Length < n ||
                items.Length < n)
                return -1;
            if (leafSize < 1) leafSize = 1;
            items = items.Slice(0, n);
            for (int i = 0; i < n; i++)
            {
                ref var item = ref items[i];
                item.Box = Box3.Empty;
                ops.Grow(input[i], ref item.Box);
                ops.Centroid(input[i], out item.X, out item.Y, out item.Z);
                item.Index = i;
            }
            int nodeCount = FlatBvh.BuildNodes(items, nodes, leafSize);
            for (int k = 0; k < n; k++)
            {
                int src = items[k].Index;
                leafToInput[k] = src;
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
        /// Primitive with the smallest signed <see cref="IPrimitiveOps{T}.Distance"/> to the point (negative inside).
        /// Returns the input index or -1. Ties go to the lowest input index. <paramref name="distance"/> is +inf if
        /// there is none. Node pruning is widened by <see cref="FlatBvh.Slack"/>, as in RayCastClosest.
        /// </summary>
        public static int Nearest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                  double x, double y, double z, ref TOps ops, out double distance) =>
            Nearest(nodes, prims, leafToInput, x, y, z, double.PositiveInfinity, ref ops, out distance);

        /// <summary>
        /// Nearest primitive among those whose signed <see cref="IPrimitiveOps{T}.Distance"/> to the point is at most
        /// <paramref name="maxDistance"/>; a distance of exactly maxDistance counts. Returns the input index or -1, with
        /// the rules of the overload without a limit. A NaN limit finds nothing.
        /// </summary>
        public static int Nearest(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                  double x, double y, double z, double maxDistance, ref TOps ops, out double distance)
        {
            distance = double.PositiveInfinity;
            int best = -1;
            if (nodes.Length == 0) return best;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0;
            stack[sp++] = 0;
            // closed at maxDistance: a distance equal to the bound counts while nothing is found yet
            double bound = maxDistance;
            bool finite = FlatBvh.IsFinite(nodes[0].Box);
            double pad = FlatBvh.Pad(nodes[0].Box, x, y, z);
            double boundSq = FlatBvh.BoundSq(bound, pad);
            while (sp > 0)
            {
                int i = stack[--sp];
                ref readonly var n = ref nodes[i];
                if (n.Box.DistanceSq(x, y, z) > (finite ? boundSq : FlatBvh.BoundSq(bound, FlatBvh.Pad(n.Box, x, y, z)))) continue;
                if (n.Count > 0)
                {
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double d = ops.Distance(prims[k], x, y, z);
                        int idx = leafToInput[k];
                        if (d < bound || (d == bound && d < double.PositiveInfinity && (best < 0 || idx < best)))
                        {
                            bound = d;
                            best = idx;
                            boundSq = FlatBvh.BoundSq(d, pad);
                        }
                    }
                    continue;
                }
                int l = i + 1, r = n.Start;
                double dl = nodes[l].Box.DistanceSq(x, y, z), dr = nodes[r].Box.DistanceSq(x, y, z);
                if (dl <= dr) { stack[sp++] = r; stack[sp++] = l; }
                else { stack[sp++] = l; stack[sp++] = r; }
            }
            if (best >= 0) distance = bound;
            return best;
        }

        /// <summary>
        /// <see cref="NearestK(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, Span{BvhHit}, double, ref TOps)"/>
        /// without a distance limit.
        /// </summary>
        public static int NearestK(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                   double x, double y, double z, Span<BvhHit> hits, ref TOps ops) =>
            NearestK(nodes, prims, leafToInput, x, y, z, hits, double.PositiveInfinity, ref ops);

        /// <summary>
        /// The primitives nearest to the point by signed <see cref="IPrimitiveOps{T}.Distance"/> (negative inside), at
        /// most <c>hits.Length</c> of them and none farther than <paramref name="maxDistance"/>; a distance of exactly
        /// maxDistance counts. Writes them to the start of <paramref name="hits"/>, nearest first, with input index and
        /// distance, and returns how many it wrote; the rest of the span is left as it was. Equally far primitives are
        /// taken and ordered by input index, lowest first, so the result does not depend on the shape of the tree. A
        /// primitive with a NaN or +inf distance is never reported, and a NaN limit finds nothing.
        /// <para>
        /// The span is the only working storage. A query costs O(log k) per primitive it accepts. Node pruning is
        /// widened by <see cref="FlatBvh.Slack"/>, as in <see cref="Nearest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, ref TOps, out double)"/>.
        /// </para>
        /// </summary>
        public static int NearestK(ReadOnlySpan<FlatBvhNode> nodes, ReadOnlySpan<T> prims, ReadOnlySpan<int> leafToInput,
                                   double x, double y, double z, Span<BvhHit> hits, double maxDistance, ref TOps ops)
        {
            int capacity = hits.Length, count = 0;
            if (nodes.Length == 0 || capacity == 0) return 0;
            Span<int> stack = stackalloc int[FlatBvh.StackSize];
            int sp = 0;
            stack[sp++] = 0;
            // the limit until the heap is full, then the distance of its worst hit
            double bound = maxDistance;
            bool finite = FlatBvh.IsFinite(nodes[0].Box);
            double pad = FlatBvh.Pad(nodes[0].Box, x, y, z);
            double boundSq = FlatBvh.BoundSq(bound, pad);
            while (sp > 0)
            {
                int i = stack[--sp];
                ref readonly var n = ref nodes[i];
                if (n.Box.DistanceSq(x, y, z) > (finite ? boundSq : FlatBvh.BoundSq(bound, FlatBvh.Pad(n.Box, x, y, z)))) continue;
                if (n.Count > 0)
                {
                    for (int k = n.Start, e = n.Start + n.Count; k < e; k++)
                    {
                        double d = ops.Distance(prims[k], x, y, z);
                        if (!(d <= bound) || d == double.PositiveInfinity) continue; // too far, NaN or no distance
                        var hit = new BvhHit { Index = leafToInput[k], Distance = d };
                        if (count < capacity)
                        {
                            HitHeap.Push(hits, count++, hit);
                            if (count < capacity) continue;
                        }
                        else
                        {
                            if (d == bound && hit.Index > hits[0].Index) continue;
                            HitHeap.ReplaceWorst(hits, count, hit);
                        }
                        bound = hits[0].Distance;
                        boundSq = FlatBvh.BoundSq(bound, pad);
                    }
                    continue;
                }
                int l = i + 1, r = n.Start;
                double dl = nodes[l].Box.DistanceSq(x, y, z), dr = nodes[r].Box.DistanceSq(x, y, z);
                if (dl <= dr) { stack[sp++] = r; stack[sp++] = l; }
                else { stack[sp++] = l; stack[sp++] = r; }
            }
            HitHeap.Sort(hits, count);
            return count;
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
