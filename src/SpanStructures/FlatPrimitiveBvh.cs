using System;

namespace SpanStructures
{
    /// <summary>
    /// Managed owner of a <see cref="FlatBvh{T, TOps}"/> backed by arrays. Unity code can own the same data in
    /// NativeArrays instead and call <see cref="FlatBvh{T, TOps}"/> directly from Burst jobs.
    /// Not thread-safe for writes; queries are safe to run concurrently between updates.
    /// </summary>
    public class FlatPrimitiveBvh<T, TOps> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        private TOps _ops;
        private FlatBvhNode[] _nodes = Array.Empty<FlatBvhNode>();
        private T[] _prims = Array.Empty<T>();
        private int[] _leafToInput = Array.Empty<int>();
        private int[] _inputToLeaf = Array.Empty<int>();
        private T[] _scratch = Array.Empty<T>();
        private int _count;
        private int _nodeCount;

        /// <summary>Creates an empty tree.</summary>
        /// <param name="ops">The primitive geometry, with any context it needs.</param>
        public FlatPrimitiveBvh(TOps ops = default) { _ops = ops; }

        /// <summary>Maximum number of primitives per leaf, applied by the next build. Values below 1 act as 1.</summary>
        public int LeafSize { get; set; } = FlatBvh.DefaultLeafSize;
        /// <summary>Number of primitives the tree was built over.</summary>
        public int Count => _count;
        /// <summary>Number of built nodes.</summary>
        public int NodeCount => _nodeCount;
        /// <summary>
        /// Number of builds so far, including those by <see cref="Update"/> and <see cref="RefitOrRebuild"/>.
        /// </summary>
        public int Rebuilds { get; private set; }
        /// <summary>Current <see cref="FlatBvh.Degradation"/>; 1 right after Build.</summary>
        public double Degradation => FlatBvh.Degradation(Nodes);
        /// <summary>Current <see cref="FlatBvh.SahCost"/>.</summary>
        public double SahCost => FlatBvh.SahCost(Nodes);

        /// <summary>The built nodes in depth-first order.</summary>
        public ReadOnlySpan<FlatBvhNode> Nodes => new ReadOnlySpan<FlatBvhNode>(_nodes, 0, _nodeCount);
        /// <summary>The primitives in leaf order.</summary>
        public ReadOnlySpan<T> Primitives => new ReadOnlySpan<T>(_prims, 0, _count);
        /// <summary>Input index of each primitive in leaf order.</summary>
        public ReadOnlySpan<int> LeafToInput => new ReadOnlySpan<int>(_leafToInput, 0, _count);
        /// <summary>Position in leaf order of each input element.</summary>
        public ReadOnlySpan<int> InputToLeaf => new ReadOnlySpan<int>(_inputToLeaf, 0, _count);

        /// <summary>The primitive geometry; holds any context the ops need.</summary>
        public ref TOps Ops => ref _ops;

        /// <summary>
        /// Builds over <paramref name="input"/>, which may alias <see cref="Primitives"/>: aliased input is copied first.
        /// Throws <see cref="ArgumentException"/> if the input is longer than <see cref="FlatBvh.MaxCount"/>.
        /// </summary>
        public void Build(ReadOnlySpan<T> input)
        {
            int n = input.Length;
            if (n > FlatBvh.MaxCount) throw new ArgumentException($"At most {FlatBvh.MaxCount} primitives.", nameof(input));
            if (input.Overlaps(new ReadOnlySpan<T>(_prims)))
            {
                // input aliases this tree's own primitives (e.g. Build(Primitives)); copy before overwriting
                if (_scratch.Length < n) _scratch = new T[System.Math.Max(n, _prims.Length)];
                input.CopyTo(_scratch);
                input = new ReadOnlySpan<T>(_scratch, 0, n);
            }
            if (_prims.Length < n)
            {
                int c = System.Math.Max(n, _prims.Length * 2);
                _prims = new T[c];
                _leafToInput = new int[c];
                _inputToLeaf = new int[c];
            }
            int maxNodes = FlatBvh.MaxNodes(n);
            if (_nodes.Length < maxNodes) _nodes = new FlatBvhNode[System.Math.Max(maxNodes, _nodes.Length * 2)];
            _count = n;
            _nodeCount = FlatBvh<T, TOps>.Build(input, _nodes, _prims, _leafToInput, _inputToLeaf, ref _ops, LeafSize);
            Rebuilds++;
        }

        /// <summary>Replaces the primitive of input element <paramref name="inputIndex"/>; call Refit afterwards.</summary>
        public void Set(int inputIndex, in T primitive)
        {
            if ((uint)inputIndex >= (uint)_count) throw new ArgumentOutOfRangeException(nameof(inputIndex));
            _prims[_inputToLeaf[inputIndex]] = primitive;
        }

        /// <summary>The primitive of input element <paramref name="inputIndex"/>.</summary>
        public T Get(int inputIndex)
        {
            if ((uint)inputIndex >= (uint)_count) throw new ArgumentOutOfRangeException(nameof(inputIndex));
            return _prims[_inputToLeaf[inputIndex]];
        }

        /// <summary>
        /// Replaces every primitive and refits. Rebuilds if the input length changed, or if
        /// <see cref="FlatBvh.Degradation"/> exceeds <paramref name="rebuildThreshold"/> after the refit. Returns true if
        /// it rebuilt. <paramref name="input"/> may alias <see cref="Primitives"/>.
        /// </summary>
        public bool Update(ReadOnlySpan<T> input, double rebuildThreshold = FlatBvh.DefaultRebuildThreshold)
        {
            int n = input.Length;
            if (n != _count)
            {
                Build(input);
                return true;
            }
            if (input.Overlaps(new ReadOnlySpan<T>(_prims)))
            {
                if (_scratch.Length < n) _scratch = new T[_prims.Length];
                input.CopyTo(_scratch);
                input = new ReadOnlySpan<T>(_scratch, 0, n);
            }
            for (int i = 0; i < n; i++) _prims[_inputToLeaf[i]] = input[i];
            Refit();
            if (n == 0 || FlatBvh.Degradation(Nodes) <= rebuildThreshold) return false;
            Build(input);
            return true;
        }

        /// <summary>Recomputes every box after <see cref="Set"/>, keeping the tree's shape.</summary>
        public void Refit() => FlatBvh<T, TOps>.Refit(new Span<FlatBvhNode>(_nodes, 0, _nodeCount), Primitives, ref _ops);

        /// <summary>
        /// Refits, then rebuilds from the current primitives if <see cref="FlatBvh.Degradation"/> exceeds
        /// <paramref name="threshold"/>. Returns true if it rebuilt.
        /// </summary>
        public bool RefitOrRebuild(double threshold = FlatBvh.DefaultRebuildThreshold)
        {
            Refit();
            if (_count == 0 || FlatBvh.Degradation(Nodes) <= threshold) return false;
            if (_scratch.Length < _count) _scratch = new T[_prims.Length];
            for (int k = 0; k < _count; k++) _scratch[_leafToInput[k]] = _prims[k];
            Build(new ReadOnlySpan<T>(_scratch, 0, _count));
            return true;
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.QuerySphere(Nodes, Primitives, LeafToInput, x, y, z, r, ref _ops, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.QueryPoint(Nodes, Primitives, LeafToInput, x, y, z, ref _ops, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.Query"/>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<T> where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.Query(Nodes, Primitives, LeafToInput, ref volume, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) =>
            FlatBvh<T, TOps>.RayCastClosest(Nodes, Primitives, LeafToInput, ray, maxT, ref _ops, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.RayCastClosest(Nodes, Primitives, LeafToInput, ray, maxT, ref _ops, ref filter, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT) =>
            FlatBvh<T, TOps>.RayCastAny(Nodes, Primitives, LeafToInput, ray, maxT, ref _ops);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.RayCastAny(Nodes, Primitives, LeafToInput, ray, maxT, ref _ops, ref filter);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastClosest{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, out double)"/>
        public int CastClosest<TQ>(ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<T> =>
            FlatBvh<T, TOps>.CastClosest(Nodes, Primitives, LeafToInput, ref cast, maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastClosest{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF, out double)"/>
        public int CastClosest<TQ, TF>(ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.CastClosest(Nodes, Primitives, LeafToInput, ref cast, maxT, ref filter, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastAny{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double)"/>
        public bool CastAny<TQ>(ref TQ cast, double maxT) where TQ : struct, ICastQuery<T> =>
            FlatBvh<T, TOps>.CastAny(Nodes, Primitives, LeafToInput, ref cast, maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastAny{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF)"/>
        public bool CastAny<TQ, TF>(ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.CastAny(Nodes, Primitives, LeafToInput, ref cast, maxT, ref filter);

        /// <inheritdoc cref="FlatBvh{T, TOps}.Nearest"/>
        public int Nearest(double x, double y, double z, out double distance) =>
            FlatBvh<T, TOps>.Nearest(Nodes, Primitives, LeafToInput, x, y, z, ref _ops, out distance);

        /// <inheritdoc cref="FlatBvh{T, TOps}.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor =>
            FlatBvh<T, TOps>.ForEachOverlappingPair(Nodes, Primitives, LeafToInput, ref _ops, ref pairs);
    }
}
