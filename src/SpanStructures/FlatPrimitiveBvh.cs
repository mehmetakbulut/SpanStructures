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

        public FlatPrimitiveBvh(TOps ops = default) { _ops = ops; }

        public int LeafSize { get; set; } = FlatBvh.DefaultLeafSize;
        public int Count => _count;
        public int NodeCount => _nodeCount;
        public int Rebuilds { get; private set; }
        /// <summary>Current <see cref="FlatBvh.Degradation"/>; 1 right after Build.</summary>
        public double Degradation => FlatBvh.Degradation(Nodes);
        /// <summary>Current <see cref="FlatBvh.SahCost"/>.</summary>
        public double SahCost => FlatBvh.SahCost(Nodes);

        public ReadOnlySpan<FlatBvhNode> Nodes => new ReadOnlySpan<FlatBvhNode>(_nodes, 0, _nodeCount);
        public ReadOnlySpan<T> Primitives => new ReadOnlySpan<T>(_prims, 0, _count);
        public ReadOnlySpan<int> LeafToInput => new ReadOnlySpan<int>(_leafToInput, 0, _count);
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

        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.QuerySphere(Nodes, Primitives, LeafToInput, x, y, z, r, ref _ops, ref visitor);

        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.QueryPoint(Nodes, Primitives, LeafToInput, x, y, z, ref _ops, ref visitor);

        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) =>
            FlatBvh<T, TOps>.RayCastClosest(Nodes, Primitives, LeafToInput, ray, maxT, ref _ops, out hitT);

        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        public int Nearest(double x, double y, double z, out double distance) =>
            FlatBvh<T, TOps>.Nearest(Nodes, Primitives, LeafToInput, x, y, z, ref _ops, out distance);

        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor =>
            FlatBvh<T, TOps>.ForEachOverlappingPair(Nodes, Primitives, LeafToInput, ref _ops, ref pairs);
    }
}
