using System;

namespace SpanStructures
{
    /// <summary>
    /// Managed owner of a <see cref="FlatBvh"/> backed by arrays. Unity code can own the same data in
    /// NativeArrays instead and call <see cref="FlatBvh"/> directly from Burst jobs.
    /// Not thread-safe for writes; queries are safe to run concurrently between updates.
    /// </summary>
    public sealed class FlatSphereBvh
    {
        private FlatBvhNode[] _nodes = Array.Empty<FlatBvhNode>();
        private Sphere4[] _prims = Array.Empty<Sphere4>();
        private int[] _leafToInput = Array.Empty<int>();
        private int[] _inputToLeaf = Array.Empty<int>();
        private Sphere4[] _scratch = Array.Empty<Sphere4>();
        private int _count;
        private int _nodeCount;

        /// <summary>Default <see cref="RefitOrRebuild"/> threshold.</summary>
        public const double DefaultRebuildThreshold = 1.5;

        public int LeafSize { get; set; } = FlatBvh.DefaultLeafSize;
        public int Count => _count;
        public int NodeCount => _nodeCount;
        public int Rebuilds { get; private set; }
        /// <summary>Current <see cref="FlatBvh.Degradation"/>; 1 right after Build.</summary>
        public double Degradation => FlatBvh.Degradation(Nodes);

        public ReadOnlySpan<FlatBvhNode> Nodes => new ReadOnlySpan<FlatBvhNode>(_nodes, 0, _nodeCount);
        public ReadOnlySpan<Sphere4> Primitives => new ReadOnlySpan<Sphere4>(_prims, 0, _count);
        public ReadOnlySpan<int> LeafToInput => new ReadOnlySpan<int>(_leafToInput, 0, _count);

        /// <summary>Builds over <paramref name="input"/>, which may alias <see cref="Primitives"/>: aliased input is copied first.</summary>
        public void Build(ReadOnlySpan<Sphere4> input)
        {
            int n = input.Length;
            if (input.Overlaps(new ReadOnlySpan<Sphere4>(_prims)))
            {
                // input aliases this tree's own primitives (e.g. Build(Primitives)); copy before overwriting
                if (_scratch.Length < n) _scratch = new Sphere4[System.Math.Max(n, _prims.Length)];
                input.CopyTo(_scratch);
                input = new ReadOnlySpan<Sphere4>(_scratch, 0, n);
            }
            if (_prims.Length < n)
            {
                int c = System.Math.Max(n, _prims.Length * 2);
                _prims = new Sphere4[c];
                _leafToInput = new int[c];
                _inputToLeaf = new int[c];
            }
            int maxNodes = FlatBvh.MaxNodes(n);
            if (_nodes.Length < maxNodes) _nodes = new FlatBvhNode[System.Math.Max(maxNodes, _nodes.Length * 2)];
            _count = n;
            _nodeCount = FlatBvh.Build(input, _nodes, _prims, _leafToInput, _inputToLeaf, LeafSize);
            Rebuilds++;
        }

        /// <summary>Replaces the sphere of input element <paramref name="inputIndex"/>; call Refit afterwards.</summary>
        public void Set(int inputIndex, in Sphere4 sphere)
        {
            if ((uint)inputIndex >= (uint)_count) throw new ArgumentOutOfRangeException(nameof(inputIndex));
            _prims[_inputToLeaf[inputIndex]] = sphere;
        }

        public void Refit() => FlatBvh.Refit(new Span<FlatBvhNode>(_nodes, 0, _nodeCount), Primitives);

        /// <summary>
        /// Refits, then rebuilds from the current primitives if <see cref="FlatBvh.Degradation"/> exceeds
        /// <paramref name="threshold"/>. Returns true if it rebuilt.
        /// </summary>
        public bool RefitOrRebuild(double threshold = DefaultRebuildThreshold)
        {
            Refit();
            if (_count == 0 || FlatBvh.Degradation(Nodes) <= threshold) return false;
            if (_scratch.Length < _count) _scratch = new Sphere4[_prims.Length];
            for (int k = 0; k < _count; k++) _scratch[_leafToInput[k]] = _prims[k];
            Build(new ReadOnlySpan<Sphere4>(_scratch, 0, _count));
            return true;
        }

        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh.QuerySphere(Nodes, Primitives, LeafToInput, x, y, z, r, ref visitor);

        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh.QueryPoint(Nodes, Primitives, LeafToInput, x, y, z, ref visitor);

        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            FlatBvh.RayCastClosest(Nodes, Primitives, LeafToInput, ox, oy, oz, dx, dy, dz, maxT, out hitT);

        public int Nearest(double x, double y, double z, out double distance) =>
            FlatBvh.Nearest(Nodes, Primitives, LeafToInput, x, y, z, out distance);

        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor =>
            FlatBvh.ForEachOverlappingPair(Nodes, Primitives, LeafToInput, ref pairs);
    }
}
