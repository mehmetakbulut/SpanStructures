namespace SpanStructures
{
    /// <summary><see cref="DynamicPrimitiveTree{T, TOps}"/> over spheres.</summary>
    public sealed class DynamicSphereTree : DynamicPrimitiveTree<Sphere4, SphereOps>
    {
        /// <summary>Creates an empty tree.</summary>
        /// <param name="capacity">Number of nodes to allocate up front (at least 4); a proxy needs about two.</param>
        /// <param name="marginAbsolute">Fat-box margin added to every radius.</param>
        /// <param name="marginRelative">Fat-box margin as a multiple of the radius.</param>
        public DynamicSphereTree(int capacity = 64, double marginAbsolute = 0, double marginRelative = 0)
            : base(capacity, marginAbsolute, marginRelative)
        {
        }
    }
}
