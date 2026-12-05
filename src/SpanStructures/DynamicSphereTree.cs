namespace SpanStructures
{
    /// <summary><see cref="DynamicPrimitiveTree{T, TOps}"/> over spheres.</summary>
    public sealed class DynamicSphereTree : DynamicPrimitiveTree<Sphere4, SphereOps>
    {
        public DynamicSphereTree(int capacity = 64, double marginAbsolute = 0, double marginRelative = 0)
            : base(capacity, marginAbsolute, marginRelative)
        {
        }
    }
}
